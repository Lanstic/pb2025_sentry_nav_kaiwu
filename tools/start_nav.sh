#!/usr/bin/env bash
# 启动独立底盘导航。传入 rviz 可同时在 Jetson 桌面启动 RViz。
set +u

USE_RVIZ=False
if [[ ${1:-} == rviz ]]; then
  USE_RVIZ=True
fi

source /opt/ros/humble/setup.bash || exit 1
source "$HOME/ros_ws/install/setup.bash" || exit 1
source "$HOME/ros_ws_chassis_trial/install/local_setup.bash" || exit 1
source "$HOME/ros_ws_chassis_ds1210/install/local_setup.bash" || exit 1
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/fastdds_udp_only.xml"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

# 只处理同一个底盘的旧导航、串口和静态 TF 进程。
nav_pattern='^(/usr/bin/python3[[:space:]]+)?/opt/ros/humble/bin/ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py([[:space:]]|$)'

driver_pattern='^(/usr/bin/python3[[:space:]]+)?/opt/ros/humble/bin/ros2 launch standard_robot_pp_ros2 standard_robot_pp_ros2.launch.py([[:space:]]|$)'
static_pattern='^((/usr/bin/python3[[:space:]]+)?/opt/ros/humble/bin/ros2 run tf2_ros |/opt/ros/humble/lib/tf2_ros/)static_transform_publisher --frame-id (base_footprint --child-frame-id gimbal_yaw|gimbal_yaw --child-frame-id front_mid360)([[:space:]]|$)'
old_processes() {
  pgrep -u "$UID" -f "$nav_pattern|$driver_pattern|$static_pattern" || true
}

stopped_groups=()
while read -r pid; do
  [[ -n $pid ]] || continue
  group=$(ps -o pgid= -p "$pid" | tr -d '[:space:]')
  if [[ $group == "$pid" ]]; then
    stopped_groups+=("$group")
    kill -TERM -- "-$pid" 2>/dev/null || true
  else
    kill -TERM "$pid" 2>/dev/null || true
  fi
done < <(old_processes)

old_stack_running() {
  [[ -n $(old_processes) ]] && return 0
  for group in "\${stopped_groups[@]}"; do
    if ps -eo pgid=,stat= | awk -v pgid="$group" '$1 == pgid && $2 !~ /^Z/ {alive=1} END {exit !alive}'; then
      return 0
    fi
  done
  return 1
}

for ((attempt=0; attempt<15; attempt++)); do
  old_stack_running || break
  sleep 1
done
if old_stack_running || fuser /dev/ttyACM0 >/dev/null 2>&1; then
  echo '旧导航或串口仍在运行，未启动第二套导航。' >&2
  exit 1
fi

setsid nohup ros2 launch standard_robot_pp_ros2 standard_robot_pp_ros2.launch.py \
  use_gimbal_manager:=False use_robot_description:=False use_respawn:=False > /tmp/nav_driver.log 2>&1 &
driver_pid=$!

# chassis 配置发布动态底盘 TF 和雷达安装 TF。
# 静态 TF：base_footprint -> gimbal_yaw
# 本工作区缺 pb2025_robot_description 包，robot_state_publisher 起不来，
# 这条 TF 必须手工补，否则 loam_interface 与代价地图全部超时、导航栈无法激活。
setsid nohup ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0.20 \
  --roll 0 --pitch 0 --yaw 0 --frame-id base_footprint --child-frame-id gimbal_yaw \
  > /tmp/base_gimbal_tf.log 2>&1 &

# 本体点云过滤（剔除车体自身点，避免代价地图出现障碍环）
setsid nohup python3 "$HOME/pointcloud_self_filter.py" > /tmp/self_filter.log 2>&1 &

setsid nohup ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  slam:=True use_mppi:=True mppi_profile:=chassis use_terrain:=False use_rviz:="$USE_RVIZ" \
  use_joy_teleop:=False use_respawn:=False > /tmp/nav_stack.log 2>&1 &
nav_pid=$!

# 速度继电器：配置里 fake_vel_transform 输出到 /cmd_vel_raw，
# 必须由本节点转发到 /cmd_vel，否则导航驱不动底盘。
# 运行时切换模式: ros2 param set /chassis_drive mode spin|heading|none
# ad96f5a: cap planar speed before converting to legacy wheel command units.
# Remove the conversion if wheel commands are normalized in the firmware.
setsid nohup python3 "$HOME/chassis_drive.py" --ros-args -p mode:=none \
  -p max_linear_speed:=0.30 -p linear_command_scale:=0.70 \
  > /tmp/chassis_drive.log 2>&1 &

# 光轴控制器（默认关闭；需要时 ros2 param set /lidar_axis_controller enabled true）
setsid nohup python3 "$HOME/lidar_axis_controller.py" --ros-args -p enabled:=true -p target_mode:=goal \
  > /tmp/lidar_axis.log 2>&1 &


echo '等待 SLAM 和 Nav2 激活。'
for ((attempt=0; attempt<45; attempt++)); do
  if ! kill -0 "$driver_pid" "$nav_pid" 2>/dev/null; then
    echo '导航启动进程提前退出，请查看 /tmp/nav_driver.log 和 /tmp/nav_stack.log。' >&2
    exit 1
  fi
  if grep -qE '\[lifecycle_manager_slam\].*Managed nodes are active' /tmp/nav_stack.log &&
     grep -qE '\[lifecycle_manager_navigation\].*Managed nodes are active' /tmp/nav_stack.log; then
    echo 'SLAM 和 Nav2 已激活。配置：chassis（12 月 10 日修正版）。'
    # ---- 默认启用 C 方案：底盘自转 0.3 rad/s + 光轴跟路径切线 ----
    # 先等栈激活再切换，避免启动瞬间车就开始转。
    # 节点刚起来时 DDS 发现可能未完成，set 会静默失败 -> 循环读回校验
    c_mode=''
    for ((i=0; i<12; i++)); do
      ros2 param set /chassis_drive mode spin > /dev/null 2>&1
      c_mode=$(ros2 param get /chassis_drive mode 2>/dev/null | awk '{print $NF}')
      [ "$c_mode" = "spin" ] && break
      sleep 0.5
    done
    ros2 param set /chassis_drive spin_rate 0.15 > /dev/null 2>&1
    sleep 1
    echo 'C 方案已启用：底盘自转 0.15 rad/s + 云台光轴实时指向终点（低速 0.3 m/s 档）。'
    echo '  关闭自转: ros2 param set /chassis_drive mode none'
    echo '  停光轴  : ros2 param set /lidar_axis_controller enabled false'
    echo '日志：/tmp/nav_driver.log、/tmp/nav_stack.log'
    exit 0
  fi
  sleep 1
done

echo '45 秒内未确认 SLAM 和 Nav2 都已激活，请查看 /tmp/nav_stack.log。' >&2
exit 1
