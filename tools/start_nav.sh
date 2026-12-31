#!/usr/bin/env bash
# Run from the versioned release via ~/start_nav.sh. Starts the firmware
# small-spin request (tracking==2) after activation; no boot-time goals.
set -eo pipefail
umask 077
tools="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
state="$HOME/.local/state/sentry_nav"
action=${1:-start}
map_selection=""
map_rviz=False
usage='用法: bash ~/start_nav.sh [check|status|stop|rviz] | map <地图目录或world名> [rviz]'
case "$action" in
    start|rviz|stop|status|check)
        [[ $# -le 1 ]] || { echo "$usage" >&2; exit 2; }
        ;;
    map)
        map_selection=${2:-}
        [[ -n "$map_selection" ]] || { echo "$usage" >&2; exit 2; }
        if [[ $# -eq 3 && ${3:-} == rviz ]]; then
            map_rviz=True
        elif [[ $# -ne 2 ]]; then
            echo "$usage" >&2
            exit 2
        fi
        ;;
    *) echo "$usage" >&2; exit 2 ;;
esac

# Optional deployment overrides (no file edits needed):
#   SENTRY_NAV_SPEED_POLICY=rl|rule (default rl)
#   SENTRY_NAV_SPEED_LEVELS=0.0,0.15,0.30,0.50,0.80,1.20,1.60,1.80
#   SENTRY_NAV_SPEED_POLICY_FILE=<path> (default speed_policy_1p8.json)
#   SENTRY_NAV_DUAL_LIDAR=1|0 (default 1: MID360S + T100; 0: MID360S only)
#   SENTRY_NAV_POLICY_FLOOR=0..1 (default 0.75; 1.0 uses full safety cap)
#   SENTRY_NAV_LAT_ACCEL=<m/s2> (default 4.0)
#   SENTRY_NAV_SPIN_MODE=0|2|4 (default 2: 默认小陀螺 tracking 请求；0 关闭)
#   SENTRY_NAV_JOY_TELEOP=0|1|auto (default auto: /dev/input/js0 存在时启用手柄)
speed_policy=${SENTRY_NAV_SPEED_POLICY:-rl}
dual_lidar=${SENTRY_NAV_DUAL_LIDAR:-1}
spin_mode=${SENTRY_NAV_SPIN_MODE:-2}
joy_teleop=${SENTRY_NAV_JOY_TELEOP:-auto}
default_speed_levels='0.0,0.15,0.30,0.50,0.80,1.20,1.60,1.80'
default_policy_file="$tools/speed_policy_1p8.json"
speed_levels=${SENTRY_NAV_SPEED_LEVELS:-$default_speed_levels}
speed_policy_file=${SENTRY_NAV_SPEED_POLICY_FILE:-$default_policy_file}
policy_floor=${SENTRY_NAV_POLICY_FLOOR:-0.750000}
lat_accel=${SENTRY_NAV_LAT_ACCEL:-4.000000}
t100_driver=${SENTRY_T100_DRIVER_DIR:-$HOME/t100_lidar_driver}
export SENTRY_T100_DRIVER_DIR="$t100_driver"
case "$dual_lidar" in
    0|1) ;;
    *) echo 'SENTRY_NAV_DUAL_LIDAR 仅支持 1 或 0。' >&2; exit 2 ;;
esac
case "$spin_mode" in
    0|2|4) ;;
    *) echo 'SENTRY_NAV_SPIN_MODE 仅支持 0、2 或 4。' >&2; exit 2 ;;
esac
case "$joy_teleop" in
    0|1) ;;
    auto)
        if [[ -e /dev/input/js0 ]]; then joy_teleop=1; else joy_teleop=0; fi
        ;;
    *) echo 'SENTRY_NAV_JOY_TELEOP 仅支持 0、1 或 auto。' >&2; exit 2 ;;
esac
if [[ $action != stop && $action != status ]]; then
    case "$speed_policy" in
        rl|rule) ;;
        *) echo 'SENTRY_NAV_SPEED_POLICY 仅支持 rl 或 rule。' >&2; exit 2 ;;
    esac
    if ! speed_levels="$(python3 -c '
import sys
try:
    vals = sorted({float(x) for x in sys.argv[1].split(",")})
    if not vals or vals[0] < 0 or vals[-1] <= 0 or vals[-1] > 1.8 + 1e-9:
        raise ValueError
    print(",".join(f"{v:.3f}" for v in vals))
except Exception:
    raise SystemExit(1)
' "$speed_levels")"; then
        echo 'SENTRY_NAV_SPEED_LEVELS 无效（需 0~1.8 的逗号分隔数值）。' >&2
        exit 2
    fi
    if [[ $speed_policy == rl && -n "${SENTRY_NAV_SPEED_LEVELS:-}" && -z "${SENTRY_NAV_SPEED_POLICY_FILE:-}" && $speed_levels != "$default_speed_levels" ]]; then
        echo '自定义 SENTRY_NAV_SPEED_LEVELS 时需同时设置 SENTRY_NAV_SPEED_POLICY_FILE，或使用 SENTRY_NAV_SPEED_POLICY=rule。' >&2
        exit 2
    fi
    if ! policy_floor="$(python3 -c '
import sys
try:
 v=float(sys.argv[1])
 if not (0.0 <= v <= 1.0): raise ValueError
 print(f"{v:.6f}")
except Exception:
 raise SystemExit(1)
' "$policy_floor")"; then
        echo 'SENTRY_NAV_POLICY_FLOOR 无效（需 0~1 数值）。' >&2
        exit 2
    fi
    if ! lat_accel="$(python3 -c '
import sys
try:
 v=float(sys.argv[1])
 if not (v > 0.0): raise ValueError
 print(f"{v:.6f}")
except Exception:
 raise SystemExit(1)
' "$lat_accel")"; then
        echo 'SENTRY_NAV_LAT_ACCEL 无效（需正数）。' >&2
        exit 2
    fi
fi

# Do not signal any process that was not started and recorded by this launcher.
alive() {
    local pid="$1" born="$2" stamp
    [[ $pid =~ ^[0-9]+$ && -r /proc/$pid/stat ]] || return 1
    stamp=$(awk '{print $22}' "/proc/$pid/stat" 2>/dev/null) || return 1
    [[ -n $born && $stamp == "$born" ]] && kill -0 "$pid" 2>/dev/null
}

running() {
    local label pid born
    [[ -s "$state/pids" ]] || return 1
    while read -r label pid born; do
        if alive "$pid" "$born"; then return 0; fi
    done < "$state/pids"
    return 1
}

managed_processes() {
    python3 "$tools/navigation_diagnostics/nav_processes.py" "$1"
}

stop_owned() {
    managed_processes stop
}

if [[ $action != check ]]; then
    mkdir -p "$state"
    exec 9>"$state/lock"
    flock -n 9 || { echo '已有启动或停止操作正在执行。' >&2; exit 1; }
fi
if [[ $action == stop ]]; then stop_owned; exit 0; fi
source "$tools/nav_env.sh"
cd "$NAV_RELEASE"
share="$NAV_RELEASE/install/pb2025_nav_bringup/share/pb2025_nav_bringup"
if [[ $action == status ]]; then
    if ! running; then
        managed_processes check && echo '没有本入口管理的进程。'
        exit 1
    fi
    exec python3 "$tools/navigation_diagnostics/nav_health.py"
fi
if [[ $action == map ]]; then
    map_selection="${map_selection%/}"
    if [[ -d "$map_selection" ]]; then
        map_yaml="$map_selection/map.yaml"
        prior_pcd="$map_selection/scans.pcd"
    elif [[ -f "$map_selection" ]]; then
        map_yaml="$map_selection"
        prior_pcd="$(dirname "$map_selection")/scans.pcd"
    elif [[ "$map_selection" == */* ]]; then
        echo "找不到地图目录或 YAML: $map_selection" >&2
        exit 1
    else
        map_yaml="$share/map/reality/$map_selection.yaml"
        prior_pcd="$share/pcd/reality/$map_selection.pcd"
    fi
    preflight_args=(--mode map --map "$map_yaml" --prior-pcd "$prior_pcd")
else
    preflight_args=()
fi
if [[ $dual_lidar == 1 ]]; then
    preflight_args+=(--dual-lidar)
else
    preflight_args+=(--no-dual-lidar)
fi
python3 "$tools/navigation_diagnostics/nav_preflight.py" "${preflight_args[@]}"
if [[ $action == check ]]; then exit 0; fi

if ! managed_processes check; then
    echo '未启动第二套导航，请先用 bash ~/start_nav.sh stop 停止原实例。' >&2
    exit 1
fi
if fuser /dev/ttyACM0 >/dev/null 2>&1 ||
    ss -Hlun | grep -E ':(56101|56201|56301|56401|56501)[[:space:]]' >/dev/null; then
    echo '设备仍在使用，未启动第二套导航。' >&2
    fuser -v /dev/ttyACM0 >&2 || true
    ss -Hlunp | grep -E ':(56101|56201|56301|56401|56501)[[:space:]]' >&2 || true
    exit 1
fi
[[ -r /dev/ttyACM0 && -w /dev/ttyACM0 ]] || { echo '串口不可用。' >&2; exit 1; }
run="$(mktemp -d "$state/run.XXXXXXXX")"
ln -sfn "$run" "$state/latest"
export ROS_LOG_DIR="$run/ros"
mkdir -p "$ROS_LOG_DIR"
: > "$state/pids"
echo "本次日志 $run"
trap 'stop_owned || true' EXIT
trap 'exit 130' INT TERM HUP

spawned_pid=
spawn() {
    local label=$1 pid born
    shift
    # Bash asynchronous jobs inherit ignored SIGINT. Restore it before exec.
    setsid nohup env --default-signal=INT "$@" 9>&- </dev/null >"$run/$label.log" 2>&1 &
    pid=$!
    born=$(awk '{print $22}' "/proc/$pid/stat")
    printf '%s %s %s\n' "$label" "$pid" "$born" >> "$state/pids"
    spawned_pid=$pid
}
prune_pids() {
    local label pid born tmp="$state/pids.tmp"
    : > "$tmp"
    while read -r label pid born; do
        [[ -n "$label" && "$pid" =~ ^[0-9]+$ && "$born" =~ ^[0-9]+$ ]] || continue
        if alive "$pid" "$born"; then
            printf '%s %s %s\n' "$label" "$pid" "$born" >> "$tmp"
        fi
    done < "$state/pids"
    mv "$tmp" "$state/pids"
}
stop_navigation_group() {
    local pid="$1" i
    [[ -n "$pid" ]] || return 0
    # Navigation is started with setsid, so the launch PID is the session
    # and process-group leader for all Nav2/sensor nodes in that launch.
    kill -INT -- "-$pid" 2>/dev/null || true
    for ((i=0; i<80; i++)); do
        kill -0 -- "-$pid" 2>/dev/null || return 0
        sleep 0.25
    done
    kill -TERM -- "-$pid" 2>/dev/null || true
    for ((i=0; i<20; i++)); do
        kill -0 -- "-$pid" 2>/dev/null || return 0
        sleep 0.25
    done
    kill -KILL -- "-$pid" 2>/dev/null || true
    sleep 0.5
}
verify_children() {
    local label pid born
    while read -r label pid born; do
        [[ -n "$label" && "$pid" =~ ^[0-9]+$ && "$born" =~ ^[0-9]+$ ]] || continue
        alive "$pid" "$born" || { echo "$label 启动失败，查看 $run/$label.log" >&2; return 1; }
    done < "$state/pids"
}

rviz=False
use_slam=True
if [[ $action == rviz ]]; then
    rviz=True
    export SENTRY_NAV_PIN_RVIZ_NAV2="${SENTRY_NAV_PIN_RVIZ_NAV2:-1}"
elif [[ $action == map ]]; then
    use_slam=False
    if [[ $map_rviz == True ]]; then
        rviz=True
        export SENTRY_NAV_PIN_RVIZ_NAV2="${SENTRY_NAV_PIN_RVIZ_NAV2:-1}"
    fi
fi
spawn driver ros2 launch standard_robot_pp_ros2 standard_robot_pp_ros2.launch.py \
    use_gimbal_manager:=False use_robot_description:=False use_respawn:=False
sleep 1.5
verify_children
spawn filter python3 "$tools/pointcloud_self_filter.py" --ros-args -p filter_ground:=true
near_args=(-p input_topic:=/cloud_no_self -p output_topic:=/near_obstacle_cloud)
if [[ $dual_lidar == 1 ]]; then
    near_args+=(-p extra_topic:=/t100/cloud_odom -p source_timeout:=0.500000)
fi
spawn near_detector python3 "$tools/near_obstacle_detector.py" --ros-args \
    -r __node:=near_obstacle_detector \
    "${near_args[@]}"
verify_children
# Tuned rule/RL speed policy: controller -> smoother -> context_speed_limiter
# -> fake_vel_transform -> relay. Hard obstacle/recovery caps stay inside node.
speed_limit_args=(
    -p "levels:=[$speed_levels]"
    -p open_clearance:=0.500000
    -p narrow_clearance:=0.320000
    -p narrow_min_speed:=0.500000
    -p obstacle_stop:=0.450000
    -p obstacle_margin:=0.300000
    -p obstacle_decel:=6.000000
    -p "lat_accel:=$lat_accel"
    -p recovery_level:=0.800000
    -p recovery_hold_s:=2.500000
    -p upshift_hold_s:=0.150000
    -p accel_rate:=4.000000
    -p decel_rate:=4.000000
    -p corridor_half_width:=0.600000
    -p obstacle_corridor_half_width:=0.300000
    -p lookahead:=1.200000
    -p min_obstacle_radius:=0.500000
    -p near_cloud_topic:=/near_obstacle_cloud
    -p near_timeout:=0.500000
    -p lateral_warn_range:=0.000000
    -p lateral_stop_clear:=0.350000
    -p recovery_distance_base:=0.500000
    -p recovery_reference_speed:=1.500000
    -p recovery_min_scale:=0.250000
)
if [[ $speed_policy == rl ]]; then
    speed_limit_args+=(
        -p "policy_file:=$speed_policy_file"
        -p continuous_target:=true
        -p policy_temperature:=0.050000
        -p "policy_floor_fraction:=$policy_floor"
        -p policy_target_tau:=0.350000
        -p jerk_limit:=8.000000
    )
fi
spawn speedlimit python3 "$tools/context_speed_limiter.py" --ros-args \
    -r __node:=context_speed_limiter \
    -p input_topic:=/cmd_vel_nav2_result \
    -p output_topic:=/cmd_vel_speed_limited \
    "${speed_limit_args[@]}"
# The encoder supplies base_footprint -> gimbal_yaw. Only the aligned
# lidar frame is static in the chassis profile; map -> odom comes from SLAM
# or, in map mode, from small_gicp relocalization against the prior PCD.
nav_args=(slam:="$use_slam" use_mppi:=True mppi_profile:=chassis use_composition:=False
          use_imu_rotator:=True use_robot_state_pub:=False use_terrain:=True
          use_rviz:="$rviz" use_joy_teleop:=False use_respawn:=False)
if [[ $action == map ]]; then
    nav_args+=("map:=$map_yaml" "prior_pcd_file:=$prior_pcd")
fi
if [[ $action == map ]]; then
    # slam_launch normally starts the cloud->scan projector; prior-map
    # localization uses localization_launch, so start it here for nav2/health.
    # Run the executable directly: the `ros2 run` Python wrapper does not
    # forward SIGINT to its child, leaving both alive on stop.
    laserscan_prefix="$(ros2 pkg prefix pointcloud_to_laserscan)"
    spawn laserscan "$laserscan_prefix/lib/pointcloud_to_laserscan/pointcloud_to_laserscan_node" \
        --ros-args --params-file "$share/config/reality/nav2_params.yaml" \
        -r __node:=pointcloud_to_laserscan -r cloud_in:=cloud_no_self -r scan:=obstacle_scan
fi
activation_timeout=${SENTRY_NAV_ACTIVATION_TIMEOUT:-60}
nav_attempts=${SENTRY_NAV_START_ATTEMPTS:-3}
nav_active=0
nav_pid=
for ((attempt=1; attempt<=nav_attempts; attempt++)); do
    spawn navigation ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py "${nav_args[@]}"
    nav_pid=$spawned_pid
    attempt_ok=0
    for ((i=0; i<activation_timeout; i++)); do
        if ! verify_children; then
            break
        fi
        if grep -qE '\[lifecycle_manager_navigation\].*Managed nodes are active' "$run/navigation.log"; then
            if [[ $action == map ]]; then
                grep -qE '\[lifecycle_manager_localization\].*Managed nodes are active' "$run/navigation.log" && { attempt_ok=1; break; }
            else
                grep -qE '\[lifecycle_manager_slam\].*Managed nodes are active' "$run/navigation.log" && { attempt_ok=1; break; }
            fi
        fi
        if grep -q 'failed to send response to /map_server/change_state' "$run/navigation.log"; then
            echo "检测到 map_server lifecycle 服务响应超时，准备重启导航进程栈。" >&2
            break
        fi
        sleep 1
    done
    if (( attempt_ok == 1 )); then
        nav_active=1
        break
    fi
    if (( attempt < nav_attempts )); then
        echo "导航激活失败（第 ${attempt}/${nav_attempts} 次），重启导航进程栈重试..." >&2
        cp -f "$run/navigation.log" "$run/navigation.attempt${attempt}.log" 2>/dev/null || true
        stop_navigation_group "$nav_pid"
        prune_pids
        sleep 2
    fi
done
if (( nav_active == 0 )); then
    echo "导航激活超时，查看 $run/navigation.log" >&2
    exit 1
fi
health_ok=0
for h_attempt in 1 2; do
    if timeout 25s python3 "$tools/navigation_diagnostics/nav_health.py" --startup | tee "$run/health.json"; then
        health_ok=1
        break
    fi
    if (( h_attempt < 2 )); then
        echo "启动健康检查未通过（第 ${h_attempt}/2 次），2 秒后重试..." >&2
        sleep 2
    fi
done
if (( health_ok == 0 )); then
    echo "启动健康检查失败，查看 $run/health.json" >&2
    exit 1
fi
verify_children
if [[ $dual_lidar == 1 ]]; then
    # Start the second lidar only after the navigation lifecycle is healthy:
    # its 17k-point frame stream during bringup can starve DDS/lifecycle
    # service responses on the Jetson.
    spawn t100_driver bash "$tools/t100_driver.sh"
    sleep 0.5
    verify_children
    spawn t100_adapter python3 "$tools/t100_cloud_adapter.py" --ros-args \
        -r __node:=t100_cloud_adapter \
        -p input_topic:=/t100/points \
        -p output_topic:=/t100/cloud_odom
fi
spawn observer python3 "$tools/navigation_diagnostics/chassis_observer.py"
# 手柄手动优先 mux：导航 /cmd_vel_raw 与 /cmd_vel_manual 二选一，
# 继电器改从 /cmd_vel_relay_input 取速度（都在云台坐标系）。
spawn joy_mux python3 "$tools/cmd_vel_manual_mux.py" --ros-args \
    -r __node:=cmd_vel_manual_mux \
    -p nav_topic:=/cmd_vel_raw -p manual_topic:=/cmd_vel_manual \
    -p output_topic:=/cmd_vel_relay_input
spawn relay python3 "$tools/nav_relay.py" --ros-args -p mode:=none \
    -p world_hold:=false -p max_linear_speed:=1.8 -p linear_command_scale:=0.70 \
    -p spin_rate:=3.0 -p max_total_wz:=3.0 \
    -p input_cmd_topic:=/cmd_vel_relay_input
if [[ $joy_teleop == 1 ]]; then
    joy_prefix="$(ros2 pkg prefix joy 2>/dev/null || true)"
    if [[ -z $joy_prefix || ! -x "$joy_prefix/lib/joy/joy_node" ]]; then
        echo '缺少 joy 包的 joy_node，无法启用手柄。' >&2
        exit 1
    fi
    spawn joy_node "$joy_prefix/lib/joy/joy_node" --ros-args -r __node:=joy_node \
        -p device_id:=0 -p deadzone:=0.08 -p autorepeat_rate:=20.0
    spawn joy_teleop python3 "$tools/joy_teleop.py" --ros-args -r __node:=joy_teleop
fi
sleep 2
verify_children
# Firmware small-spin: tracking==2 gives CHASSIS_AUTO_SPIN (3 rad/s closed loop)
# and gimbal world-angle hold; tracking==4 raises the target to 8 rad/s via
# /spin_mode_request from the decision node (1 s timeout fallback to mode 2).
# Spawn last so stop_owned signals it first; it publishes mode 0 for a short
# release window on exit.
spawn spin python3 "$tools/nav_spin_request.py" \
    --mode "$spin_mode" --rate-hz 10.0 --release-sec 0.6
sleep 1.5
verify_children
trap - EXIT INT TERM HUP
if [[ $action == map ]]; then
    echo '先验地图导航已激活（未启动 SLAM/建图，small_gicp 使用先验 PCD 定位）。'
    echo "地图: $map_yaml"
    echo "先验 PCD: $prior_pcd"
else
    echo '导航已激活。'
fi
echo "速度限制器已启用：policy=$speed_policy，档位=[$speed_levels] m/s；近场探测已启用；双雷达=${dual_lidar}。"
echo "小陀螺默认请求 mode=${spin_mode}（2=3 rad/s，4=8 rad/s；决策节点到达增益区可请求 4）；手柄遥控=$joy_teleop。"
if [[ $joy_teleop == 1 ]]; then
    echo '手柄：按住 LB 接管，左摇杆平移，十字键左右自转，右摇杆/X/B 云台，A=小陀螺3，Y=小陀螺8；松开 LB 归零。'
fi
echo '运动前须另行确认地图覆盖和现场安全；bash ~/start_nav.sh stop 停止，发送 /cmd_mode_request=0 可关闭自转。'
