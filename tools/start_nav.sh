#!/usr/bin/env bash
# Run from the versioned release via ~/start_nav.sh. Starts the firmware
# small-spin request (tracking==2) after activation; no boot-time goals.
set -eo pipefail
umask 077
tools="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
state="$HOME/.local/state/sentry_nav"
action=${1:-start}
case "$action" in
    start|rviz|stop|status|check) ;;
    *) echo "用法 bash ~/start_nav.sh [check|status|stop|rviz]" >&2; exit 2 ;;
esac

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

stop_owned() {
    local label pid born i
    [[ -s "$state/pids" ]] || return 0
    while read -r label pid born; do
        if alive "$pid" "$born"; then kill -INT "$pid" 2>/dev/null || true; fi
    done < <(tac "$state/pids")
    for ((i=0;i<100;i++)); do
        if ! running; then rm -f "$state/pids"; return 0; fi
        sleep .2
    done
    echo "仍有进程未退出，保留 $state/pids，请核查日志。" >&2
    return 1
}

if [[ $action != check ]]; then
    mkdir -p "$state"
    exec 9>"$state/lock"
    flock -n 9 || { echo '已有启动或停止操作正在执行。' >&2; exit 1; }
fi
if [[ $action == stop ]]; then stop_owned; exit 0; fi
source "$tools/nav_env.sh"
cd "$NAV_RELEASE"
if [[ $action == status ]]; then
    running || { echo '没有本入口管理的进程。'; exit 1; }
    exec python3 "$tools/navigation_diagnostics/nav_health.py"
fi
python3 "$tools/navigation_diagnostics/nav_preflight.py"
if [[ $action == check ]]; then exit 0; fi

if running || fuser /dev/ttyACM0 >/dev/null 2>&1 ||
    ss -Hlun | grep -E ':(56101|56201|56301|56401|56501)[[:space:]]' >/dev/null; then
    echo '原有进程或设备仍在使用，未启动第二套导航。' >&2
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

spawn() {
    local label=$1 pid born
    shift
    # Bash asynchronous jobs inherit ignored SIGINT. Restore it before exec.
    setsid nohup env --default-signal=INT "$@" 9>&- </dev/null >"$run/$label.log" 2>&1 &
    pid=$!
    born=$(awk '{print $22}' "/proc/$pid/stat")
    printf '%s %s %s\n' "$label" "$pid" "$born" >> "$state/pids"
}
verify_children() {
    local label pid born
    while read -r label pid born; do
        alive "$pid" "$born" || { echo "$label 启动失败，查看 $run/$label.log" >&2; return 1; }
    done < "$state/pids"
}

rviz=False
if [[ $action == rviz ]]; then rviz=True; fi
spawn driver ros2 launch standard_robot_pp_ros2 standard_robot_pp_ros2.launch.py \
    use_gimbal_manager:=False use_robot_description:=False use_respawn:=False
sleep 1.5
verify_children
spawn filter python3 "$tools/pointcloud_self_filter.py" --ros-args -p filter_ground:=true
# The encoder supplies base_footprint -> gimbal_yaw. Only the aligned
# lidar frame and map -> odom are static in the SLAM profile.
spawn navigation ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
    slam:=True use_mppi:=True mppi_profile:=chassis use_composition:=False \
    use_imu_rotator:=True use_robot_state_pub:=False use_terrain:=False \
    use_rviz:="$rviz" use_joy_teleop:=False use_respawn:=False
for ((i=0;i<60;i++)); do
    verify_children
    if grep -qE '\[lifecycle_manager_slam\].*Managed nodes are active' "$run/navigation.log" &&
       grep -qE '\[lifecycle_manager_navigation\].*Managed nodes are active' "$run/navigation.log"; then
        break
    fi
    sleep 1
done
if (( i == 60 )); then echo "导航激活超时，查看 $run/navigation.log" >&2; exit 1; fi
timeout 25s python3 "$tools/navigation_diagnostics/nav_health.py" --startup | tee "$run/health.json"
verify_children
spawn observer python3 "$tools/navigation_diagnostics/chassis_observer.py"
spawn relay python3 "$tools/chassis_drive.py" --ros-args -p mode:=none \
    -p world_hold:=false -p max_linear_speed:=0.30 -p linear_command_scale:=0.70
sleep 2
verify_children
# Firmware small-spin: tracking==2 gives CHASSIS_AUTO_SPIN (3 rad/s closed loop)
# and gimbal world-angle hold. Spawn last; stop_owned sends SIGINT to it first,
# and it publishes mode 0 for a short release window on exit.
spawn spin python3 "$tools/nav_spin_request.py" \
    --mode 2 --rate-hz 10.0 --release-sec 0.6
sleep 1.5
verify_children
trap - EXIT INT TERM HUP
echo '导航已激活，小陀螺自转（tracking==2，约 3 rad/s）与底盘观测已启用；云台保持当前朝向。'
echo '运动前须另行确认地图覆盖和现场安全；发送 /cmd_mode_request=0 可关闭自转。'
