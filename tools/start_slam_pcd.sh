#!/usr/bin/env bash
# SLAM-only mapping with Point-LIO PCD saving enabled (no Nav2 navigation).
# Starts driver/livox/IMU rotator/self-filter/loam_interface/
# sensor_scan_generation/fake_vel_transform and slam_launch.py only.
# On start: also opens RViz (slam_mapping.rviz) on the local display when
# available; closing RViz alone does not stop SLAM/mapping.
# On stop: saves the occupancy grid map to ~/maps/slam_<timestamp>/map.{yaml,pgm},
# waits for point_lio to write PCD/scans.pcd, and copies it to scans.pcd.
# Usage: bash ~/start_slam_pcd.sh [start|stop|status|check] [--no-rviz]
set -eo pipefail
umask 077
tools="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
state="$HOME/.local/state/sentry_slam_pcd"
action=start
rviz_enabled=1
for arg in "$@"; do
    case "$arg" in
        start|stop|status|check) action="$arg" ;;
        --no-rviz) rviz_enabled=0 ;;
        -h|--help)
            echo "用法: bash ~/start_slam_pcd.sh [start|stop|status|check] [--no-rviz]"
            echo "  start   仅启动 SLAM 建图（不含 Nav2 导航/规划/控制器）、开启 PCD 保存，并默认打开 RViz 可视化"
            echo "  stop    保存栅格地图 + 等待 Point-LIO 写 PCD 后停止全部进程（含 RViz）"
            echo "  status  查看建图进程状态与输出路径"
            echo "  check   离线预检，不启动节点"
            echo "  --no-rviz  仅 start 时有效，不启动 RViz"
            exit 0 ;;
        *) echo "未知参数: $arg" >&2; exit 2 ;;
    esac
done

pids_file="$state/pids"
meta_file="$state/meta"
active_run=""

alive() {
    local pid="$1" born="$2" stamp
    [[ $pid =~ ^[0-9]+$ && -r /proc/$pid/stat ]] || return 1
    stamp=$(awk '{print $22}' "/proc/$pid/stat" 2>/dev/null) || return 1
    [[ -n $born && $stamp == "$born" ]] && kill -0 "$pid" 2>/dev/null
}

running() {
    local label pid born
    [[ -s "$pids_file" ]] || return 1
    while read -r label pid born; do
        if alive "$pid" "$born"; then return 0; fi
    done < "$pids_file"
    return 1
}

label_pid() {
    local wanted="$1" label pid born
    [[ -s "$pids_file" ]] || return 1
    while read -r label pid born; do
        if [[ $label == "$wanted" ]] && alive "$pid" "$born"; then
            printf '%s %s\n' "$pid" "$born"
            return 0
        fi
    done < "$pids_file"
    return 1
}

signal_label() {
    local wanted="$1" sig="${2:-INT}" line pid born
    line=$(label_pid "$wanted") || return 1
    read -r pid born <<<"$line"
    alive "$pid" "$born" && kill -"$sig" "$pid" 2>/dev/null || true
}

wait_label_gone() {
    local wanted="$1" timeout="${2:-10}" line pid born i
    for ((i=0; i<timeout*5; i++)); do
        line=$(label_pid "$wanted") || return 0
        read -r pid born <<<"$line"
        alive "$pid" "$born" || return 0
        sleep .2
    done
    return 1
}

meta_value() {
    local key="$1"
    [[ -r "$meta_file" ]] || return 1
    awk -F= -v key="$key" '$1==key {sub(/^[^=]*=/, ""); print; exit}' "$meta_file"
}

# ros2 run/launch start child executables in the same session; signalling the
# recorded wrapper can leave the actual ROS node alive. Find every process
# belonging to this unique run via inherited ROS_LOG_DIR, never touching the
# calling shell/ancestors, and stop them gracefully (INT -> TERM -> KILL).
cleanup_run_processes() {
    local run="$1"
    [[ -n "$run" && -d "$run" ]] || return 0
    python3 - "$run" <<'PY'
import os
import signal
import sys
import time

run = sys.argv[1]
target = ("ROS_LOG_DIR=" + run + "/ros").encode()

ancestors = set()
p = os.getpid()
while p > 1 and p not in ancestors:
    ancestors.add(p)
    try:
        stat = open(f"/proc/{p}/stat").read()
        p = int(stat.rsplit(")", 1)[1].split()[1])
    except Exception:
        break

def find():
    pids = []
    for name in os.listdir("/proc"):
        if not name.isdigit():
            continue
        pid = int(name)
        if pid in ancestors:
            continue
        try:
            env = open(f"/proc/{pid}/environ", "rb").read().split(b"\0")
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        if target in env:
            pids.append(pid)
    return pids

for sig, wait_steps in ((signal.SIGINT, 75), (signal.SIGTERM, 25)):
    pids = find()
    if not pids:
        break
    for pid in pids:
        try:
            os.kill(pid, sig)
        except (ProcessLookupError, PermissionError):
            pass
    for _ in range(wait_steps):
        time.sleep(0.2)
        if not find():
            break

for pid in find():
    try:
        os.kill(pid, signal.SIGKILL)
    except (ProcessLookupError, PermissionError):
        pass
PY
}

stop_owned() {
    local line label pid born out run pcd_path map_ok=0 i remaining=""
    out=$(meta_value OUT || true)
    run=$(meta_value RUN || true)
    [[ -n "$run" ]] || run="$active_run"
    if ! running; then
        [[ -n "$run" ]] && cleanup_run_processes "$run"
        rm -f "$pids_file"
        return 0
    fi
    pcd_path=$(meta_value PCD_PATH || true)
    if [[ -n "$out" && -n "$run" && -d "$out" && -d "$run" ]] && label_pid slam >/dev/null; then
        mkdir -p "$out"
        echo "保存栅格地图: $out/map.yaml / map.pgm"
        if timeout 12s ros2 run nav2_map_server map_saver_cli -f "$out/map" -t /map \
            >"$run/map_save.log" 2>&1; then
            map_ok=1
        else
            echo "警告: 栅格地图保存失败，查看 $run/map_save.log" >&2
        fi
    fi

    # Stop SLAM launch first and wait for clean shutdown; Point-LIO writes
    # PCD/scans.pcd at the end of its main loop after SIGINT.
    signal_label slam INT || true
    if ! wait_label_gone slam 45; then
        echo "警告: slam 45s 未退出，尝试 SIGTERM" >&2
        signal_label slam TERM || true
        wait_label_gone slam 10 || true
    fi

    # Stop remaining support nodes.
    if [[ -s "$pids_file" ]]; then
        while read -r label pid born; do
            [[ $label == slam ]] && continue
            if alive "$pid" "$born"; then
                kill -INT "$pid" 2>/dev/null || true
            fi
        done < <(tac "$pids_file")
    fi
    for ((i=0; i<60; i++)); do
        remaining=0
        if [[ -s "$pids_file" ]]; then
            while read -r label pid born; do
                if alive "$pid" "$born"; then remaining=1; fi
            done < "$pids_file"
        fi
        (( remaining == 0 )) && break
        sleep .2
    done
    if (( remaining != 0 )) && [[ -s "$pids_file" ]]; then
        while read -r label pid born; do
            alive "$pid" "$born" && kill -TERM "$pid" 2>/dev/null || true
        done < "$pids_file"
        sleep 2
        while read -r label pid born; do
            alive "$pid" "$born" && kill -KILL "$pid" 2>/dev/null || true
        done < "$pids_file"
    fi
    rm -f "$pids_file"
    cleanup_run_processes "$run"

    if [[ -n "$pcd_path" && -f "$pcd_path" && -n "$out" ]]; then
        mkdir -p "$out"
        cp -a "$pcd_path" "$out/scans.pcd"
        echo "PCD 已保存: $out/scans.pcd"
        start_stat=$(meta_value PCD_START_STAT || true)
        end_stat=$(stat -c '%Y:%s' "$pcd_path" 2>/dev/null || true)
        if [[ -n "$start_stat" && "$start_stat" == "$end_stat" ]]; then
            echo "警告: $pcd_path 的修改时间/大小未变化，点云可能未写入" >&2
        fi
    elif [[ -n "$out" ]]; then
        echo "警告: 未找到 PCD 文件 ${pcd_path:-unknown}；确认 point_lio 是优雅退出而非被强制终止" >&2
    fi
    if [[ -n "$out" ]]; then
        echo "本次输出目录: $out"
    fi
    (( map_ok == 1 )) || true
}

mkdir -p "$state"
exec 9>"$state/lock"
flock -n 9 || { echo '已有建图/停止操作正在执行。' >&2; exit 1; }

if [[ $action == stop ]]; then
    source "$tools/nav_env.sh"
    stop_owned
    exit 0
fi

source "$tools/nav_env.sh"
cd "$NAV_RELEASE"

if [[ $action == check ]]; then
    python3 "$tools/navigation_diagnostics/nav_preflight.py"
    pcd_dir="$HOME/ros_ws/src/pb2025_sentry_nav_kaiwu/point_lio/PCD"
    [[ -d "$pcd_dir" ]] || { echo "缺少 PCD 目录: $pcd_dir" >&2; exit 1; }
    command -v ros2 >/dev/null
    command -v rviz2 >/dev/null
    ros2 pkg prefix nav2_map_server >/dev/null
    [[ -r "$tools/slam_mapping.rviz" ]] || { echo "缺少 RViz 配置: $tools/slam_mapping.rviz" >&2; exit 1; }
    bash -n "$tools/start_slam_pcd.sh"
    echo "离线预检通过（仅 SLAM 建图 + PCD 保存 + RViz 可视化，不含导航）"
    exit 0
fi

if [[ $action == status ]]; then
    if ! running; then
        echo '没有本入口管理的进程。'
        exit 1
    fi
    [[ -r "$meta_file" ]] && cat "$meta_file"
    echo '--- 进程 ---'
    [[ -r "$pids_file" ]] && cat "$pids_file"
    command -v ros2 >/dev/null && ros2 node list 2>/dev/null | head -60 || true
    exit 0
fi

if running || fuser /dev/ttyACM0 >/dev/null 2>&1 ||
   ss -Hlun | grep -E ':(56101|56201|56301|56401|56501)[[:space:]]' >/dev/null; then
    echo '原有进程或设备仍在使用，未启动第二套建图。' >&2
    exit 1
fi
if pgrep -af 'nav_spin_request.py|standard_robot_pp_ros2_node' >/dev/null 2>&1; then
    echo '检测到已有驱动或自转请求进程，未启动第二套建图。' >&2
    exit 1
fi
[[ -r /dev/ttyACM0 && -w /dev/ttyACM0 ]] || { echo '串口不可用。' >&2; exit 1; }
python3 "$tools/navigation_diagnostics/nav_preflight.py"

run="$(mktemp -d "$state/run.XXXXXXXX")"
active_run="$run"
ln -sfn "$run" "$state/latest"
export ROS_LOG_DIR="$run/ros"
mkdir -p "$ROS_LOG_DIR"
: > "$pids_file"
stamp="$(date +%Y%m%d-%H%M%S)"
out="$HOME/maps/slam_$stamp"
mkdir -p "$out"
rm -f "$meta_file"
mapping_params="$run/nav2_mapping.yaml"

# Build a temporary mapping config: merge mppi_chassis overrides for the TF
# configuration, enable Point-LIO PCD saving, and resolve the Livox config path.
python3 - "$mapping_params" <<'PY'
import os
import sys
from pathlib import Path
import yaml
release = Path(os.environ['NAV_RELEASE'])
share = release / 'install/pb2025_nav_bringup/share/pb2025_nav_bringup'
params = yaml.safe_load((share / 'config/reality/nav2_params.yaml').read_text())
overrides = yaml.safe_load((share / 'config/reality/mppi_chassis.yaml').read_text())
for node, configuration in overrides.items():
    params[node]['ros__parameters'].update(configuration['ros__parameters'])
lio = params['point_lio']['ros__parameters']['pcd_save']
lio['pcd_save_en'] = True
lio['interval'] = -1
params['livox_ros_driver2']['ros__parameters']['user_config_path'] = str(
    share / 'config/reality/mid360_user_config.json')
Path(sys.argv[1]).write_text(yaml.safe_dump(params, sort_keys=False))
PY

pcd_default="$HOME/ros_ws/src/pb2025_sentry_nav_kaiwu/point_lio/PCD/scans.pcd"
[[ -f "$pcd_default" ]] && cp -a "$pcd_default" "$out/scans_before.pcd"

echo "本次日志 $run"
trap 'stop_owned || true' EXIT
trap 'exit 130' INT TERM HUP

spawn() {
    local label=$1 pid born
    shift
    setsid nohup env --default-signal=INT "$@" 9>&- </dev/null >"$run/$label.log" 2>&1 &
    pid=$!
    born=$(awk '{print $22}' "/proc/$pid/stat")
    printf '%s %s %s\n' "$label" "$pid" "$born" >> "$pids_file"
}

verify_children() {
    local label pid born
    while read -r label pid born; do
        alive "$pid" "$born" || { echo "$label 启动失败，查看 $run/$label.log" >&2; return 1; }
    done < "$pids_file"
}

# Hardware/interface + TF support required by SLAM; no Nav2 nodes are started.
spawn driver ros2 launch standard_robot_pp_ros2 standard_robot_pp_ros2.launch.py \
    use_gimbal_manager:=False use_robot_description:=False use_respawn:=False
sleep 1.5
verify_children
spawn livox env LD_LIBRARY_PATH="$LIVOX_ISOLATED_LIB_DIR${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
    ros2 run livox_ros_driver2 livox_ros_driver2_node \
    --ros-args --params-file "$mapping_params" -r __node:=livox_ros_driver2
spawn imu_rotator ros2 run sentry_robot_comm imu_frame_rotator
spawn lidar_mount_tf ros2 run tf2_ros static_transform_publisher \
    --frame-id gimbal_yaw --child-frame-id front_mid360
spawn lidar_physical_tf ros2 run tf2_ros static_transform_publisher \
    --x 0.0 --y 0.15 --z 0.42 --roll 0.0 \
    --pitch 1.0471975512 --yaw 1.5707963268 \
    --frame-id gimbal_yaw --child-frame-id livox_physical
spawn loam_interface ros2 run loam_interface loam_interface_node \
    --ros-args --params-file "$mapping_params" -r __node:=loam_interface
spawn sensor_scan ros2 run sensor_scan_generation sensor_scan_generation_node \
    --ros-args --params-file "$mapping_params" -r __node:=sensor_scan_generation
spawn fake_vel ros2 run fake_vel_transform fake_vel_transform_node \
    --ros-args --params-file "$mapping_params" -r __node:=fake_vel_transform
spawn filter python3 "$tools/pointcloud_self_filter.py" --ros-args -p filter_ground:=true
spawn slam ros2 launch pb2025_nav_bringup slam_launch.py \
    params_file:="$mapping_params" use_sim_time:=false autostart:=true use_respawn:=false

for ((i=0;i<60;i++)); do
    verify_children
    if grep -qE '\[lifecycle_manager_slam\].*Managed nodes are active' "$run/slam.log"; then
        break
    fi
    sleep 1
done
if (( i == 60 )); then echo "SLAM 激活超时，查看 $run/slam.log" >&2; exit 1; fi
verify_children
pcd_root=$(grep -m1 -oE '/[^ ]*point_lio/ file opened' "$run/slam.log" 2>/dev/null | sed 's/ file opened//' || true)
if [[ -n "$pcd_root" && -d "${pcd_root}PCD" ]]; then
    pcd_path="${pcd_root}PCD/scans.pcd"
else
    pcd_path="$pcd_default"
fi
start_stat=$(stat -c '%Y:%s' "$pcd_path" 2>/dev/null || echo '')
{
    echo "OUT=$out"
    echo "RUN=$run"
    echo "PCD_PATH=$pcd_path"
    echo "PCD_START_STAT=$start_stat"
    echo "STARTED_AT=$stamp"
} > "$meta_file"

trap - EXIT INT TERM HUP

# Fall back to the Jetson local GNOME display when launched over plain SSH.
detect_rviz_display() {
    local auth
    if [[ -n ${DISPLAY:-} ]]; then
        return 0
    fi
    [[ -S /tmp/.X11-unix/X0 ]] || return 1
    export DISPLAY=:0
    if [[ -z ${XAUTHORITY:-} ]]; then
        for auth in "/run/user/$(id -u)/gdm/Xauthority" "$HOME/.Xauthority"; do
            if [[ -r "$auth" ]]; then
                export XAUTHORITY="$auth"
                break
            fi
        done
    fi
    if command -v xset >/dev/null 2>&1; then
        timeout 2s xset q >/dev/null 2>&1 || return 1
    fi
    return 0
}

if (( rviz_enabled )); then
    if detect_rviz_display; then
        rviz_config="$tools/slam_mapping.rviz"
        [[ -r "$rviz_config" ]] || \
            rviz_config="$NAV_RELEASE/install/pb2025_nav_bringup/share/pb2025_nav_bringup/rviz/nav2_default_view.rviz"
        if [[ -n ${XAUTHORITY:-} ]]; then
            spawn rviz env DISPLAY="$DISPLAY" XAUTHORITY="$XAUTHORITY" rviz2 -d "$rviz_config"
        else
            spawn rviz env DISPLAY="$DISPLAY" rviz2 -d "$rviz_config"
        fi
        sleep 2.5
        if label_pid rviz >/dev/null; then
            echo "RViz 可视化已启动（DISPLAY=$DISPLAY）。"
        else
            echo "警告: RViz 启动失败，查看 $run/rviz.log（SLAM 仍在运行）。" >&2
        fi
    else
        echo "提示: 未检测到可用图形显示，跳过 RViz；可在本地桌面启动或 ssh -X 后重试。" >&2
    fi
fi

echo "SLAM 建图已激活（不含 Nav2 导航），Point-LIO PCD 保存已开启。"
echo "输出目录: $out"
echo "关闭 RViz 窗口不会停止建图；结束并保存栅格地图和 PCD: bash ~/start_slam_pcd.sh stop"
