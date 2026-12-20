#!/usr/bin/env bash
# Start the T100 (Agras) lidar driver on dedicated /t100/* topics.
# The driver receives raw sensor-frame points; t100_cloud_adapter applies the
# gimbal_yaw -> t100_link mount TF and forwards near-field points to odom.
set -uo pipefail
root="${SENTRY_T100_DRIVER_DIR:-$HOME/t100_lidar_driver}"
period="${SENTRY_T100_FRAME_PERIOD:-0.1}"
exe="$root/install/mid360_agras_ros/lib/mid360_agras_ros/mid360_agras_node"
if [[ ! -x "$exe" ]]; then
    echo "缺少 T100 驱动可执行文件: $exe" >&2
    exit 1
fi
if [[ -f "$root/tools/mid360_fov.py" ]]; then
    if ! timeout "${SENTRY_T100_UNLOCK_TIMEOUT:-8}" python3 "$root/tools/mid360_fov.py" --unlock; then
        echo "T100 unlock 跳过或失败，继续启动驱动" >&2
    fi
fi
exec "$exe" --ros-args \
    -r __node:=t100_lidar \
    -p lidar_ip:=192.168.1.10 \
    -p bind_ip:=192.168.1.20 \
    -p point_port:=60001 \
    -p imu_port:=60003 \
    -p frame_period:="$period" \
    -p frame_id:=t100_link \
    -p lidar_topic:=/t100/lidar \
    -p imu_topic:=/t100/imu \
    -p cloud_topic:=/t100/points
