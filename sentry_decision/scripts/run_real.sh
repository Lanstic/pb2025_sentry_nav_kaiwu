#!/usr/bin/env bash
# Launch sentry_decision on the Jetson against the real navigation stack.
# Usage: ~/ros_ws/decision_ws/run_decision.sh [groot_port:=5555] [...]
set -eo pipefail
ws="${SENTRY_DECISION_WS:-$HOME/ros_ws/decision_ws}"
if [[ ! -r "$ws/install/local_setup.bash" ]]; then
    echo "decision workspace not built: $ws/install/local_setup.bash" >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
source "$ws/install/local_setup.bash"
if [[ -e "$HOME/start_nav.sh" ]]; then
    nav_tools="$(dirname "$(readlink -f "$HOME/start_nav.sh")")"
    profile="$nav_tools/navigation_diagnostics/nav_udp.xml"
    if [[ -r "$profile" ]]; then
        export FASTRTPS_DEFAULT_PROFILES_FILE="$profile"
    fi
fi
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
export PYTHONDONTWRITEBYTECODE="${PYTHONDONTWRITEBYTECODE:-1}"
libs=("$ws/btcpp4_install/lib" "$ws/install/sentry_decision_msgs/lib")
for lib in "${libs[@]}"; do
    if [[ -d "$lib" ]]; then
        export LD_LIBRARY_PATH="$lib:${LD_LIBRARY_PATH:-}"
    fi
done
exec ros2 launch sentry_decision decision.launch.py "$@"
