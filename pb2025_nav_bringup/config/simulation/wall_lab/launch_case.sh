#!/usr/bin/env bash
set -eu
: "${WALL_BUILD:?set WALL_BUILD to your local build directory}"
: "${WALL_RESULTS:?set WALL_RESULTS to an output directory}"
: "${WALL_BAG:?set WALL_BAG to the archived static bag}"
: "${WALL_LIO:?set WALL_LIO to the local replay binary}"
domain=${WALL_DOMAIN:-188}
[[ $domain =~ ^1[89][0-9]$ ]] || exit 2
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="$domain" RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="$WALL_BUILD"
export IGN_IP=127.0.0.1 IGN_PARTITION="wall_lab_${domain}_$$"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER
ulimit -c 0
exec python3 -u "$(dirname "$0")/run.py" "$@"
