#!/usr/bin/env bash
# Isolated ROS 2 Humble checks on this host; no configuration is installed globally.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
echo "26772105a5e6397950bc4ce437d0310dea9b5c0fa6168763b94db1335f0a97fd  $here/local_udp.xml" | sha256sum --check --status
export ROS_DOMAIN_ID=87
export FASTRTPS_DEFAULT_PROFILES_FILE="$here/local_udp.xml"
export ROS_LOCALHOST_ONLY=0
exec "$@"
