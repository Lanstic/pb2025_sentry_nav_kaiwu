# Source from the deployed release tree. Keep interactive shell options intact.
NAV_TOOLS="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
NAV_RELEASE="$(cd "$NAV_TOOLS/../.." && pwd -P)" || return 1
export NAV_RELEASE NAV_TOOLS
for setup in "$HOME/ros_ws/install/setup.bash" "$NAV_RELEASE/install/local_setup.bash"; do
    if [[ ! -r "$setup" ]]; then echo "缺少工作区环境 $setup" >&2; return 1; fi
    source "$setup" || return 1
done
export LIVOX_ISOLATED_LIB_DIR="$NAV_RELEASE/sdk/lib"
export FASTRTPS_DEFAULT_PROFILES_FILE="$NAV_TOOLS/navigation_diagnostics/nav_udp.xml"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1
