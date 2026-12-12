#!/usr/bin/env bash
# Build only the SDK shared library. Do not install over the system SDK.
set -euo pipefail
sdk=${1:-$HOME/Livox-SDK2}
dst=${2:-$PWD/isolated}
test -f "$sdk/sdk_core/CMakeLists.txt" || { echo "Missing Livox-SDK2 source at $sdk" >&2; exit 2; }
mkdir -p "$dst"
dst=$(realpath "$dst")
# Hide the bundled spdlog C++ symbols, including the vtable and RTTI.
# ROS 2 loads a different version of spdlog in the same process.
cat > "$dst/private.map" <<'MAP'
{
  local: *6spdlog*;
};
MAP
cmake -S "$sdk" -B "$dst/build" "-DCMAKE_SHARED_LINKER_FLAGS=-Wl,--version-script=$dst/private.map"
cmake --build "$dst/build" --target livox_lidar_sdk_shared --parallel 3
lib=liblivox_lidar_sdk_shared.so
candidate="$dst/build/sdk_core/$lib"
nm -D "$candidate" > "$dst/symbols.txt"
if grep -q '6spdlog' "$dst/symbols.txt"; then
  echo "Unexpected public spdlog symbols in $candidate" >&2
  exit 1
fi
grep -q ' T LivoxLidarSdkInit$' "$dst/symbols.txt"
grep -q ' T LivoxLidarSdkUninit$' "$dst/symbols.txt"
mkdir -p "$dst/lib"
install -m 755 "$candidate" "$dst/lib/$lib.new"
mv -f "$dst/lib/$lib.new" "$dst/lib/$lib"
sha256sum "$dst/lib/$lib"
