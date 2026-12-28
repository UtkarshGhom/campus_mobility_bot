#!/usr/bin/env bash
# Usage: ./launch.sh [--headless] [--software] [extra gz sim args]
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GZ_SIM_RESOURCE_PATH="$HERE/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
if ! command -v gz >/dev/null; then
  [ -f /opt/ros/lyrical/setup.bash ] && source /opt/ros/lyrical/setup.bash
fi
command -v gz >/dev/null || { echo "gz not found. Install: sudo apt install ros-lyrical-ros-gz" >&2; exit 1; }
if grep -qi microsoft /proc/version; then
  export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
  export GALLIUM_DRIVER=d3d12
  export QT_QPA_PLATFORM=xcb
fi
ARGS=(-r -v 3)
while [[ "${1:-}" == --headless || "${1:-}" == --software ]]; do
  [[ $1 == --headless ]] && ARGS+=(-s --headless-rendering)
  [[ $1 == --software ]] && export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
  shift
done
exec gz sim "${ARGS[@]}" "$@" "$HERE/world.sdf"
