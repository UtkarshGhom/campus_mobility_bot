#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$HERE/ros2_ws/install/setup.bash"
export GZ_SIM_RESOURCE_PATH="$HERE/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

if grep -qi microsoft /proc/version; then
  export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
  export GALLIUM_DRIVER=d3d12
  export QT_QPA_PLATFORM=xcb
fi

HEADLESS="false"
if [[ "${1:-}" == "--headless" ]]; then
  HEADLESS="true"
fi

exec ros2 launch campus_fleet_sim fleet_sim.launch.py headless:="$HEADLESS"
