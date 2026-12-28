#!/usr/bin/env bash
# Run on the Gazebo machine. Writes validation_runtime.log
cd "$(dirname "$0")"
export GZ_SIM_RESOURCE_PATH="$PWD/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
command -v gz >/dev/null || source /opt/ros/lyrical/setup.bash
LOG=validation_runtime.log
{
  echo "== versions"; gz sim --versions
  echo "== gpu"; command -v glxinfo >/dev/null && MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA glxinfo -B | grep -E "Device|renderer" || echo "install mesa-utils for GPU check"
  echo "== sdf check"; gz sdf -k world.sdf; gz sdf -k models/ait_campus/model.sdf
  echo "== headless run (60 s)"
  timeout -s INT 60 ./launch.sh --headless &
  PID=$!; sleep 40
  echo "== models"; timeout 10 gz model --list
  echo "== stats"; timeout 5 gz topic -e -n 1 -t /stats
  wait $PID
} 2>&1 | tee $LOG
echo "== problems found:"; grep -iE "\[err\]|\[error\]|unable|failed|could not" $LOG || echo "none matched"
