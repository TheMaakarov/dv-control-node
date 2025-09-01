#!/usr/bin/env bash

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WKSP_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
if [ -f "$WKSP_ROOT/install/setup.bash" ]; then
    source "$WKSP_ROOT/install/setup.bash"
fi

echo "Running: 'ros2 run driverless control_node --ros-args --params-file $SCRIPT_DIR/mpc_ros_params.yaml'"
echo
exec ros2 run driverless control_node