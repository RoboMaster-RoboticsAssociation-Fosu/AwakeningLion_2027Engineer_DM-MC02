#!/usr/bin/env bash
# Start the right-arm GenericSystem simulation.
set -eo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
if [[ ! -f "$workspace/install/right_arm/setup.bash" ]]; then
    echo "Right-arm overlay is not built: $workspace/install/right_arm" >&2
    exit 1
fi
source "$workspace/install/right_arm/setup.bash"
exec ros2 launch arm_v2_cat_vr right_arm.launch.py enable_vr_tcp:=true "$@"
