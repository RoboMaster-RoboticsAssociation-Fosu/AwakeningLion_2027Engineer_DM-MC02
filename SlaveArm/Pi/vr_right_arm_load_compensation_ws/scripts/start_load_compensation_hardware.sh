#!/usr/bin/env bash
# Desktop model and operator forwarding for the physical Pi/H7 chain.
set -eo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/right_arm/setup.bash"
source "$workspace/scripts/compare_network.sh"
host=10.42.0.1
for argument in "$@"; do
    if [[ $argument == pi_host:=* ]]; then host=${argument#pi_host:=}; fi
done
compare_network "$host" desktop
export ROS_DOMAIN_ID=183 QT_QPA_PLATFORM=xcb
exec ros2 launch "$workspace/src/right_arm_impedance_sim/launch/desktop_hardware.launch.py" "$@"
