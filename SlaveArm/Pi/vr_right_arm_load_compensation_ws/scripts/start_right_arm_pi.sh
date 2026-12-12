#!/usr/bin/env bash
# All position-control ROS actors start with systemd and wait for an H7 selection.
set -eo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/right_arm/setup.bash"
source "$workspace/scripts/compare_network.sh"
compare_network "${ARM_LOAD_DISPLAY_HOST:-10.42.0.1}" board
export ROS_DOMAIN_ID=183
exec ros2 launch right_arm_impedance_sim pi_hardware.launch.py \
    "bridge_port:=${ARM_IMPEDANCE_IPC_PORT:-18791}" posture_adjustment:=false
