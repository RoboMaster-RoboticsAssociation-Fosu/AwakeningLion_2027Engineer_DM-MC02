#!/usr/bin/env bash
# Started exclusively by the USB bridge after H7 selects a new session/epoch.
set -eo pipefail
[[ $# == 2 && $1 =~ ^[0-9]+$ && $2 =~ ^[0-9]+$ ]] || exit 2
cd -- "$(dirname -- "$(readlink -f "$0")")"
# An installed colcon overlay already sources its recorded VR and Jazzy underlays.
source install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ARM_IMPEDANCE_GRANT="$1/$2" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-183}"
source ./compare_network.sh
compare_network "${ARM_IMPEDANCE_PI_IP:-10.42.0.1}" board
exec ros2 launch right_arm_impedance_sim pi_compare.launch.py
