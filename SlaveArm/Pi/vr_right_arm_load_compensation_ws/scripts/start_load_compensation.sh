#!/usr/bin/env bash
# Use the copied VR planner and the matched position-loop simulator.
set -eo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/right_arm/setup.bash"
export RIGHT_ARM_SIM_PYTHON="$workspace/.venv/bin/python"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-182}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
planner_share="$(ros2 pkg prefix --share arm_v2_cat_vr)"
export RIGHT_ARM_MARKER_CLIENT="$(ros2 pkg prefix arm_v2_cat_vr)/lib/libright_arm_marker_client_fix.so"
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://$planner_share/config/local_cyclonedds.xml}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec ros2 launch right_arm_impedance_sim combined.launch.py position_drive:=load_compensation "$@"
