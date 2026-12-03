#!/usr/bin/env bash
# Start the passive Pi observer without acquiring a motion connection.
set -eo pipefail
workspace="${1:?Expected path to the right-arm ROS workspace}"
shift
adapter="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/right_arm/setup.bash"
exec ros2 launch "$adapter/h7_observer.launch.py" "$@"
