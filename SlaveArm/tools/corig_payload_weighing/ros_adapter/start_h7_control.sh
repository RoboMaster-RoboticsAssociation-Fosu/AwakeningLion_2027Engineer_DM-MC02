#!/usr/bin/env bash
# Keep weighing ROS actions isolated from the simulator and other bench experiments.
set -eu
adapter=$(cd -- "$(dirname -- "$0")" && pwd)
exec bash "$adapter/start_gravity_control.sh" "$@" ros_domain_id:=79 gui:=false enable_vr_tcp:=false
