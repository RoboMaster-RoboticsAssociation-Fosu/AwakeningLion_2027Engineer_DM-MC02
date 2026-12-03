#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "$1/install/right_arm/setup.bash"
exec python3 "$(dirname "$0")/preview.py"

