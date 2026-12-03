#!/usr/bin/env bash
# Start the Pi/H7 adapter beside the separately installed right-arm ROS overlay.
set -eo pipefail
workspace="${1:?Expected path to the right-arm ROS workspace}"
shift
export ROS_DOMAIN_ID=182
adapter="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/right_arm/setup.bash"
if [[ "${1:-}" == --owner-stdin ]]; then
    shift
    if [[ "${1:-}" == --windows-pi-relay ]]; then
        relay_port="${2:?Expected Windows Pi relay port}"
        pi_host="${3:?Expected Pi host}"
        pi_port="${4:?Expected Pi TCP port}"
        shift 4
        # Windows localhost is reachable from WSL in mirrored networking mode.
        if [[ "$(wslinfo --networking-mode 2>/dev/null)" == mirrored ]]; then
            pi_host=127.0.0.1
            pi_port="$relay_port"
        fi
        set -- "$@" "host:=$pi_host" "pi_tcp_port:=$pi_port"
    fi
    exec python3 "$adapter/bench_floor.py" launch python3 "$adapter/run_owned_ros.py" \
        ros2 launch "$adapter/h7_bringup.launch.py" "$@"
fi
exec python3 "$adapter/bench_floor.py" launch ros2 launch "$adapter/h7_bringup.launch.py" "$@"
