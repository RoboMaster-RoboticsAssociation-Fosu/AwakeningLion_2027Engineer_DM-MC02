#!/usr/bin/env bash
# Start only an isolated simulation or recorded-reference replay. No hardware bridge is launched.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
workspace=${RIGHT_ARM_IMPEDANCE_WS:-$(cd "$here/../../../.." && pwd)}
planner=${RIGHT_ARM_VR_WS:-$HOME/workspace/vr_right_arm_ws}
mode=${1:-}
case "$mode" in
    trace) shift; exec python3 "$here/timing_trace.py" "$@" ;;
    force|replay|follow) shift ;;
    *) echo "Usage: run.sh {force|replay|follow} POSE AXIS SIGN MASS, or run.sh trace FILE.jsonl" >&2; exit 2 ;;
esac
if [[ $# != 4 ]]; then echo "Expected POSE AXIS SIGN MASS, e.g. 2 z -1 0.4" >&2; exit 2; fi
source /opt/ros/jazzy/setup.bash
source "$planner/install/right_arm/setup.bash"
source "$workspace/install/setup.bash"
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
sim=right_arm_impedance_sim
export PYTHONPATH="$workspace/install/$sim/lib/$sim:${PYTHONPATH:-}"
if [[ "$mode" != follow ]]; then
    python3 "$here/trial.py" "$mode" "$@" --pack "$workspace/results/delay_study_cases.zip"
    exit
fi
# Resolve the same coordinated planner and predictive preview as the installed CoRig entry.
prefix=$("$workspace/compare_planner.sh")
export AMENT_PREFIX_PATH="$prefix:$AMENT_PREFIX_PATH"
python3 "$here/../measure_follow.py" --pose "$1" --axis "$2" --sign "$3" --mass "$4" --scale 1 --domain 217 --planner-feedback-ms 40 --predictive-effort
