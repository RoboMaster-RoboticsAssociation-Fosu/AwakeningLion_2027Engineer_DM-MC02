#!/usr/bin/env bash
# Build a source copy for numerical and local DDS tests. Only simulated joints are published.
set -eo pipefail
package=$(cd "$(dirname "$0")/.." && pwd)
workspace=$(cd "$package/../.." && pwd)
planner=${RIGHT_ARM_VR_WS:-$HOME/workspace/vr_right_arm_ws}
case "${1:-}" in
    follow) test_script=measure_follow.py ;;
    force) test_script=measure_contact_matrix.py ;;
    *) echo 'Usage: run_offline_candidate.sh {follow|force} [measurement arguments]' >&2; exit 2 ;;
esac
shift
source /opt/ros/jazzy/setup.bash
source "$planner/install/right_arm/setup.bash"
source "$workspace/install/setup.bash"
scratch=$(mktemp -d)
trap 'rm -rf -- "$scratch"' EXIT
mkdir -p "$scratch/src" "$scratch/vr/src"
cp -aL "$package" "$scratch/src/right_arm_impedance_sim"
cp -aL "$planner/src/arm_v2_cat_vr" "$scratch/vr/src"
for other in arm_v2_cat_gui arm_v2_cat_motion arm_v2_cat_direct_control; do
    ln -s "$planner/src/$other" "$scratch/vr/src/$other"
done
ln -s "$planner/planner" "$scratch/vr/planner"
cd "$scratch"
patch --batch --forward -p1 < "$workspace/results/interaction_offline.patch"
packages=(right_arm_impedance_sim)
if [[ "$test_script" == measure_follow.py ]]; then packages+=(arm_v2_cat_vr); fi
colcon build --base-paths src vr/src/arm_v2_cat_vr --packages-select "${packages[@]}" --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF >&2
source install/local_setup.bash
export OPENBLAS_NUM_THREADS=1 PYTHONPATH="$scratch/install/right_arm_impedance_sim/lib/right_arm_impedance_sim:${PYTHONPATH:-}"
python3 "$scratch/src/right_arm_impedance_sim/test/$test_script" "$@"

