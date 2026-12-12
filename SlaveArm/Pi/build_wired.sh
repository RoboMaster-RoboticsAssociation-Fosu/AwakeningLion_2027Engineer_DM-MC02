#!/usr/bin/env bash
# Build a self-contained, non-deployed Linux workspace from the Windows source tree.
set -eo pipefail
src=$(cd -- "$(dirname -- "$0")" && pwd)
build=$(mktemp -d "${TMPDIR:-/tmp}/corig-wired.XXXXXXXX")
export PYTHONDONTWRITEBYTECODE=1
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
cmake -S "$src/arm_bridge" -B "$build/bridge-build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$build/arm_bridge"
cmake --build "$build/bridge-build" --parallel
cmake --install "$build/bridge-build"
export PYTHONPATH="$build/arm_bridge/scripts:${PYTHONPATH:-}"
source /opt/ros/jazzy/setup.bash
mkdir -p "$build/vr_right_arm_ws" "$build/right_arm_impedance_ws"
cp -a "$src/vr_right_arm_ws/planner" "$src/vr_right_arm_ws/src" "$build/vr_right_arm_ws/"
cp -a "$src/right_arm_impedance_ws/src" "$src/right_arm_impedance_ws/"*.sh "$build/right_arm_impedance_ws/"
(
    cd "$build/vr_right_arm_ws"
    colcon build --parallel-workers 1 --packages-up-to arm_v2_cat_vr --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
)
source "$build/vr_right_arm_ws/install/setup.bash"
cd "$build/right_arm_impedance_ws"
colcon build --packages-up-to right_arm_impedance_sim --cmake-args -DCMAKE_BUILD_TYPE=Release -DPI_NATIVE_CONTROLLER=ON -DARM_BRIDGE_INCLUDE="$build/arm_bridge/include"
python3 -m unittest discover -s "$src/arm_bridge/tests"
source install/setup.bash
export H7_COMPARE_UNDER_TEST="$PWD/install/right_arm_impedance_sim/lib/right_arm_impedance_sim/h7_compare"
python3 "$src/right_arm_impedance_ws/src/right_arm_impedance_sim/test/test_h7_compare.py"
printf 'Built ROS workspace: %s\n' "$PWD"
