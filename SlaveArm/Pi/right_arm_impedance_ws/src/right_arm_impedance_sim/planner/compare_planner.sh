#!/usr/bin/env bash
# Build or locate the isolated planner used by the hardware-comparison entry.
# Other launches continue to resolve their original arm_v2_cat_vr package.
set -eo pipefail
here=$(dirname "$(readlink -f "$0")")
planner=${RIGHT_ARM_VR_WS:-$HOME/workspace/vr_right_arm_ws}
package=arm_v2_cat_vr
patch_file="$here/coordinated.patch"
base=$(ros2 pkg prefix "$package")
if [[ -f "$base/share/$package/.coordinated_planner" ]]; then
    printf '%s\n' "$base"
    exit 0
fi
cache="${XDG_CACHE_HOME:-$HOME/.cache}/right_arm_impedance_sim/compare_planner"
mkdir -p "$cache"
exec 9>"$cache/build.lock"
flock 9
# Each cached prefix contains both the native resources and the tested replacement.
# Hash both inputs so rebuilding the ordinary planner also refreshes this private copy.
digest=$({
    sha256sum < "$patch_file"
    find -L "$base" "$planner/src/$package" "$planner/src/arm_v2_cat_motion" "$planner/planner" \
        -type f ! -path '*/__pycache__/*' -print0 | sort -z | xargs -0r sha256sum
} | sha256sum | cut -c1-32)
prefix="$cache/$digest"
if [[ ! -x "$prefix/lib/$package/right_arm" ]]; then
    stage=$(mktemp -d "$cache/.build.XXXXXX")
    trap 'rm -rf -- "$stage"' EXIT
    mkdir -p "$stage/src"
    cp -aL "$planner/src/$package" "$stage/src/"
    for dep in arm_v2_cat_gui arm_v2_cat_motion arm_v2_cat_direct_control; do
        ln -s "$planner/src/$dep" "$stage/src/$dep"
    done
    ln -s "$planner/planner" "$stage/planner"
    (cd "$stage/src/$package" && patch --batch --forward -p1 < "$patch_file") >&2
    (cd "$stage" && colcon build --base-paths "src/$package" --packages-select "$package" \
        --cmake-target right_arm --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF) >&2
    cp -aL "$base" "$stage/prefix"
    install -m755 "$stage/build/$package/right_arm" "$stage/prefix/lib/$package/right_arm"
    cp "$stage/src/$package/config/right_arm.yaml" "$stage/prefix/share/$package/config/"
    touch "$stage/prefix/share/$package/.coordinated_planner"
    mv "$stage/prefix" "$prefix"
fi
printf '%s\n' "$prefix"
