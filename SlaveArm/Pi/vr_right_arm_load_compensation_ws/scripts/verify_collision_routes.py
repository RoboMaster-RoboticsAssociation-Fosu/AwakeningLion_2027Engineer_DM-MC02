#!/usr/bin/env python3
"""Check Roll2 travel and collision reporting in the installed single-arm model."""
import json
import math
import subprocess
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory


def check_routes(elbow, angles, obstacles=()):
    """Sweep Roll2 from the common anchor with the fingers at mid travel."""
    package = "arm_v2_cat_vr"
    binary = Path(get_package_prefix(package)) / "lib" / package / "right_arm_plan"
    model = Path(get_package_share_directory(package)) / "model"
    anchor = [0., .3945, 0., elbow, 0., 0., 0.]
    joints = {f"right_link_{i:03d}_joint": q for i, q in enumerate(anchor, 2)}
    joints.update(right_link_009_1_joint=0., right_link_009_2_joint=0.)
    routes = []
    for angle in angles:
        target = anchor.copy()
        target[4] = math.radians(angle)
        routes.append([target])
    request = dict(joints=joints, routes=routes, obstacles=list(obstacles))
    return subprocess.run([binary, model, "--check-routes"], input=json.dumps(request),
                          text=True, capture_output=True)


def check_vr_recovery_poses():
    """Replay the VR HOME snapshot and both sides of the Link4/Link6 contact boundary."""
    package = "arm_v2_cat_vr"
    binary = Path(get_package_prefix(package)) / "lib" / package / "right_arm_plan"
    model = Path(get_package_share_directory(package)) / "model"
    q = [2.7345, 1.2743, -1.2591, 2.4836, -.252, -.8486, -6.8257]
    joints = {f"right_link_{i:03d}_joint": angle for i, angle in enumerate(q, 2)}
    finger = (2 * .767 - 1) * math.pi / 12
    joints.update(right_link_009_1_joint=finger, right_link_009_2_joint=finger)
    request = dict(arm="right", mode="initial", joints=joints, obstacles=[])
    plan = subprocess.run([binary, model, "/dev/stdin", "/dev/null"], input=json.dumps(request),
                          capture_output=True, text=True, check=True)
    assert "search_ms=0.000" in plan.stdout and "waypoints=2 " in plan.stdout, plan.stdout

    # A 0.395 mm nominal CAD gap was lost to the old round cap. The second
    # snapshot intersects actual CAD triangles and must still reject the start.
    for elbow, roll, clear in [(1.899545, -1.57, True), (1.737311, -2., False)]:
        q[3:5] = elbow, roll
        joints.update(right_link_005_joint=elbow, right_link_006_joint=roll)
        route = subprocess.run([binary, model, "--check-routes"],
                               input=json.dumps(dict(joints=joints, routes=[[q]], obstacles=[])),
                               capture_output=True, text=True)
        if clear:
            assert route.returncode == 0 and json.loads(route.stdout)[0]["valid"], route
        else:
            assert route.returncode and "Invalid start: Self collision: right_link_004 / right_link_006" in route.stderr, route
    print("VR straight HOME, Link4/Link6 nominal gap and invalid start passed")


def main():
    """Exercise full travel, a known surface contact, joint bounds and a scene obstacle."""
    check_vr_recovery_poses()
    ready = check_routes(.5324, [-180, 180, 183])
    ready.check_returncode()
    routes = json.loads(ready.stdout)
    assert [route["valid"] for route in routes] == [True, True, False], routes
    assert routes[2]["reason"] == "Joint bounds: right_link_006_joint", routes

    folded = check_routes(2.25, [-125])
    folded.check_returncode()
    contact, = json.loads(folded.stdout)
    assert contact == {"valid": False, "segment": 0,
                       "reason": "Self collision: right_link_004 / right_link_006"}, contact

    box = dict(name="verification_box", shape="box", size=[3, 3, 3],
               pose=dict(xyz=[0, 0, 0], xyzw=[0, 0, 0, 1]))
    blocked = check_routes(.5324, [0], [box])
    assert blocked.returncode and "Invalid start: Obstacle collision:" in blocked.stderr, blocked
    print("Roll2 full sweeps, folded-arm contact, joint limits and obstacle checks passed")


if __name__ == "__main__":
    main()
