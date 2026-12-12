#!/usr/bin/env python3
"""Test production VR TCP gestures against real GenericSystem feedback."""

import json
import socket
import time
import uuid
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class Probe(Node):
    def __init__(self):
        super().__init__("verify_right_arm_standalone")
        self.joints = {}
        self.status = {}
        self.sequence = 0
        self.session = uuid.uuid4().hex
        self.buffer = b""
        self.last_send = 0.0
        self.sub = self.create_subscription(JointState, "/joint_states", self.read_feedback, qos_profile_sensor_data)
        self.obstacles = self.create_publisher(String, "/right_arm/collision_objects", 1)
        urdf = Path(__file__).resolve().parents[1] / "src/arm_v2_cat_description/urdf/right_arm.urdf.xacro"
        self.parents = {j.find("child").get("link"): j for j in ET.parse(urdf).findall("joint")}
        self.hands = {
            side: dict(connected=True, pose_valid=True, input_valid=True, system_available=True, system_pressed=False,
                       menu_pressed=False, grip_pressed=False, position=[x, 1.0, 0.0], quaternion=[1., 0., 0., 0.], trigger=0.)
            for side, x in (("right", .4),)
        }
        self.references = {}
        self.axes = np.array([[0., 0., -1.], [-1., 0., 0.], [0., 1., 0.]])
        self.connection = socket.create_connection(("127.0.0.1", 18792), timeout=4)
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.connection.setblocking(False)

    def read_feedback(self, msg):
        if len(msg.name) == len(msg.position) == 9:
            self.joints = dict(zip(msg.name, msg.position))

    def pump(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now - self.last_send >= .010:
                self.sequence += 1
                frame = dict(type="frame", schema=2, sequence=str(self.sequence), session=self.session,
                             sample_mono_ms=str(time.monotonic_ns() // 1_000_000), **self.hands)
                self.connection.sendall(json.dumps(frame, separators=(",", ":")).encode() + b"\n")
                self.last_send = now
            try:
                chunk = self.connection.recv(16384)
                if not chunk:
                    raise RuntimeError("Backend closed the VR TCP stream")
                self.buffer += chunk
                while b"\n" in self.buffer:
                    line, self.buffer = self.buffer.split(b"\n", 1)
                    message = json.loads(line)
                    if message["type"] == "status":
                        self.status = message
            except BlockingIOError:
                pass
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(.001)

    def wait(self, condition, seconds, description):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if condition():
                return
            self.pump(.025)
        raise RuntimeError(f"{description}: status={self.status} joints={self.joints}")

    def fk(self, side, joints):
        angles = dict(zip((f"{side}_link_{i:03d}_joint" for i in range(2, 9)), joints))
        chain = []
        link = side + "_tool0"
        while link != side + "_base_link":
            joint = self.parents[link]
            chain.append(joint)
            link = joint.find("parent").get("link")
        xyz = np.zeros(3)
        rotation = Rotation.identity()
        for joint in reversed(chain):
            origin = joint.find("origin")
            if origin is not None:
                xyz += rotation.apply(np.fromstring(origin.get("xyz", "0 0 0"), sep=" "))
                rotation *= Rotation.from_euler("xyz", np.fromstring(origin.get("rpy", "0 0 0"), sep=" "))
            if joint.get("type") != "fixed":
                axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                rotation *= Rotation.from_rotvec(axis / np.linalg.norm(axis) * angles[joint.get("name")])
        return xyz, rotation

    def arm(self, side):
        return np.array([self.joints[f"{side}_link_{i:03d}_joint"] for i in range(2, 9)])

    def reference(self, side):
        hand = self.hands[side]
        w, x, y, z = hand["quaternion"]
        self.references[side] = np.array(hand["position"]), Rotation.from_quat([x, y, z, w]), self.fk(side, self.arm(side))

    def set_target(self, side, joints):
        target = self.fk(side, joints)
        position, orientation, (ref_xyz, ref_rotation) = self.references[side]
        xyz, rotation = target
        axes = Rotation.from_matrix(self.axes)
        self.hands[side]["position"] = (position + self.axes.T @ (xyz - ref_xyz)).tolist()
        x, y, z, w = (axes.inv() * rotation * ref_rotation.inv() * axes * orientation).as_quat()
        self.hands[side]["quaternion"] = [w, x, y, z]
        return target

    def pose_error(self, side, target):
        xyz, rotation = self.fk(side, self.arm(side))
        return float(np.linalg.norm(xyz - target[0])), float((rotation.inv() * target[1]).magnitude())

    def calibrate(self, side, settle_timeout=12):
        self.hands[side]["system_pressed"] = True
        self.pump(1.15)
        self.wait(lambda: self.status[side]["calibrated"] and self.status[side]["state"] == "detached",
                  settle_timeout, f"{side} system-button completion")
        self.hands[side]["system_pressed"] = False
        self.pump(.25)
        self.reference(side)

    def menu(self, side):
        self.hands[side]["menu_pressed"] = True
        self.pump(.09)
        self.hands[side]["menu_pressed"] = False
        self.wait(lambda: self.status[side]["executing"], 5, f"{side} menu starts executing")


def main():
    rclpy.init()
    probe = Probe()
    try:
        probe.wait(lambda: len(probe.joints) == 9 and probe.status.get("ready"), 12, "GenericSystem readiness")
        assert probe.status["backend"] == "standalone_fcl"
        assert "left" not in probe.status
        assert all(name.startswith("right_") for name in probe.joints)
        for i in (1, 2):
            assert abs(probe.joints[f"right_link_009_{i}_joint"] - np.pi / 12) < 1e-8
        graph = probe.get_node_names()
        assert "move_group" not in graph and "vr_right_arm" in graph
        probe.pump(.25)
        probe.calibrate("right")
        assert np.max(np.abs(probe.arm("right"))) < .0002
        target = probe.set_target("right", [-.34, .35, 0., .48, 0., 0., 0.])
        fingers_before = [probe.joints[f"right_link_009_{i}_joint"] for i in (1, 2)]
        probe.menu("right")
        # Moving the preview and pressing Grip during execution must not redirect the locked target.
        probe.hands["right"]["position"][0] += .12
        probe.hands["right"]["grip_pressed"] = True
        probe.hands["right"]["trigger"] = 1.
        probe.wait(lambda: probe.status["right"]["state"] == "detached", 10, "locked menu trajectory completes")
        menu_error = probe.pose_error("right", target)
        assert menu_error[0] <= .0011 and menu_error[1] <= .0101, menu_error
        assert all(abs(probe.joints[f"right_link_009_{i}_joint"] - start) < 1e-5
                   for i, start in enumerate(fingers_before, 1))
        probe.hands["right"]["grip_pressed"] = False
        probe.hands["right"]["trigger"] = 0.
        probe.pump(.20)
        probe.hands["right"]["grip_pressed"] = True
        probe.pump(.15)
        probe.reference("right")
        # Test local continuation from the nonsingular reached pose. Calibration
        # and return exercise the fully extended initial pose independently.
        follow_joints = probe.arm("right").copy()
        follow_joints[0] += .025
        follow_target = probe.set_target("right", follow_joints)
        probe.wait(lambda: max(probe.pose_error("right", follow_target)) < .002, 5, "Grip geometric continuation")
        follow_error = probe.pose_error("right", follow_target)
        probe.hands["right"]["grip_pressed"] = False
        probe.pump(.15)
        probe.calibrate("right")
        assert np.max(np.abs(probe.arm("right"))) < .0002

        probe.set_target("right", [-.34, .35, 0., .48, 0., 0., 0.])
        probe.menu("right")
        world = [{"name": "verification_box", "shape": "box", "size": [3, 3, 3],
                  "pose": {"xyz": [0, 0, 0], "xyzw": [0, 0, 0, 1]}}]
        probe.obstacles.publish(String(data=json.dumps(world)))
        probe.wait(lambda: probe.status["right"]["collision"] and not probe.status["right"]["executing"],
                   5, "FCL obstacle stops an executing path")
        stopped = probe.arm("right").copy()
        probe.obstacles.publish(String(data="[]"))
        probe.pump(.3)
        assert not probe.status["right"]["executing"]
        assert np.max(np.abs(probe.arm("right") - stopped)) < 1e-4
        print(json.dumps({"backend": "standalone_fcl", "move_group": False, "menu_pose_error": menu_error,
                          "follow_pose_error": follow_error,
                          "passed": ["right-arm calibration", "menu locks target and fingers", "return from extension",
                                     "Grip follows", "live FCL stop and no resume"]}, indent=2))
    finally:
        probe.connection.close()
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
