#!/usr/bin/env python3
"""Verify the original panel contracts against the native right-arm simulation."""

import json
import math
import time
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from scipy.spatial.transform import Rotation
from arm_v2_cat_interfaces.action import MoveArm
from arm_v2_cat_interfaces.msg import DirectTarget
from std_msgs.msg import Bool, String
from arm_v2_cat_interfaces.srv import SetEnergyTarget
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from visualization_msgs.msg import InteractiveMarkerFeedback, MarkerArray
from visualization_msgs.srv import GetInteractiveMarkers


class Check:
    def __init__(self, node):
        self.node = node
        self.positions = {}
        self.ready = False
        self.paths = None
        self.robot_preview = None
        self.states = node.create_subscription(JointState, "/joint_states", self.feedback, qos_profile_sensor_data)
        self.preview = node.create_subscription(MarkerArray, "/right_arm/planned_paths", self.path,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.ghost = node.create_subscription(MarkerArray, "/right_arm/planned_robot",
            lambda message: setattr(self, "robot_preview", message), 1)
        self.ready_sub = node.create_subscription(Bool, "/right/control_ready",
            lambda message: setattr(self, "ready", message.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.moves = ActionClient(node, MoveArm, "/right/move_arm")
        self.mode = node.create_client(SetBool, "/right/set_direct_mode")
        self.energy = node.create_client(SetEnergyTarget, "/right_arm/set_energy_target")
        for client in (self.mode, self.energy):
            assert client.wait_for_service(6)
        assert self.moves.wait_for_server(6)
        self.wait(lambda: len(self.positions) == 9 and self.ready, "controller readiness and joint feedback")
        model = Path(__file__).resolve().parents[1] / "src/arm_v2_cat_description/urdf/right_arm.urdf.xacro"
        self.joints = ET.parse(model).findall("joint")
        self.names = [f"right_link_{i:03d}_joint" for i in range(2, 9)]

    def feedback(self, msg):
        self.positions = dict(zip(msg.name, msg.position))

    def path(self, msg):
        self.paths = msg

    def wait(self, condition, detail, timeout=10):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.015)
            if condition():
                return
        raise AssertionError(detail)

    def response(self, future, timeout=10):
        self.wait(future.done, "future timed out", timeout)
        return future.result()

    def action(self, goal, success=True, timeout=35):
        handle = self.response(self.moves.send_goal_async(goal))
        assert handle.accepted, f"Action {goal.goal_type} refused"
        result = self.response(handle.get_result_async(), timeout).result
        if success is not None:
            assert result.success == success, result.message
        return result

    def change_mode(self, direct):
        request = SetBool.Request()
        request.data = direct
        assert self.response(self.mode.call_async(request)).success

    def marker(self, namespace, count):
        service = self.node.create_client(GetInteractiveMarkers, namespace + "/get_interactive_markers")
        assert service.wait_for_service(5), namespace
        end = time.monotonic() + 10
        while time.monotonic() < end:
            marks = self.response(service.call_async(GetInteractiveMarkers.Request())).markers
            if len(marks) == count:
                return marks
            time.sleep(.07)
        raise AssertionError(f"{namespace}: expected {count} markers, found {len(marks)}")

    def fk(self, q, tip="right_tool0"):
        chain = []
        by_child = {j.find("child").get("link"): j for j in self.joints}
        link = tip
        while link != "right_base_link":
            j = by_child[link]
            chain.append(j)
            link = j.find("parent").get("link")
        translation = np.zeros(3)
        rotation = Rotation.identity()
        angles = dict(zip(self.names, q))
        for j in reversed(chain):
            origin = j.find("origin")
            if origin is not None:
                translation += rotation.apply(np.fromstring(origin.get("xyz", "0 0 0"), sep=" "))
                rotation *= Rotation.from_euler("xyz", np.fromstring(origin.get("rpy", "0 0 0"), sep=" "))
            if j.get("type") != "fixed":
                axis = np.fromstring(j.find("axis").get("xyz"), sep=" ")
                rotation *= Rotation.from_rotvec(axis / np.linalg.norm(axis) * angles[j.get("name")])
        return translation, rotation

    def right(self):
        return np.asarray([self.positions[name] for name in self.names])

    def pose_goal(self, mode, xyz, rotation):
        goal = MoveArm.Goal()
        goal.goal_type = mode
        goal.target_pose.header.frame_id = "right_base_link"
        goal.end_effector_link = "right_tool0"
        point = goal.target_pose.pose.position
        point.x, point.y, point.z = xyz.tolist()
        q = goal.target_pose.pose.orientation
        q.x, q.y, q.z, q.w = rotation.as_quat().tolist()
        return goal

    def drag_ring(self):
        messages = []
        statuses = []
        subs = [self.node.create_subscription(DirectTarget, "/right/direct_joint_targets", messages.append, 10),
                self.node.create_subscription(String, "/right/direct_status", lambda msg: statuses.append(msg.data), 10)]
        rings = self.marker("/right/direct_joint_rings", 7)
        ring = next(item for item in rings if item.name == self.names[0])
        out = self.node.create_publisher(InteractiveMarkerFeedback, "/right/direct_joint_rings/feedback", 10)
        self.wait(lambda: out.get_subscription_count() > 0, "joint ring feedback subscription")
        feedback = InteractiveMarkerFeedback()
        feedback.header = ring.header
        feedback.marker_name = ring.name
        feedback.control_name = "rotate_joint"
        feedback.client_id = "right_arm_panel_verification"
        feedback.pose = ring.pose
        feedback.event_type = feedback.MOUSE_DOWN
        out.publish(feedback)
        time.sleep(.1)
        start = self.right()[0]
        original = ring.pose.orientation
        joint = next(j for j in self.joints if j.get("name") == ring.name)
        axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
        rotation = Rotation.from_quat([original.x, original.y, original.z, original.w]) * Rotation.from_rotvec(axis * .12)
        feedback.pose.orientation.x, feedback.pose.orientation.y, feedback.pose.orientation.z, feedback.pose.orientation.w = rotation.as_quat().tolist()
        feedback.event_type = feedback.POSE_UPDATE
        out.publish(feedback)
        time.sleep(.04)
        feedback.event_type = feedback.MOUSE_UP
        out.publish(feedback)
        try:
            self.wait(lambda: abs(self.right()[0] - start - .12) < .001, "axis ring did not move the simulated joint")
        except AssertionError as error:
            raise AssertionError(f"{error}: start={start}, now={self.right().tolist()}, "
                                 f"commands={[msg.joints.position for msg in messages]}, status={statuses[-5:]}") from error
        finally:
            for sub in subs:
                self.node.destroy_subscription(sub)

    def grasp(self):
        self.change_mode(False)
        home = MoveArm.Goal()
        home.goal_type = home.GOAL_NAMED_STATE
        home.named_state = "initial"
        self.action(home)
        execution = MoveArm.Goal()
        execution.goal_type = execution.GOAL_EXECUTE_PLAN
        self.action(execution)

        shoulder, orientation = self.fk(self.right(), "right_link_003")
        pitch_joint = next(j for j in self.joints if j.get("name") == "right_link_003_joint")
        normal = orientation.apply(np.fromstring(pitch_joint.find("axis").get("xyz"), sep=" "))
        normal /= np.linalg.norm(normal)
        up = np.array([0., 0., 1.]) - normal * normal[2]
        up /= np.linalg.norm(up)
        failures = []
        rng = np.random.default_rng(20261031)
        for attempt in range(8):
            q = np.array([.3, .6, .1, 1., .1, -.4, .1]) if attempt == 0 else np.array([
                rng.uniform(-.5, .7), rng.uniform(.3, 1.3), rng.uniform(-.9, .9), rng.uniform(.3, 1.5),
                rng.uniform(-.9, .9), rng.uniform(-.9, .9), rng.uniform(-.9, .9)])
            center, tool = self.fk(q)
            axis, approach = tool.as_matrix()[:, 1], tool.as_matrix()[:, 2]
            if abs(axis @ normal) < .05:
                continue
            forward = np.cross(normal, up)
            if forward @ (center - shoulder) < 0:
                forward = -forward
            desired = approach - axis * ((approach @ normal) / (axis @ normal))
            if desired @ approach <= 0:
                continue
            pitch = math.atan2(desired @ up, desired @ forward)
            helper = np.array([0., 0., 1.]) if abs(axis[2]) < .9 else np.array([1., 0., 0.])
            along = helper - axis * (axis @ helper)
            along /= np.linalg.norm(along)
            obj = Rotation.from_matrix(np.column_stack((along, np.cross(axis, along), axis)))
            goal = self.pose_goal(MoveArm.Goal.GOAL_PLAN_GRASP, center, obj)
            goal.approach_pitch_rad = pitch
            goal.override_grasp_preferences = True
            goal.minimal_displacement_weight = .01
            goal.fixed_pregrasp = True
            goal.pregrasp_min_m = goal.pregrasp_max_m = .12
            request = SetEnergyTarget.Request()
            request.enabled = True
            request.pose = goal.target_pose
            assert self.response(self.energy.call_async(request)).success
            result = self.action(goal, success=None)
            if not result.success:
                failures.append(result.message)
                continue
            assert result.cartesian_fraction == 1. and result.pregrasp_point_count > 1
            assert result.trajectory_point_count > result.pregrasp_point_count
            self.action(execution, timeout=90)
            actual_center, actual_orientation = self.fk(self.right())
            error = float(np.linalg.norm(actual_center - center))
            assert error < .002, error
            # Tool X is the jaw span, and the target's Z is the cylinder axis.
            actual_basis = actual_orientation.as_matrix()
            assert abs(actual_basis[:, 0] @ axis) < .01, "jaws must close across the object"
            assert abs(actual_basis[:, 1] @ axis) > .999, "tool Y must follow the object axis"
            goal.goal_type = goal.GOAL_GRASP_IK
            goal.lock_grasp_reference = True
            goal.grasp_axis_sign = result.grasp_axis_sign
            goal.grasp_shoulder = result.grasp_shoulder
            goal.grasp_plane_normal = result.grasp_plane_normal
            live = self.action(goal)
            assert live.grasp_axis_sign == result.grasp_axis_sign and len(live.joint_targets_rad) == 7
            remove = SetEnergyTarget.Request()
            assert self.response(self.energy.call_async(remove)).success
            return {"endpoint_error_m": error, "pregrasp_points": result.pregrasp_point_count,
                    "trajectory_points": result.trajectory_point_count, "axis_sign": live.grasp_axis_sign}
        raise AssertionError(failures)


def main():
    rclpy.init()
    node = rclpy.create_node("verify_right_arm_panels")
    try:
        probe = Check(node)
        assert "move_group" not in node.get_node_names()
        assert all(name.startswith("right_") for name in probe.positions)
        assert "/left/move_arm" not in dict(node.get_topic_names_and_types())
        probe.marker("/right/direct_joint_rings", 7)
        probe.marker("/right/end_effector_target", 1)
        probe.drag_ring()
        xyz, rotation = probe.fk([-.34, .35, 0., .48, 0., 0., 0.])
        ik = probe.action(probe.pose_goal(MoveArm.Goal.GOAL_COMPUTE_IK, xyz, rotation))
        assert len(ik.joint_targets_rad) == 7
        probe.change_mode(False)
        planned = probe.action(probe.pose_goal(MoveArm.Goal.GOAL_POSE, xyz, rotation))
        assert planned.trajectory_point_count > 1
        probe.wait(lambda: probe.paths is not None and any(m.action == m.ADD and m.points for m in probe.paths.markers),
                   "native path preview missing")
        probe.wait(lambda: probe.robot_preview is not None and any(
            m.action == m.ADD and m.type == m.MESH_RESOURCE for m in probe.robot_preview.markers),
                   "animated robot preview missing")
        execute = MoveArm.Goal()
        execute.goal_type = execute.GOAL_EXECUTE_PLAN
        probe.action(execute)
        error = float(np.linalg.norm(probe.fk(probe.right())[0] - xyz))
        assert error < .0011
        print(json.dumps({"ring_drag": True, "ik_preview": True, "animated_robot_preview": True, "pose_plan_execute_error_m": error,
                          "grasp": probe.grasp()}, ensure_ascii=False, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
