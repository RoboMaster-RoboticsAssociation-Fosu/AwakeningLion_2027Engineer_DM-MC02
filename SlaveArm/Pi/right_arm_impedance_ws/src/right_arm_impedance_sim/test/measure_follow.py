"""Time a real ROS planner and simulated arm on an isolated local DDS domain."""
from collections import deque
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from trajectory_msgs.msg import JointTrajectoryPoint

from arm_v2_cat_interfaces.msg import CartesianTarget
from statics import Arm, NAMES


def test_goal(arm, pose, direction, sign):
    """Use three measured poses and three intermediate poses reserved for comparison."""
    basis = np.asarray(arm.config['poses_rad'])
    midpoints = [.64*basis[a] + .36*basis[b] for a, b in ((0, 1), (1, 2), (2, 0))]
    home = np.vstack((basis, midpoints))[pose-1]
    position, rotation, _ = arm.fk(home)
    directions = dict(zip(('x', 'y', 'z', 'rx', 'ry', 'rz'), np.eye(6)))
    directions.update(mixed=[1,-1,1,-1,1,1], diag=[1,1,-1,1,-1,1], oblique=[2,-1,-1,-1,-2,1])
    linear, angular = np.split(np.asarray(directions[direction], dtype=float), 2)
    linear /= max(1., np.linalg.norm(linear))
    angular /= max(1., np.linalg.norm(angular))
    goal = position + sign*.045*linear
    turn = Rotation.from_rotvec(sign*.18*angular) * Rotation.from_matrix(rotation)
    return home, goal, turn, .0045 if np.any(linear) else .002, .018 if np.any(angular) else .020


def measure(node, arm, home, goal, orientation, position_band, orientation_band, trace, feedback_delay_ms=0.):
    """Feed back only the simulated joints. Require continuous residence for the settling result."""
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    seed = node.create_publisher(JointState, '/right/comparison_seed', retained)
    feedback = node.create_publisher(JointState, '/joint_states', 1)
    target = node.create_publisher(CartesianTarget, '/right/live_tool_target', 1)
    reference = node.create_publisher(JointTrajectoryPoint, '/right/comparison_reference', 1)
    state = {}
    node.create_subscription(JointState, '/impedance_sim/joint_states',
                             lambda msg: state.update(joints=msg), 1)
    node.create_subscription(String, '/impedance_sim/dynamic_result',
                             lambda msg: state.update(sim_time=json.loads(msg.data)['sim_time_s']), 1)
    references = []
    pending = deque()
    initial_sim = last_twist = None
    variation = np.zeros(2)
    peak_speed = 0.

    def forward(msg):
        reference.publish(msg)
        if trace is not None and active is not None:
            references.append([time.monotonic()-active, list(msg.positions[:7]), list(msg.velocities[:7])])
    node.create_subscription(JointTrajectoryPoint, '/right/impedance_reference', forward, 1)
    node.create_subscription(Bool, '/right/control_ready', lambda msg: state.update(ready=msg.data), retained)
    node.create_subscription(String, '/right/direct_source', lambda msg: state.update(source=msg.data), retained)
    names = NAMES + ['right_link_009_1_joint', 'right_link_009_2_joint']
    command = CartesianTarget(enabled=True)
    command.target.header.frame_id = 'right_base_link'
    point, quat = command.target.pose.position, command.target.pose.orientation
    point.x, point.y, point.z = goal
    quat.x, quat.y, quat.z, quat.w = orientation.as_quat()
    begin = last = time.monotonic()
    seeded = active = inside = first = None
    while time.monotonic() - begin < 30.:
        rclpy.spin_once(node, timeout_sec=.002)
        now = time.monotonic()
        if now-last < .010 or 'joints' not in state:
            continue
        last = now
        if seeded is None:
            if seed.get_subscription_count():
                seed.publish(JointState(name=names, position=[*home, 0., 0.]))
                seeded = now
            continue
        joints = state['joints']
        q = np.asarray(joints.position[:7])
        if active is None and np.linalg.norm(q-home) >= .10:
            continue
        # Feed the measured joints to the planner with the specified sensing delay.
        # The independent response measurement uses the plant's current state.
        if not pending or pending[-1][1] is not joints:
            pending.append((now+feedback_delay_ms*.001, joints))
        newest = None
        while pending and pending[0][0] <= now:
            _, newest = pending.popleft()
        if newest is not None:
            feedback.publish(newest)
        if active is None:
            if now-seeded < 1. or not state.get('ready') or state.get('source') != 'tool':
                continue
            active = now
            initial_sim = state.get("sim_time")
        command.target.header.stamp = node.get_clock().now().to_msg()
        target.publish(command)
        xyz, rotation, jac = arm.fk(q)
        dq = np.asarray(joints.velocity[:7])
        if len(dq) == 7:
            twist = jac @ dq
            peak_speed = max(peak_speed, float(np.max(np.abs(dq))))
            if last_twist is not None:
                change = twist-last_twist
                variation += [np.linalg.norm(change[:3]), np.linalg.norm(change[3:])]
            last_twist = twist
        error = np.linalg.norm(xyz-goal)
        angle = (Rotation.from_matrix(rotation)*orientation.inv()).magnitude()
        if first is None and error <= position_band and angle <= orientation_band:
            first = now-active
        if error < .002 and angle < .020:
            if inside is None:
                inside = now
        else:
            inside = None
        settled = inside is not None and now-inside >= .45
        if settled or now-active >= 12.:
            if trace is not None:
                # Native handle-to-reference times are local monotonic arrival times.
                trace.write_text(json.dumps(dict(home=home.tolist(), goal=goal.tolist(),
                    quaternion=orientation.as_quat().tolist(), position_band=position_band,
                    orientation_band=orientation_band, references=references,
                    planner_feedback_ms=feedback_delay_ms, tcp_speed_variation=variation.tolist(),
                    peak_joint_speed=peak_speed, wall_s=now-active, sim_clock_ratio=(
                        (state['sim_time']-initial_sim)/(now-active) if initial_sim is not None else None),
                    actual_t90_s=first, actual_settled_s=inside-active if settled else None)))
            return dict(t90_s=first, settled_s=inside-active if settled else None,
                        final_mm=1000*error, final_rad=angle)
    raise RuntimeError('The simulator or the planner did not become ready')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pose', type=int, choices=range(1,7), required=True)
    parser.add_argument('--axis', choices=('x','y','z','rx','ry','rz','mixed','diag','oblique'), required=True)
    parser.add_argument('--sign', type=int, choices=(-1,1), required=True)
    parser.add_argument('--mass', type=float, choices=(0.,.4), required=True)
    parser.add_argument('--scale', type=float, required=True)
    parser.add_argument('--domain', type=int, choices=range(200,220), default=214)
    parser.add_argument('--trace',type=Path)
    parser.add_argument('--planner-feedback-ms',type=float,default=0.)
    parser.add_argument('--predictive-effort', action='store_true',
                        help='Use the installed hardware-comparison controller in the preview')
    args = parser.parse_args()
    if not 0 <= args.planner_feedback_ms <= 100:
        parser.error('The simulation sensing delay must be within 0..100 ms')
    if not 0 < args.scale <= 1:
        parser.error('The planner scale must be in (0,1]')
    # The test launches the planner and the simulated plant only, with no hardware bridge.
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                      RMW_IMPLEMENTATION='rmw_cyclonedds_cpp', QT_QPA_PLATFORM='offscreen')
    from ament_index_python.packages import get_package_share_directory
    transport = Path(get_package_share_directory('arm_v2_cat_vr'))/'config/local_cyclonedds.xml'
    os.environ['CYCLONEDDS_URI'] = transport.as_uri()
    planner = ['arm_v2_cat_vr','right_arm.launch.py','tool_only:=true','impedance_simulation:=true',
               'external_control:=false','enable_vr_tcp:=false','gui:=false','rviz:=false',
               f'external_speed_scale:={args.scale}', f'ros_domain_id:={args.domain}']
    plant = ['right_arm_impedance_sim','preview.launch.py','combined:=true','real_comparison:=true',
             f'predictive_effort:={str(args.predictive_effort).lower()}',
             f'pose:={min(3,args.pose)}',f'payload_kg:={args.mass}','mode:=cartesian',
             'rviz:=false','feedback_topic:=/impedance_sim/joint_states']
    processes = []
    try:
        rclpy.init()
        node = rclpy.create_node('measure_cartesian_follow')
        arm = Arm()
        goals = test_goal(arm, args.pose, args.axis, args.sign)
        for launch in (planner, plant):
            processes.append(subprocess.Popen(['ros2','launch',*launch], stdout=subprocess.DEVNULL,
                                              start_new_session=True))
        print(json.dumps(dict(**{k:v for k,v in vars(args).items() if k!="trace"}, **measure(node, arm, *goals, args.trace, args.planner_feedback_ms))), flush=True)
    finally:
        for process in processes:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process in processes:
            try:
                process.wait(6)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

