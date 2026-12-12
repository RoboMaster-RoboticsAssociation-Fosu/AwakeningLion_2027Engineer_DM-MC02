#!/usr/bin/env python3
"""Publish live H7 joint observations in ROS, without acquiring Pi's motion connection."""

import ipaddress
import json
import math
from urllib.error import URLError
from urllib.request import ProxyHandler, build_opener

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String


def joint_sample(feedback, stamp):
    """Map seven measured joint axes and a calibrated gripper opening to the display model."""
    position = feedback.get('position')
    link = feedback.get('motor_link')
    if (not isinstance(position, list) or len(position) != 8 or
            not isinstance(link, list) or len(link) != 8 or
            feedback.get('valid_mask', 0) & 0x7f != 0x7f or
            any(x not in (1, 3, 4) for x in link[:7]) or
            any(type(q) not in (int, float) or not math.isfinite(q) for q in position[:7])):
        return None
    sample = JointState()
    sample.header.stamp = stamp
    sample.name = [f'right_link_{i:03d}_joint' for i in range(2, 9)]
    sample.position = [float(q) for q in position[:7]]
    opening = position[7]
    has_opening = (feedback['valid_mask'] & 0x80 and type(opening) in (int, float)
                   and math.isfinite(opening) and opening >= 0.)
    if has_opening:
        # H7 reports raw endpoint overtravel. Only the ROS finger model saturates at full open.
        opening = min(opening, 1.0)
        sample.name += [f'right_link_009_{i}_joint' for i in (1, 2)]
        sample.position = list(sample.position) + [(2.0 * opening - 1.0) * math.pi / 12.0] * 2
    # ROS requires a velocity/effort array to be empty or match name exactly.
    # Finger-axis velocity/effort differ from the eight-motor wire semantics.
    if not has_opening and feedback.get('motion_feedback_mask', 0) & 0x7f == 0x7f:
        velocity = feedback.get('velocity_rad_s', [])[:7]
        torque = feedback.get('feedback_torque_nm', [])[:7]
        if len(velocity) == len(torque) == 7 and all(
                type(v) in (int, float) and math.isfinite(v) for v in velocity + torque):
            sample.velocity = [float(v) for v in velocity]
            sample.effort = [float(v) for v in torque]
    return sample


class H7Observer(Node):
    """The Pi endpoint is passive and never transfers a control lease."""
    def __init__(self):
        super().__init__('h7_observer')
        address = ipaddress.IPv4Address(self.declare_parameter('pi_host', '10.42.0.1').value)
        port = self.declare_parameter('pi_web_port', 8080).value
        if not 1 <= port <= 65535:
            raise ValueError('Invalid H7 observer port')
        self.url = f'http://{address}:{port}/api/arm'
        self.opener = build_opener(ProxyHandler({}))
        self.publisher = self.create_publisher(JointState, '/joint_states', qos_profile_sensor_data)
        self.status = self.create_publisher(String, '/h7/observer_status', 1)
        self.last_sample = None
        self.last_state = None
        self.timer = self.create_timer(0.05, self.poll)

    def poll(self):
        """Discard stale, repeated and incomplete snapshots without filling missing axes."""
        try:
            with self.opener.open(self.url, timeout=.18) as response:
                packet = json.loads(response.read(8193))
            if not isinstance(packet, dict) or packet.get('v') != 1:
                raise ValueError('Unexpected observer response')
            feedback = packet.get('feedback')
            state = '等待新鲜 H7 反馈'
            if packet.get('usb_feedback_live') is True and isinstance(feedback, dict) and feedback.get('sample_fresh') is True:
                identity = (feedback.get('session'), feedback.get('time_ms'))
                if all(type(item) is int for item in identity):
                    sample = joint_sample(feedback, self.get_clock().now().to_msg())
                    state = '七轴实测反馈有效' if sample is not None else '等待七轴完整实测反馈'
                    if sample is not None and identity != self.last_sample:
                        self.publisher.publish(sample)
                        self.last_sample = identity
        except (OSError, URLError, ValueError, TypeError, AttributeError) as error:
            state = f'观察接口不可用：{error}'
        if state != self.last_state:
            self.get_logger().info(state)
            self.last_state = state
        self.status.publish(String(data=state))


def main():
    rclpy.init()
    node = H7Observer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
