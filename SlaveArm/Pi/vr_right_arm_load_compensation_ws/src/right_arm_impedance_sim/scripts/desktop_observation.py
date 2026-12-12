"""Display real joints from the selected controller or the bridge's read-only HTTP API."""
import ipaddress
import json
import math
import threading
import time
from urllib.request import build_opener, ProxyHandler

from sensor_msgs.msg import JointState
from std_msgs.msg import String

JOINTS = [f'right_link_{i:03}_joint' for i in range(2, 9)] + [
    'right_link_009_1_joint', 'right_link_009_2_joint']


class DesktopObservation:
    """Own desktop display timestamps. No command, motion lease or target uses this path."""

    def __init__(self, node, host):
        self.node = node
        self.url = f'http://{ipaddress.IPv4Address(host)}:8080/api/arm'
        self.joints = node.create_publisher(JointState, '/right/comparison_observed_joints', 1)
        self.notice = node.create_publisher(String, '/right/comparison_notice', 1)
        node.create_subscription(JointState, '/desktop/board_joints', self.board_sample, 1)
        self.board_at = self.last_pose_at = float('-inf')
        self.result = None
        self.last_key = None
        self.reason = ''
        self.finished = threading.Event()
        self.worker = threading.Thread(target=self.poll, daemon=True)
        self.worker.start()

    def board_sample(self, msg):
        if (list(msg.name) != JOINTS or len(msg.position) != len(JOINTS)
                or not all(math.isfinite(x) for x in msg.position)):
            return
        self.board_at = self.last_pose_at = time.monotonic()
        # RViz and its TF publisher use the desktop clock. H7 time stays on the control path.
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.joints.publish(msg)

    def poll(self):
        """Poll only during controller silence. A delayed reply cannot republish an older pose."""
        client = build_opener(ProxyHandler({}))
        while not self.finished.is_set():
            start = time.monotonic()
            if start - self.board_at > .45:
                try:
                    with client.open(self.url, timeout=.4) as response:
                        data = json.load(response)
                    if data.get('usb_feedback_live') and isinstance(data.get('feedback'), dict):
                        self.result = (start, data['feedback'], data.get('last_impedance_hold'))
                except (OSError, ValueError):
                    pass
            self.finished.wait(.1)

    def update(self, now):
        """Publish only advancing observations. Keep explicitly aged text if the source disappears."""
        result = self.result
        if (result and result[0] >= self.board_at and now - result[0] < .45
                and now - self.board_at >= .45):
            f = result[1]
            key = (f.get('session'), f.get('time_ms'))
            if all(type(x) is int for x in key) and f.get('sample_fresh'):
                mode = f.get('cartesian') or {}
                held = result[2]
                if not isinstance(held, dict) or held.get('session') != key[0]:
                    held = {}
                if mode.get('phase') == 3 and mode.get('session') == key[0]:
                    code = mode.get('reason')
                    if code in (None, 0) and held.get('epoch') == mode.get('epoch'):
                        code = held.get('reason', code)
                    why = '等待保持诊断' if code is None else f'原因 {code}'
                    if code == 5:
                        why += '，有效力矩缺失或过期'
                    self.reason = f'H7 已保持（选择 {mode.get("epoch")}，{why}）'
                elif not (f.get('flags', 0) & 1):
                    self.reason = 'H7 已失能'
                    if held and held.get('reason') is not None:
                        self.reason += f' · 上次保持（选择 {held["epoch"]}，原因 {held["reason"]}）'
                elif mode.get('phase') in (1, 2):
                    self.reason = '正在重连桌面显示 · H7 等待首帧' if mode['phase'] == 1 else '正在重连桌面显示 · H7 上位机控制模式已运行'
                else:
                    self.reason = '等待泰山派上位机控制状态'
                q = f.get('position')
                newer = (self.last_key is None or key[0] != self.last_key[0]
                         or 0 < ((key[1] - self.last_key[1]) & 0xffffffff) < 0x80000000)
                valid = f.get('valid_mask', 0)
                if (newer and valid & 0x7f == 0x7f and isinstance(q, list) and len(q) == 8
                        and all(type(v) in (int, float) and math.isfinite(v) for v in q[:7])):
                    self.last_key = key
                    msg = JointState()
                    msg.name = JOINTS
                    has_opening = bool(valid & 0x80 and type(q[7]) in (int, float) and math.isfinite(q[7]))
                    finger = (q[7] - .5) * math.pi / 6 if has_opening else 0.
                    # The neutral display geometry supplies no opening feedback to the planner.
                    msg.position = q[:7] + [finger] * 2
                    if not has_opening:
                        self.reason += ' · 夹爪开度未归零'
                    msg.header.stamp = self.node.get_clock().now().to_msg()
                    self.joints.publish(msg)
                    self.last_pose_at = result[0]
        if now - self.last_pose_at < .45:
            pose = '只读显示实测姿态'
        elif math.isfinite(self.last_pose_at):
            pose = f'显示最后实测姿态，已过 {now - self.last_pose_at:.1f} s'
        else:
            pose = '等待首次实测关节反馈'
        reason = self.reason if (result and now - result[0] < .45) else '桌面状态已过期，正在重连'
        text = ' · '.join(filter(None, [reason, pose]))
        self.notice.publish(String(data=text))
        return text

    def close(self):
        self.finished.set()
        self.worker.join(timeout=1.)
