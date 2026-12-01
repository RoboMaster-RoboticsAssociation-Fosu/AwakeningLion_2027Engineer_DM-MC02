#!/usr/bin/env python3
"""Single-axis TCP/USB debugging and shared web remote; Python standard library only.

No ROS, robot model, inverse kinematics, simulation or collision-check process is
started. H7 owns motion shaping, per-axis feedback/enable, limits and pair safety.
"""
import argparse
import json
import math
import os
import secrets
import signal
import socket
import struct
import sys
import termios
import time
from collections import deque, OrderedDict
from pathlib import Path

from h7_left_protocol import (
                              Parser, DIAGNOSTICS, FAULT, decode_fault, decode_diagnostics, encode_control, encode_remote, json_values)

# In the repository both bridges share the web assets. A deployed copy can
# still resolve its existing sibling module and web directory.
BRIDGE_ROOT = Path(__file__).resolve().parents[1]
REPOSITORY_WEB_ROOT = BRIDGE_ROOT / 'corig_gravity_tuning'
if (REPOSITORY_WEB_ROOT / 'scripts').is_dir():
    sys.path.append(str(REPOSITORY_WEB_ROOT / 'scripts'))
from h7_web_remote import WebRemoteState, RemoteWebServer


class DebugBridge:
    def __init__(self, args):
        """Own one USB connection and one TCP operator; web controls share that USB writer."""
        self.path = args.usb_device
        self.listener = socket.socket()
        self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.listener.setblocking(False)
        self.listener.bind((args.tcp_host, args.tcp_port))
        self.listener.listen(1)
        self.peer = self.fd = None
        self.rx, self.tx, self.serial_tx = bytearray(), bytearray(), bytearray()
        self.pending_zero = []
        self.serial_tx_at = self.peer_time = self.owner_time = 0.0
        self.feedback_time = self.last_status_sent = self.next_open = 0.0
        self.feedback_bound = self.device_stamp = None
        self.peer_id = self.device_unwrapped_ms = self.serial_tx_sequence = 0
        self.output_turn = self.sequence = self.session = self.wire_id = 0
        self.parser = Parser()
        self.sent_times = OrderedDict()
        self.history = deque()
        self.wire_map = {}
        self.pending_faults = deque(maxlen=16)
        self.last_fault_id = None
        self.wire_command = None
        self.status = {'v': 1, 'mode': 'single_axis_debug', 'usb_connected': False,
                       'tcp_connected': False, 'usb_feedback_live': False, 'feedback': None,
                       'owner': '单轴调试；等待连接和新指令，无ROS/仿真/逆解/模型碰撞检查'}
        self.web_state = WebRemoteState()
        self.web = RemoteWebServer(self.web_state, Path(args.web_page), args.web_host, args.web_port)
        self.web.start()
        self.status['web_port'] = self.web.http.server_port

    def accept_request(self, request, now):
        """Admit only one selected axis or the existing gripper pair, using live H7 evidence.

        Unselected wire slots are ignored by H7's mask; zero fill is serialization,
        never a fabricated feedback value or a commanded zero for a missing motor.
        """
        action = request.get('action')
        if action == 'heartbeat':
            self.owner_time = now
            return
        if action == 'stop':
            self.stop('已停止并保持；等待新指令')
            return
        try:
            live = (self.fd is not None and self.feedback_bound is not None and
                    now - self.feedback_bound <= 0.3)
            if not live:
                raise ValueError('USB反馈不新鲜，等待恢复后提交新指令')
            feedback = self.status.get('feedback') or {}
            links, motor_faults = feedback.get('motor_link', []), feedback.get('motor_fault_mask', 255)
            positions = feedback.get('position', [])
            command = {}
            required = []
            if action == 'axis_target':
                joint, value = request.get('joint'), request.get('value')
                if type(joint) is not int or not 0 <= joint < 8:
                    raise ValueError('请选择一个电机')
                if type(value) not in (int, float) or not math.isfinite(value):
                    raise ValueError('目标角度必须是有限rad')
                command = {'action': 'motor_target', 'mask': 1 << joint, 'value': value}
                required = [joint]
            elif action == 'coupled_roll':
                value = request.get('value')
                if type(value) not in (int, float) or not math.isfinite(value):
                    raise ValueError('联动Roll3角度须为有限rad')
                command = {'action': 'target', 'mask': 64, 'joint_rad': [0.0]*6+[value]}
                required = [6, 7]
            elif action == 'opening':
                command = {'action': 'target', 'mask': 128, 'value': request.get('opening')}
                required = [6, 7]
                if not feedback.get('flags', 0) & 4:
                    raise ValueError('Opening需要先记录闭合端；grip角度不需要此标定')
            elif action == 'home':
                command = {'action': 'home', 'home_parameters': request.get('home_parameters')}
                required = [6, 7]
            elif action in ('jog', 'capture_closed'):
                command = {'action': action}
                required = [6, 7]
                if action == 'jog':
                    value = request.get('value')
                    if type(value) not in (int, float) or not math.isfinite(value) or not 0 < abs(value) <= 8.6:
                        raise ValueError('点动行程须非零且不超过8.6rad')
                    command['value'] = value
            elif action == 'set_zero':
                mask = request.get('mask')
                if type(mask) is not int or not 1 <= mask <= 128 or mask & (mask-1):
                    raise ValueError('标零必须选择一个电机')
                joint = mask.bit_length()-1
                if len(links) != 8 or links[joint] not in (1, 3, 4, 5):
                    raise ValueError('所选电机离线，不能标零')
                if len(self.pending_zero) >= 8:
                    raise ValueError('标零请求队列已满')
                self.pending_zero.append({'action': 'set_zero', 'mask': mask})
                # This is the existing independent zero action; no STOP, target or enable change.
                self.owner_time = now
                self.status['owner'] = '标零已提交一次；需核对真实反馈，无专用执行应答'
                return
            else:
                raise ValueError('此服务仅支持单轴目标、Opening和手动标定；不运行整臂规划或自动回水平')
            if not feedback.get('flags', 0) & 1:
                raise ValueError('SW2尚未许可运动')
            for joint in required:
                if len(links) != 8 or links[joint] != 4 or motor_faults & (1 << joint):
                    raise ValueError('所选电机未就绪；夹爪面板动作才检查Roll3/grip两轴')
                q = feedback.get('grip_drive_rad') if joint == 7 else (positions[joint] if len(positions) == 8 else None)
                if type(q) not in (int, float) or not math.isfinite(q) or (joint < 7 and
                        not feedback.get('valid_mask', 0) & (1 << joint)):
                    raise ValueError('所选轴反馈无效')
            encode_control(dict(command, session=self.session, request_id=1), 0)
            self.set_wire(command, self.peer_id)
            self.owner_time = now
            self.status['owner'] = '单轴请求已提交；以H7接受/完成状态为准'
            self.status['owner_motion_complete'] = False
        except (ValueError, TypeError, KeyError, OverflowError) as error:
            # Rejected input cannot leave an earlier movement silently running.
            self.stop(str(error))

    def stop(self, reason):
        # Cancel host work and the last pending USB goal. This does not rely on
        # the final packet arriving: H7 also expires its own 150ms command lease.
        self.pending_zero.clear()
        self.set_wire({'action': 'stop'}, self.peer_id)
        self.owner_time = time.monotonic()
        self.status['owner'] = reason
        self.status['owner_motion_complete'] = False

    def set_wire(self, command, external_id):
        self.wire_id = self.wire_id % 0xffffffff + 1
        self.wire_command = dict(command, session=self.session, request_id=self.wire_id)
        self.wire_map[self.wire_id] = external_id
        while len(self.wire_map) > 128:
            del self.wire_map[next(iter(self.wire_map))]

    def close_peer(self, reason):
        if self.peer is not None:
            self.peer.close()
        self.peer = None
        self.rx.clear()
        self.tx.clear()
        self.history.clear()
        self.stop(reason)
        self.status['tcp_connected'] = False

    def close_usb(self, reason):
        if self.fd is not None:
            os.close(self.fd)
        self.fd = None
        self.wire_command = None
        self.serial_tx.clear()
        self.pending_zero.clear()
        self.parser = Parser()
        self.feedback_time = 0.0
        self.feedback_bound = None
        self.sent_times.clear()
        self.history.clear()
        self.web_state.clear(reason)
        self.status.update(usb_connected=False, feedback=None, owner=reason)
        self.next_open = time.monotonic() + 1.0

    def open_usb(self, now):
        if not self.path or now < self.next_open:
            return
        self.next_open = now + 1.0
        try:
            fd = os.open(self.path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            try:
                attributes = termios.tcgetattr(fd)
                attributes[0] = attributes[1] = attributes[3] = 0
                attributes[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
                attributes[4] = attributes[5] = termios.B115200
                attributes[6][termios.VMIN] = attributes[6][termios.VTIME] = 0
                termios.tcsetattr(fd, termios.TCSANOW, attributes)
                termios.tcflush(fd, termios.TCIOFLUSH)
            except BaseException:
                os.close(fd)
                raise
            self.fd = fd
            self.session = secrets.randbelow(0xffffffff) + 1
            self.device_stamp = None
            self.device_unwrapped_ms = 0
            self.feedback_bound = None
            self.sent_times.clear()
            self.pending_faults.clear()
            self.last_fault_id = None
            self.sequence = 0
            self.status['usb_connected'] = True
            self.stop('USB opened; waiting for fresh H7 feedback and a new user command')
        except (OSError, termios.error) as error:
            self.status['owner'] = f'USB unavailable: {error}'

    def tcp(self, now):
        try:
            connection, _ = self.listener.accept()
            connection.setblocking(False)
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            if self.peer is not None:
                connection.close()
            else:
                self.peer = connection
                self.peer_id = 0
                self.peer_time = now
                self.last_status_sent = 0.0
                self.history.clear()
                self.status['tcp_connected'] = True
                self.stop('TCP connected; old movement cancelled')
        except BlockingIOError:
            pass
        if self.peer is None:
            return
        try:
            try:
                data = self.peer.recv(8192)
            except BlockingIOError:
                data = None
            if data == b'':
                self.close_peer('TCP disconnected; stopped')
                return
            if data:
                self.rx.extend(data)
                if len(self.rx) > 32768:
                    raise ValueError('TCP input too large')
                for _ in range(32):
                    marker = self.rx.find(b'\n')
                    if marker < 0:
                        break
                    line = bytes(self.rx[:marker])
                    del self.rx[:marker + 1]
                    request = json.loads(line)
                    if not isinstance(request, dict):
                        raise ValueError('TCP request must be an object')
                    request_id = request.get('id')
                    if request.get('v') != 1 or type(request_id) is not int or not 1 <= request_id <= 0xffffffff:
                        raise ValueError('v=1 and positive uint32 id required')
                    if request.get('action') == 'heartbeat':
                        if request_id == self.peer_id:
                            self.peer_time = now
                            self.accept_request(request, now)
                    elif request_id > self.peer_id:
                        self.peer_id = request_id
                        self.peer_time = now
                        self.accept_request(request, now)
                    elif request_id == self.peer_id:
                        self.peer_time = now
                        self.accept_request({'action': 'heartbeat'}, now)
            if now - self.peer_time > 0.3:
                self.close_peer('TCP command lease expired; stopped')
                return
            # Ordered history is separate from current status. Drain multiple samples per tick,
            # while a periodic current-status packet cannot be starved by historical backlog.
            for _ in range(16):
                if not self.tx:
                    if now - self.last_status_sent >= 0.05:
                        packet = dict(self.status, kind='status')
                        self.last_status_sent = now
                    elif self.history:
                        packet = {'v': 1, 'kind': 'sample', 'feedback': self.history.popleft()}
                    else:
                        break
                    self.tx.extend(json.dumps(json_values(packet), allow_nan=False,
                                              separators=(',', ':')).encode() + b'\n')
                if len(self.tx) > 65536:
                    raise ValueError('TCP output message too large')
                try:
                    sent = self.peer.send(self.tx)
                    del self.tx[:sent]
                except BlockingIOError:
                    break
                if self.tx:
                    break
        except (OSError, ValueError, TypeError, UnicodeError):
            self.close_peer('TCP invalid or unavailable; stopped')

    def usb(self, now):
        if self.fd is None:
            self.open_usb(now)
            return
        try:
            try:
                data = os.read(self.fd, 4096)
            except BlockingIOError:
                data = b''
            for kind, sequence, payload in self.parser.feed(data):
                if kind == FAULT:
                    event = decode_fault(payload)
                    if event['session'] == self.session and event['event_id'] != self.last_fault_id:
                        self.last_fault_id = event['event_id']
                        event['request_id'] = self.wire_map.get(event['h7_request_id'])
                        self.pending_faults.append(event)
                        print(f"H7 fault 0x{event['code']:08X}; session={self.session}; "
                              f"request={event['h7_request_id']}; event={event['event_id']}", flush=True)
                    continue
                if kind == DIAGNOSTICS:
                    feedback = decode_diagnostics(payload)
                    if feedback['session'] != self.session:
                        continue
                    stamp = feedback['time_ms']
                    if self.device_stamp is not None:
                        elapsed = (stamp - self.device_stamp) & 0xffffffff
                        if not 0 < elapsed < 0x80000000:
                            continue
                        self.device_unwrapped_ms += elapsed
                    else:
                        self.device_unwrapped_ms = stamp
                    self.device_stamp = stamp
                    self.feedback_time = now  # Transport activity is distinct from sample freshness.
                    # H7 echoes a frame it already received. Its sampling happens afterwards;
                    # allow the firmware's 50ms motor-feedback age as a conservative margin.
                    sent_at = self.sent_times.get(sequence)
                    self.feedback_bound = sent_at - 0.05 if sent_at is not None else None
                    fresh = self.feedback_bound is not None and now - self.feedback_bound <= 0.3
                    feedback['request_id'] = self.wire_map.get(feedback['h7_request_id'])
                    feedback['sample_time_s'] = self.device_unwrapped_ms * 0.001
                    feedback['sample_fresh'] = fresh
                    if self.pending_faults:
                        feedback['faults'] = list(self.pending_faults)
                        self.pending_faults.clear()
                    self.status['feedback'] = json_values(feedback)
                    # One complete sample owns joint, calibration and remote evidence.
                    self.status['remote'] = feedback['remote']
                    if self.peer is not None:
                        if len(self.history) >= 256:
                            self.close_peer('Historical delivery overflow; stream interrupted, old motion cancelled')
                        else:
                            self.history.append(json_values(feedback))
            if self.wire_command is not None and now - self.owner_time > 0.15 and self.wire_command['action'] != 'stop':
                self.stop('操作端租约超时；旧运动已取消')
            if not self.serial_tx and self.wire_command is not None:
                self.sequence = (self.sequence + 1) & 0xffff
                # Round-robin among the three actual producers. Continuous web input and
                # zero requests cannot starve the independent application heartbeat/lease.
                for offset in range(3):
                    producer = (self.output_turn + offset) % 3
                    if producer == 1:
                        remote = self.web_state.take_packet() if self.status.get('usb_feedback_live') else None
                        if remote is None:
                            continue
                        encoded = encode_remote(remote, self.session, self.sequence)
                    elif producer == 2:
                        if not self.pending_zero:
                            continue
                        self.wire_id = self.wire_id % 0xffffffff + 1
                        command = dict(self.pending_zero.pop(0), session=self.session, request_id=self.wire_id)
                        encoded = encode_control(command, self.sequence)
                    else:
                        encoded = encode_control(self.wire_command, self.sequence)
                    self.output_turn = (producer + 1) % 3
                    break
                self.serial_tx.extend(encoded)
                self.serial_tx_sequence = self.sequence
                self.serial_tx_at = now
            if self.serial_tx:
                try:
                    count = os.write(self.fd, self.serial_tx)
                    del self.serial_tx[:count]
                    if not self.serial_tx:
                        self.sent_times[self.serial_tx_sequence] = self.serial_tx_at
                        while len(self.sent_times) > 128:
                            self.sent_times.popitem(last=False)
                except BlockingIOError:
                    pass
                if self.serial_tx and now - self.serial_tx_at > 0.1:
                    raise OSError('USB write deadline exceeded')
            if self.feedback_time and now - self.feedback_time > 0.3:
                raise OSError('Fresh H7 feedback expired')
        except (OSError, ValueError, struct.error) as error:
            self.close_usb(f'USB stopped: {error}')

    def tick(self):
        now = time.monotonic()
        self.tcp(now)
        self.usb(now)
        live = (self.fd is not None and self.feedback_bound is not None and
                now - self.feedback_bound <= 0.3)
        self.status['usb_feedback_live'] = live
        feedback = self.status.get('feedback') or {}
        if self.wire_command is not None and self.wire_command['action'] != 'stop' and (
                not live or not feedback.get('flags', 0) & 1):
            self.stop('USB反馈或SW2许可丢失；等待新指令')
        self.status['owner_motion_complete'] = bool(live and feedback.get('flags', 0) & 64 and
            self.wire_command is not None and feedback.get('h7_request_id') == self.wire_command['request_id'])
        self.web_state.observe({'usb_feedback_live': live, 'remote': self.status.get('remote')})

    def close(self):
        # Release the real IO owner; H7 independently expires its motion lease.
        if self.peer is not None:
            self.peer.close()
            self.peer = None
        self.set_wire({'action': 'stop'}, self.peer_id)
        if self.fd is not None:
            # Best-effort STOP is supplemented by the independently tested H7 lease.
            try:
                os.write(self.fd, encode_control(self.wire_command, (self.sequence + 1) & 0xffff))
            except (OSError, ValueError):
                pass
            os.close(self.fd)
        self.listener.close()
        self.web_state.clear('控制程序已停止')
        self.web.close()


def main():
    """Run the single IO loop at 100Hz; signals release USB and the shared web server."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--usb-device', required=True)
    parser.add_argument('--tcp-host', default='0.0.0.0')
    parser.add_argument('--tcp-port', type=int, default=18791)
    parser.add_argument('--web-host', default='0.0.0.0')
    parser.add_argument('--web-port', type=int, default=8080)
    web_root = REPOSITORY_WEB_ROOT if REPOSITORY_WEB_ROOT.is_dir() else BRIDGE_ROOT
    parser.add_argument('--web-page', default=str(web_root / 'web/remote.html'))
    args = parser.parse_args()
    running = True
    def stop_signal(_number, _frame):
        nonlocal running
        running = False
    signal.signal(signal.SIGINT, stop_signal)
    signal.signal(signal.SIGTERM, stop_signal)
    bridge = DebugBridge(args)
    try:
        while running:
            started = time.monotonic()
            bridge.tick()
            time.sleep(max(0.0, 0.01-(time.monotonic()-started)))
    finally:
        bridge.close()


if __name__ == '__main__':
    main()
