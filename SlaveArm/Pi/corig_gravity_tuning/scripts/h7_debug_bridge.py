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
import termios
import time
from collections import deque, OrderedDict
from pathlib import Path
from threading import Lock

from h7_protocol import (STREAM_BLOCK, STREAM_PROGRESS, STREAM_WINDOW, stream_point, stream_frame,
                              Parser, DIAGNOSTICS, FAULT, TORQUE, SELECTED_TORQUE, DYNAMICS, decode_dynamics, decode_fault, decode_diagnostics,
                              decode_torque, encode_control, encode_remote, json_values)
from h7_web_remote import WebRemoteState, RemoteWebServer


class TrajectorySender:
    """One USB segment. Retain points through application ACK; repair only gaps inside the live window."""

    def __init__(self, segment, peer):
        self.segment = segment
        self.peer = peer
        self.count = self.received = self.applied = 0
        self.pending = {}
        self.base = b''

    def append(self, command, now):
        index = self.count
        if command['request_id'] != self.segment + index or len(self.pending) >= STREAM_WINDOW:
            raise ValueError('轨迹待确认窗口已满或指令编号不连续')
        raw = struct.pack('<14f', *command['joint_rad'], *command['joint_velocity_rad_s'])
        if index % STREAM_BLOCK == 0:
            self.base = raw
        packet = stream_point(command['session'], self.segment, index,
                              command['trajectory_time_ms'], raw, self.base)
        self.pending[index] = [packet, now, None]
        self.count += 1

    def acknowledge(self, received, applied):
        if not self.applied <= applied <= received <= self.count or received < self.received:
            return
        for index in range(self.applied, applied):
            del self.pending[index]
        self.received, self.applied = received, applied

    def next_frame(self, sequence, now):
        # A lost progress reply triggers an idempotent probe of the oldest outstanding point.
        for index in range(self.received, self.count):
            packet, _, sent = self.pending[index]
            if sent is None or (index == self.received and now - sent >= .025):
                self.pending[index][2] = now
                return stream_frame(packet, sequence)
        if self.pending:
            packet, _, sent = self.pending[self.applied]
            if sent is not None and now - sent >= .025:
                self.pending[self.applied][2] = now
                return stream_frame(packet, sequence)
        return None


class WeighingHistory:
    """Bounded read-only history. USB is the sole writer; HTTP readers copy references under lock."""

    def __init__(self):
        self.lock = Lock()
        self.session = 0
        self.frames = deque(maxlen=384)

    def reset(self, session):
        """A cursor only identifies frames within one USB session."""
        with self.lock:
            self.session = session
            self.frames.clear()

    def append(self, f, stamp_ms, received_at):
        """Keep native joint feedback, including invalid frames that interrupt a weighing window."""
        fields = ('position', 'velocity_rad_s', 'feedback_torque_nm', 'flags', 'motor_link',
                  'valid_mask', 'motion_feedback_mask', 'motor_fault_mask', 'joints_still',
                  'grip_drive_rad', 'phase', 'sample_fresh')
        frame = json_values({key: f[key] for key in fields})
        frame['ms'] = stamp_ms
        with self.lock:
            self.frames.append((received_at, frame))

    def read(self, session, after):
        """First poll starts at the newest sample. Report overruns without joining disjoint windows."""
        with self.lock:
            current = self.session
            frames = list(self.frames)
        reset = session != current or after is None
        lost = bool(frames and not reset and after < frames[0][1]['ms']
                    and len(frames) == self.frames.maxlen)
        if reset:
            frames = frames[-1:]
        else:
            frames = [(at, f) for at, f in frames if f['ms'] > after]
        now = time.monotonic()
        return {'v': 1, 'session': current, 'gap': lost,
                'frames': [dict(f, age_ms=max(0, round(1000 * (now - at)))) for at, f in frames]}


class JointStillness:
    """Detect a settled arm from continuous device-time feedback and seven angle traces."""

    def __init__(self):
        self.samples = deque()
        self.session = None

    def update(self, feedback):
        q = feedback['position'][:7]
        dq = feedback['velocity_rad_s'][:7]
        stamp = feedback['sample_time_s']
        if self.session != feedback['session']:
            self.samples.clear()
            self.session = feedback['session']
        if (not feedback['sample_fresh'] or feedback['motion_feedback_mask'] & 127 != 127 or
                any(value is None or not math.isfinite(value) for value in q + dq) or
                max(map(abs, dq)) > .10):
            self.samples.clear()
            return False
        if self.samples and stamp - self.samples[-1][0] > .06:
            self.samples.clear()
        self.samples.append((stamp, q))
        while len(self.samples) > 1 and stamp - self.samples[1][0] >= .12:
            self.samples.popleft()
        return (stamp - self.samples[0][0] >= .12 and
                all(max(axis) - min(axis) <= .003 for axis in zip(*(sample[1] for sample in self.samples))))


def sampling_waypoint(request, feedback):
    """Translate a bounded, single-axis sampling step to the ordinary H7 target."""
    offset = request.get('joint')
    start = request.get('start')
    target = request.get('value')
    opening = request.get('opening')
    mode = request.get('mode', 'sampling')
    q = feedback.get('position')
    dq = feedback.get('velocity_rad_s')
    finite = lambda value: type(value) in (int, float) and math.isfinite(value)
    if (type(offset) is not int or not 0 <= offset <= 6 or
            not isinstance(start, list) or len(start) != 7 or not all(map(finite, start)) or
            not finite(target) or not 0 < abs(target - start[offset]) <= .020001 or
            mode not in ('sampling', 'home') or not finite(opening) or not 0. <= opening <= 1.):
        raise ValueError('采样步进须为七轴起点和单轴不超过 0.02 rad 的目标')
    if mode == 'sampling' and not .1 <= opening <= .9:
        raise ValueError('自动采样须固定在 0.1～0.9 的中间开度')
    if (not feedback.get('sample_fresh') or feedback.get('diagnostics_version') != 3 or
            feedback.get('motion_feedback_mask') != 255 or feedback.get('valid_mask') != 255 or
            feedback.get('flags', 0) & 5 != 5 or feedback.get('motor_link') != [4] * 8 or
            feedback.get('motor_fault_mask') != 0 or
            not isinstance(q, list) or len(q) != 8 or not all(map(finite, q)) or
            not isinstance(dq, list) or len(dq) != 8 or not all(map(finite, dq))):
        raise ValueError('采样要求八台电机在线、七轴及夹爪反馈有效、SW2 许可和有效归零')
    if max(abs(actual - expected) for actual, expected in zip(q[:7], start)) > .012:
        raise ValueError('机械臂偏离规划起点')
    if not 0. <= q[7] <= 1. or abs(q[7] - opening) > .015:
        raise ValueError('夹爪开度发生变化或超出标定范围')
    still = feedback.get('joints_still') is True if mode == 'home' else max(map(abs, dq[:7])) <= .03
    if not still:
        raise ValueError('机械臂尚未停稳')
    joints = [0.0] * 7
    joints[offset] = target
    return {'action': 'target', 'mask': 1 << offset, 'joint_rad': joints}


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
        self.compact_peer = False
        self.last_history_ms = None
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
        self.pending_torque = None
        self.pending_dynamics = None
        self.last_fault_id = None
        self.wire_rejection = None
        self.stillness = JointStillness()
        self.weighing = WeighingHistory()
        self.wire_command = None
        self.stream = None
        self.reference_at = None
        self.status = {'v': 1, 'mode': 'single_axis_debug', 'usb_connected': False,
                       'tcp_connected': False, 'usb_feedback_live': False, 'feedback': None,
                       'gravity_sampling': True, 'gravity_homing': True, 'home_stillness_window': True,
                       'owner': '单轴调试；等待连接和新指令，无ROS/仿真/逆解/模型碰撞检查'}
        self.arm_observation = {'v': 1, 'usb_feedback_live': False, 'feedback': None}
        self.web_state = WebRemoteState()
        self.web = RemoteWebServer(self.web_state, Path(args.web_page), args.web_host, args.web_port,
                                   observe_arm=lambda: self.arm_observation, observe_weighing=self.weighing.read)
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
        if (action == 'timed_reference' and self.reference_at is None and
                request.get('trajectory_time_ms') != 0 and self.wire_rejection):
            return
        try:
            command = self.validate_motion_request(action, request, now)
            if action == 'set_zero':
                if self.stream is not None:
                    raise ValueError('运动中不能标零')
                # Independent one-shot command does not replace the current target.
                self.pending_zero.append(command)
                self.owner_time = now
                self.status['owner'] = '标零已提交一次；需核对真实反馈，无专用执行应答'
                return
            self.set_wire(command, self.peer_id)
            if action == 'timed_reference' and self.status['feedback'].get('compact_stream'):
                if self.stream is None:
                    self.stream = TrajectorySender(self.wire_id, self.peer_id)
                    self.status['trajectory_progress'] = dict(first_request=self.peer_id,
                        segment=self.wire_id, received=0, applied=0, phase=0)
                self.stream.append(self.wire_command, now)
            else:
                self.stream = None
                self.status.pop('trajectory_progress', None)
            self.reference_at = now if action == 'timed_reference' else None
            self.owner_time = now
            self.status['owner'] = ('ROS 轨迹执行中' if action == 'timed_reference' else
                                    '控制请求已提交；等待 H7 确认')
            self.status['owner_motion_complete'] = False
        except (ValueError, TypeError, KeyError, OverflowError) as error:
            # Rejected input cannot leave an earlier movement silently running.
            self.stop(str(error), rejected=True)

    def validate_motion_request(self, action, request, now):
        """Normalize and check a request without changing ownership or queued commands."""
        live = (self.fd is not None and self.feedback_bound is not None and
                now - self.feedback_bound <= 0.3)
        if not live:
            raise ValueError('USB反馈不新鲜，等待恢复后提交新指令')
        feedback = self.status.get('feedback') or {}
        links, motor_faults = feedback.get('motor_link', []), feedback.get('motor_fault_mask', 255)
        positions = feedback.get('position', [])
        command = {}
        required = []
        if action == 'torque_mode':
            mode = request.get('mode')
            observation = feedback.get('torque') or {}
            custom_supported = 'friction_nm' in observation and 'inertia_nm' in observation
            if (type(mode) is not int or not observation or
                    (mode not in (0, 1, 2) and not (16 <= mode <= 31 and custom_supported))):
                raise ValueError('H7 重补观测接口未就绪或模式无效')
            command = {'action': action, 'value': mode}
            required = range(8)
        elif action == 'timed_reference':
            if not feedback.get('timed_reference') or feedback.get('flags', 0) & 7 != 7:
                raise ValueError('H7 轨迹接口、许可或夹爪标定未就绪')
            stamp = request.get('trajectory_time_ms')
            previous = self.wire_command
            if self.reference_at is None:
                if stamp != 0:
                    raise ValueError('缺少轨迹零时刻首点')
                if not feedback.get('joints_still') and not feedback.get('compact_stream'):
                    raise ValueError('等待关节停稳后开始轨迹')
            elif (type(stamp) is not int or
                  not 0 < stamp - previous['trajectory_time_ms'] <= 100 or now - self.reference_at > .1):
                raise ValueError('轨迹时间不连续')
            command = {'action': action, 'mask': 127, 'trajectory_time_ms': stamp,
                       'joint_rad': request.get('joint_rad'),
                       'joint_velocity_rad_s': request.get('joint_velocity_rad_s')}
            required = range(8)
        elif action == 'sample_waypoint':
            command = sampling_waypoint(request, feedback)
            required = range(8)
        elif action == 'axis_target':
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
            command = {'action': 'home'}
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
            return {'action': 'set_zero', 'mask': mask}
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
        return command

    def stop(self, reason, *, rejected=False):
        # Cancel host work and the last pending USB goal. This does not rely on
        # the final packet arriving: H7 also expires its own 200ms command lease.
        if self.stream is not None:
            self.status['trajectory_progress'] = dict(first_request=self.stream.peer,
                segment=self.stream.segment, received=self.stream.received, applied=self.stream.applied,
                phase=2, reason=reason)
        self.stream = None
        self.pending_zero.clear()
        self.pending_torque = None
        self.pending_dynamics = None
        self.reference_at = None
        self.set_wire({'action': 'stop'}, self.peer_id)
        if rejected:
            # This request ID acknowledges a Pi-generated STOP, never an H7 rejection.
            self.wire_rejection = (self.wire_id, reason)
        self.owner_time = time.monotonic()
        self.status['owner'] = reason
        self.status['owner_motion_complete'] = False

    def set_wire(self, command, external_id):
        self.wire_id = self.wire_id % 0xffffffff + 1
        self.wire_command = dict(command, session=self.session, request_id=self.wire_id)
        self.wire_map[self.wire_id] = external_id
        self.wire_rejection = None
        while len(self.wire_map) > 128:
            del self.wire_map[next(iter(self.wire_map))]

    def close_peer(self, reason):
        if self.peer is not None:
            age = (time.monotonic() - self.peer_time) * 1000
            print(f'{reason}; TCP heartbeat age={age:.0f} ms, queued feedback={len(self.history)}', flush=True)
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
        self.stream = None
        self.reference_at = None
        self.status.pop('trajectory_progress', None)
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
            self.weighing.reset(self.session)
            self.device_stamp = None
            self.device_unwrapped_ms = 0
            self.last_history_ms = None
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
                self.compact_peer = False
                self.last_history_ms = None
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
            # Remaining commands can already be complete when recv() would block.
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
                    if self.peer_id == 0 and request.get('action') == 'stop':
                        self.compact_peer = request.get('feedback_stream') == 'compact'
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
                        if self.compact_peer:
                            packet.pop('feedback', None)
                            packet.pop('remote', None)
                            packet['feedback_in_samples'] = True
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
        except (OSError, ValueError, TypeError, UnicodeError) as error:
            self.close_peer(f'TCP invalid or unavailable; stopped: {error}')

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
                if kind == STREAM_PROGRESS:
                    if len(payload) != 21:
                        raise ValueError('Invalid H7 progress length')
                    session, segment, received, applied, phase, fault = struct.unpack('<4IBI', payload)
                    stream = self.stream
                    if stream is not None and session == self.session and segment == stream.segment:
                        stream.acknowledge(received, applied)
                        self.status['trajectory_progress'] = dict(first_request=stream.peer,
                            segment=segment, received=stream.received, applied=stream.applied, phase=phase)
                        if phase == 2:
                            reason = f'轨迹被 H7 中止（0x{fault:08X}）' if fault else 'H7 已关闭当前轨迹'
                            self.stop(reason, rejected=True)
                    continue
                if kind == DYNAMICS:
                    self.pending_dynamics = decode_dynamics(payload)
                    continue
                if kind in (TORQUE, SELECTED_TORQUE):
                    self.pending_torque = decode_torque(payload, selected=kind == SELECTED_TORQUE)
                    continue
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
                    observation = self.pending_torque
                    self.pending_torque = None
                    dynamics = self.pending_dynamics
                    self.pending_dynamics = None
                    if observation and observation['session'] == self.session and observation['time_ms'] == stamp:
                        if dynamics and dynamics[0] == (self.session, stamp, observation['valid_mask']):
                            observation.update(dynamics[1])
                        feedback['torque'] = observation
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
                    feedback['joints_still'] = self.stillness.update(feedback)
                    self.weighing.append(feedback, self.device_unwrapped_ms, now)
                    if self.wire_rejection is not None and self.wire_rejection[0] == feedback['h7_request_id']:
                        feedback['bridge_rejection'] = self.wire_rejection[1]
                    if self.pending_faults:
                        feedback['faults'] = list(self.pending_faults)
                        self.pending_faults.clear()
                    self.status['feedback'] = json_values(feedback)
                    # One complete sample owns joint, calibration and remote evidence.
                    self.status['remote'] = feedback['remote']
                    if self.peer is not None and (not self.compact_peer or feedback.get('faults') or self.last_history_ms is None or
                            self.device_unwrapped_ms - self.last_history_ms >= 20):
                        if len(self.history) >= 256:
                            self.close_peer('Historical delivery overflow; stream interrupted, old motion cancelled')
                        else:
                            self.last_history_ms = self.device_unwrapped_ms
                            self.history.append(self.status['feedback'])
            if self.reference_at is not None and now - self.reference_at > .1:
                self.stop('ROS 轨迹连续 100 ms 无新采样点', rejected=True)
            if self.stream is not None and self.stream.pending:
                oldest = self.stream.pending[self.stream.applied]
                if now - oldest[1] > .1:
                    self.stop('H7 轨迹点超过 100 ms 未采用，已撤销当前段', rejected=True)
            if self.wire_command is not None and now - self.owner_time > 0.20 and self.wire_command['action'] != 'stop':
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
                        if not self.pending_zero or self.stream is not None:
                            continue
                        self.wire_id = self.wire_id % 0xffffffff + 1
                        command = dict(self.pending_zero.pop(0), session=self.session, request_id=self.wire_id)
                        encoded = encode_control(command, self.sequence)
                    elif self.stream is not None:
                        if self.stream.pending.get(0, [None, None, True])[2] is None and not (
                                self.status.get('feedback') or {}).get('joints_still'):
                            continue
                        encoded = self.stream.next_frame(self.sequence, now)
                        if encoded is None:
                            continue
                    else:
                        encoded = encode_control(self.wire_command, self.sequence)
                    self.output_turn = (producer + 1) % 3
                    break
                else:
                    return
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
        self.status['owner_motion_complete'] = bool(live and feedback.get('flags', 0) & 96 == 96 and
            self.wire_command is not None and feedback.get('h7_request_id') == self.wire_command['request_id'])
        # The HTTP observer sees one complete snapshot. It never acquires or refreshes a motion lease.
        self.arm_observation = {'v': 1, 'usb_feedback_live': live,
                                'feedback': feedback if live else None}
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
    parser.add_argument('--web-page', default=str(Path(__file__).resolve().parents[1]/'web/remote.html'))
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
