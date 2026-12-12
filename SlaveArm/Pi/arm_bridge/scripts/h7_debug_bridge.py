#!/usr/bin/env python3
"""CoRig transactions, acquisition and web remote on the native USB owner."""
import argparse
import errno
import json
import math
import os
import secrets
import select
import signal
import socket
import struct
from arm_usb_port import Port
import time
from collections import deque
from pathlib import Path
from threading import Lock

from h7_protocol import (STREAM_BLOCK, STREAM_PROGRESS, STREAM_WINDOW, stream_point, stream_frame,
                              HOST_LOAD_STATE, HOST_LOAD_PHASE, decode_host_load,
                              WIRED_STATE, EFFORT_TTL_MS, decode_effort_state, MOTION_TRIP, decode_motion_trip, CARTESIAN, decode_cartesian, DIAGNOSTICS, FAULT, TORQUE, SELECTED_TORQUE, DYNAMICS, decode_dynamics, decode_fault, decode_diagnostics,
                              decode_torque, encode_control, encode_remote, json_values)
from impedance_session import ImpedanceSession
from h7_web_remote import WebRemoteState, RemoteWebServer


H7_STOP_CAUSES = {0x022FF055: 'USB 控制租约超时', 0x062FF0A6: '遥控冻结，运动许可已撤销'}


def h7_stop_reason(code):
    """Describe the H7 first cause while retaining its raw protocol fields."""
    cause = H7_STOP_CAUSES.get(code, '轨迹被 H7 中止')
    return f'{cause}（0x{code:08X}）'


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
        self.impedance_session = ImpedanceSession(os.getenv("ARM_IMPEDANCE_ENTRY"))
        self.path = args.usb_device
        self.listener = socket.socket()
        self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.listener.setblocking(False)
        self.listener.bind((args.tcp_host, args.tcp_port))
        self.listener.listen(1)
        self.port = None
        self.impedance_session.bridge_port = self.listener.getsockname()[1]
        # Read-only grant announcements for the resident local ROS adapter.
        self.selection_socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM | socket.SOCK_NONBLOCK)
        self.selection_endpoint = f'\0arm.bridge.selection.{os.getuid()}.{self.impedance_session.bridge_port}'
        self.selection_announced_at = 0.0
        self.position_selection = (0, 0)
        self.host_selection = None
        self.peer = self.fd = None
        self.rx, self.tx, self.serial_tx = bytearray(), bytearray(), bytearray()
        self.last_control_id = None
        self.last_control_at = self.next_remote_at = 0.
        self.pending_zero = []
        self.compact_peer = False
        self.last_history_ms = None
        self.serial_tx_at = self.peer_time = self.owner_time = 0.0
        self.feedback_time = self.last_status_sent = self.next_open = 0.0
        self.feedback_bound = self.device_stamp = None
        self.peer_id = self.device_unwrapped_ms = 0
        self.output_turn = self.sequence = self.session = self.wire_id = 0
        self.history = deque()
        self.history_dropped = 0
        self.wire_map = {}
        self.pending_faults = deque(maxlen=16)
        self.pending_torque = None
        self.pending_dynamics = None
        self.fast_state = None
        self.pending_trip = None
        self.pending_cartesian = None
        self.last_impedance_hold = None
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
        mode = feedback.get('cartesian') or {}
        if mode.get('epoch'):
            loopback_owner = self.peer is not None and self.peer.getpeername()[0] == '127.0.0.1'
            host = feedback.get('host_load') or {}
            host_grant = host.get('epoch') == mode['epoch'] and host.get('session') == self.session
            allowed = action in ('timed_reference', 'opening')
            if not (loopback_owner and host_grant and allowed):
                raise ValueError('上位机控制模式由本机 ROS 接管')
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
                # The authorized onboard planner starts at the H7-applied anchor.
                # Only legacy external adapters without compact streaming use this check.
                if not mode.get('epoch') and not feedback.get('joints_still') and not feedback.get('compact_stream'):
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
            stamp = (self.status.get('feedback') or {}).get('time_ms')
            print(f'轨迹停止 session={self.session} epoch={self.host_selection} '
                  f'segment={self.stream.segment} board_ms={stamp} reason={reason}', flush=True)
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
        self.wire_id = self.port.allocate() if self.port else self.wire_id % 0xffffffff + 1
        self.wire_command = dict(command, session=self.session, request_id=self.wire_id)
        self.wire_map[self.wire_id] = external_id
        self.wire_rejection = None
        while len(self.wire_map) > 128:
            oldest = next(iter(self.wire_map))
            del self.wire_map[oldest]

    def close_peer(self, reason):
        if self.peer is not None:
            age = (time.monotonic() - self.peer_time) * 1000
            print(f'{reason}; TCP heartbeat age={age:.0f} ms, session={self.session}', flush=True)
            self.peer.close()
        self.peer = None
        self.rx.clear()
        self.tx.clear()
        self.history.clear()
        # A new TCP client restarts its local request numbering. Old H7
        # acknowledgements must never satisfy its new STOP handoff.
        self.wire_map.clear()
        self.stop(reason)
        self.status['tcp_connected'] = False

    def close_usb(self, reason):
        if self.port is not None:
            self.port.close()
            self.port = None
        self.fast_state = None
        self.fd = None
        self.last_control_id = None
        self.last_control_at = self.next_remote_at = 0.
        self.stream = None
        self.reference_at = None
        self.status.pop('trajectory_progress', None)
        self.wire_command = None
        self.serial_tx.clear()
        self.pending_zero.clear()
        self.feedback_time = 0.0
        self.feedback_bound = None
        self.history.clear()
        self.web_state.clear(reason)
        self.status.update(usb_connected=False, feedback=None, owner=reason)
        self.next_open = time.monotonic() + 1.0

    def open_usb(self, now):
        if not self.path or now < self.next_open:
            return
        self.next_open = now + 1.0
        try:
            self.session = secrets.randbelow(0xffffffff) + 1
            self.port = Port(self.path, self.impedance_session.bridge_port, self.session)
            self.fd = self.port.fileno()
            self.weighing.reset(self.session)
            self.device_stamp = None
            self.device_unwrapped_ms = 0
            self.last_history_ms = None
            self.feedback_bound = None
            self.pending_faults.clear()
            self.last_fault_id = None
            self.sequence = 0
            self.status['usb_connected'] = True
            self.stop('USB opened; waiting for fresh H7 feedback and a new user command')
        except (OSError, RuntimeError) as error:
            self.status['owner'] = f'USB unavailable: {error}'

    def receive_requests(self, now):
        try:
            connection, _ = self.listener.accept()
        except BlockingIOError:
            connection = None
        if connection is not None:
            connection.setblocking(False)
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            local = connection.getpeername()[0] == '127.0.0.1'
            if self.peer is not None or (getattr(self, 'host_selection', None) and not local):
                connection.close()
            else:
                self.peer = connection
                self.peer_id = 0
                self.history_dropped = 0
                self.compact_peer = False
                self.last_history_ms = None
                self.peer_time = now
                self.last_status_sent = 0.0
                self.history.clear()
                self.wire_map.clear()
                self.status['tcp_connected'] = True
                self.stop('TCP connected; old movement cancelled')
        if self.peer is None:
            return
        stage = 'recv'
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
            stage = 'request'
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
                elif request_id == self.peer_id and request.get('action') != 'joint_effort':
                    self.peer_time = now
                    self.accept_request({'action': 'heartbeat'}, now)
            if now - self.peer_time > 0.3:
                self.close_peer('TCP command lease expired; stopped')
                return
        except (OSError, ValueError, TypeError, UnicodeError) as error:
            self.close_peer(f'TCP {stage} invalid or unavailable; stopped: {error}')

    def send_feedback(self, now):
        """Schedule telemetry after servicing USB, including states read on this turn."""
        if self.peer is None:
            return
        try:
            # Ordered history is separate from current status. Drain multiple samples per tick,
            # while a periodic current-status packet cannot be starved by historical backlog.
            for _ in range(16):
                if not self.tx:
                    if now - self.last_status_sent >= 0.05:
                        packet = dict(self.status, kind='status', history_dropped=self.history_dropped)
                        if self.compact_peer:
                            packet.pop('feedback', None)
                            packet.pop('remote', None)
                            packet['feedback_in_samples'] = True
                        self.last_status_sent = now
                    elif self.history:
                        sample = self.history.popleft()
                        # Include queue residence in the same 300 ms diagnosis freshness budget.
                        lag = (self.device_unwrapped_ms * .001) - sample['sample_time_s']
                        if self.feedback_bound is None or now-self.feedback_bound+max(0.,lag) > .3:
                            sample = dict(sample, acquired_fresh=sample['sample_fresh'], sample_fresh=False)
                        packet = {'v': 1, 'kind': 'sample', 'feedback': sample}
                    else:
                        break
                    self.tx.extend(json.dumps(json_values(packet), allow_nan=False, separators=(',', ':')).encode() + b'\n')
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
            self.close_peer(f'TCP send invalid or unavailable; stopped: {error}')

    def receive_progress(self, payload):
        """Advance only the active session/segment and propagate its closing cause."""
        if len(payload) != 21:
            raise ValueError('Invalid H7 progress length')
        session, segment, received, applied, phase, fault = struct.unpack('<4IBI', payload)
        stream = self.stream
        if stream is not None and session == self.session and segment == stream.segment:
            stream.acknowledge(received, applied)
            self.status['trajectory_progress'] = dict(first_request=stream.peer,
                segment=segment, received=stream.received, applied=stream.applied, phase=phase)
            if phase == 2:
                reason = h7_stop_reason(fault) if fault else 'H7 已关闭当前轨迹'
                self.stop(reason, rejected=True)

    def remember_impedance_hold(self, state):
        """Remember the H7 first cause even when the mode-owned ROS process has exited.

        The fast frame proves the transition. Only a paired diagnostic can supply
        its reason. The read-only record survives deselection and USB reconnects.
        """
        if state['phase'] != 3 or not state['epoch'] or state['session'] != self.session:
            return
        previous = self.last_impedance_hold
        same_selection = (previous is not None and previous['session'] == self.session
                          and previous['epoch'] == state['epoch'])
        if same_selection:
            record = dict(previous)
        else:
            if previous and previous['session'] == self.session:
                delta = (state['time_ms'] - previous['time_ms']) & 0xffffffff
                if not 0 < delta < 0x80000000:
                    return
            record = dict(session=self.session, epoch=state['epoch'], time_ms=state['time_ms'],
                          reason=None)
        if 'reason' in state and (record['reason'] is None or
                (record['reason'] == 0 and state['reason'] != 0)):
            record.update(reason=state['reason'], diagnostic_ms=state['time_ms'])
            for field in ('accepted', 'accepted_peer_id', 'source_feedback_ms'):
                if field in state:
                    record[field] = state[field]
        if state.get('trip') and record.get('trip') is None and state.get('reason') == record['reason']:
            record['trip'] = state['trip']
        if record != previous:
            self.last_impedance_hold = record
            print('H7 impedance hold ' + json.dumps(record, separators=(',', ':')), flush=True)

    def read_feedback(self, now):
        """Bind USB events and partitioned torque observations to the owning snapshot."""
        for _ in range(64):
            try:
                record = os.read(self.fd, 268)
            except BlockingIOError:
                break
            if not record:
                raise OSError('USB worker disconnected')
            kind, sequence, sent_us, gap = struct.unpack_from('<BHQB', record)
            payload = record[12:]
            if gap:
                self.history_dropped += 1
                self.pending_torque = self.pending_dynamics = self.pending_cartesian = self.pending_trip = None
                self._gap = True
            if kind == WIRED_STATE:
                state = decode_effort_state(payload, kind)
                sent_at = sent_us * 1e-6 if sent_us else None
                if state['session'] == self.session and sent_at is not None and now-sent_at <= .20:
                    self.fast_state = state
                    if state['phase'] == 3:
                        self.remember_impedance_hold(state)
                continue
            if kind == STREAM_PROGRESS:
                self.receive_progress(payload)
                continue
            if kind == MOTION_TRIP:
                self.pending_trip = decode_motion_trip(payload)
                continue
            if kind == HOST_LOAD_STATE:
                self.latest_host_load = decode_host_load(payload)
                continue
            if kind == CARTESIAN:
                self.pending_cartesian = decode_cartesian(payload)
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
                    if event['code'] in H7_STOP_CAUSES:
                        event['reason'] = h7_stop_reason(event['code'])
                    self.pending_faults.append(event)
                    print(f"H7 fault 0x{event['code']:08X}; session={self.session}; "
                          f"request={event['h7_request_id']}; event={event['event_id']}", flush=True)
                continue
            if kind == DIAGNOSTICS:
                feedback = decode_diagnostics(payload)
                if feedback['session'] != self.session:
                    continue
                stamp = feedback['time_ms']
                cartesian = getattr(self, 'pending_cartesian', None)
                self.pending_cartesian = None
                trip = getattr(self, 'pending_trip', None)
                self.pending_trip = None
                if cartesian and trip and all(trip[k]==cartesian[k] for k in ('session','epoch','time_ms')):
                    cartesian['trip'] = trip
                if cartesian and cartesian['time_ms'] == stamp and cartesian['session'] == self.session:
                    accepted = cartesian.get('accepted')
                    origin = self.port.origin(accepted) if self.port and accepted else None
                    if origin and origin[0] == cartesian['epoch']:
                        cartesian['source_feedback_ms'], cartesian['accepted_peer_id'] = origin[1:3]
                        if origin[4] >= origin[3] > 0:
                            cartesian['pi_usb_roundtrip_us'] = origin[4] - origin[3]
                    feedback['cartesian'] = cartesian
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
                if feedback.get('cartesian', {}).get('phase') == 3:
                    self.remember_impedance_hold(feedback['cartesian'])
                self.feedback_time = now  # Transport activity is distinct from sample freshness.
                # H7 echoes a frame it already received. Its sampling happens afterwards;
                # allow the firmware's 50ms motor-feedback age as a conservative margin.
                sent_at = sent_us * 1e-6 if sent_us else None
                self.feedback_bound = sent_at - 0.05 if sent_at is not None else None
                fresh = self.feedback_bound is not None and now - self.feedback_bound <= 0.3
                feedback['request_id'] = self.wire_map.get(feedback['h7_request_id'])
                feedback['sample_time_s'] = self.device_unwrapped_ms * 0.001
                feedback['sample_fresh'] = fresh
                feedback['joints_still'] = self.stillness.update(feedback)
                if getattr(self, '_gap', False):
                    feedback['history_gap'] = True
                    self._gap = False
                self.weighing.append(feedback, self.device_unwrapped_ms, now)
                if self.wire_rejection is not None and self.wire_rejection[0] == feedback['h7_request_id']:
                    feedback['bridge_rejection'] = self.wire_rejection[1]
                if self.pending_faults:
                    feedback['faults'] = list(self.pending_faults)
                    self.pending_faults.clear()
                latest = getattr(self,'fast_state',None)
                if (latest and latest['session']==self.session and feedback.get('cartesian') and
                        latest['epoch']==feedback['cartesian']['epoch'] and
                        min((stamp-latest['time_ms'])&0xffffffff,(latest['time_ms']-stamp)&0xffffffff)<=EFFORT_TTL_MS):
                    feedback['host_effort'] = True
                host_load = getattr(self, 'latest_host_load', None)
                if (host_load and host_load['session'] == self.session and cartesian and
                    host_load['epoch'] == cartesian['epoch'] and
                    min((stamp-host_load['time_ms'])&0xffffffff,(host_load['time_ms']-stamp)&0xffffffff) <= 35):
                    feedback['host_load'] = host_load
                feedback['web_backoff'] = (feedback['remote']['source'] == 2 and self.web_state.input_backoff())
                self.status['feedback'] = json_values(feedback)
                # One complete sample owns joint, calibration and remote evidence.
                previous = self.status.get('remote') or {}
                remote = feedback['remote']
                fields = ('source', 'generation', 'physical_live', 'web_live', 'rearm_required')
                if any(remote.get(k) != previous.get(k) for k in fields):
                    print(f'H7 remote state: session={self.session}, board_ms={stamp}, '
                          + ', '.join(f'{k}={remote.get(k)}' for k in fields), flush=True)
                self.status['remote'] = remote
                if self.peer is not None and (not self.compact_peer or feedback.get('faults') or self.last_history_ms is None or
                        self.device_unwrapped_ms - self.last_history_ms >= 20):
                    self.last_history_ms = self.device_unwrapped_ms
                    self.queue_history(self.status['feedback'])

    def queue_history(self, feedback):
        """Preserve fault/rejection evidence; report dropped observations to the recorder."""
        if len(self.history) >= 256:
            # Collapse the backlog in one pass: replaying seconds of old samples ahead
            # of the latest state would still make a healthy motion appear offline.
            retained = deque()
            last_rejection = None
            gap = False
            for sample in self.history:
                reason = sample.get('bridge_rejection')
                rejection = (sample.get('h7_request_id'), reason) if reason else None
                if sample.get('faults') or (rejection and rejection != last_rejection):
                    retained.append(dict(sample, history_gap=True) if gap else sample)
                    gap = False
                else:
                    self.history_dropped += 1
                    gap = True
                last_rejection = rejection
            self.history = retained
            if len(retained) == 256:
                if feedback.get('faults') or (feedback.get('bridge_rejection') and
                        (feedback.get('h7_request_id'),feedback['bridge_rejection']) != last_rejection):
                    self.close_peer('故障及拒绝回执队列已满，无法可靠交付；已停止')
                    return
                self.history_dropped += 1
                return
            if gap:
                feedback = dict(feedback, history_gap=True)
        self.history.append(feedback)

    def write_usb(self, now):
        """Drain a partial write before scheduling the next round-robin producer."""
        if not self.serial_tx and self.wire_command is not None:
            self.sequence = (self.sequence + 1) & 0xffff
            # Round-robin among the three actual producers. Continuous web input and
            # zero requests cannot starve the independent application heartbeat/lease.
            for offset in range(3):
                producer = (self.output_turn + offset) % 3
                if producer == 1:
                    # Web DBUS retains its normal 10 ms cadence in the 1 ms effort service loop.
                    if now < self.next_remote_at:
                        continue
                    remote = self.web_state.take_packet() if self.status.get('usb_feedback_live') else None
                    if remote is None:
                        continue
                    encoded = encode_remote(remote, self.session, self.sequence)
                    self.next_remote_at = now + .010
                elif producer == 2:
                    if not self.pending_zero or self.stream is not None:
                        continue
                    self.wire_id = self.port.allocate() if self.port else self.wire_id % 0xffffffff + 1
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
                    if (self.last_control_id == self.wire_command['request_id']
                            and now-self.last_control_at < .010):
                        continue
                    # Another USB producer cannot postpone the first STOP or renew this heartbeat clock.
                    encoded = encode_control(self.wire_command, self.sequence)
                    self.last_control_id = self.wire_command['request_id']
                    self.last_control_at = now
                self.output_turn = (producer + 1) % 3
                break
            else:
                return False
            self.serial_tx.extend(encoded)
            self.serial_tx_at = now
        if self.serial_tx:
            try:
                count = os.write(self.fd, self.serial_tx)
                del self.serial_tx[:count]
            except BlockingIOError:
                pass
            if self.serial_tx and now - self.serial_tx_at > 0.1:
                raise OSError('USB write deadline exceeded')
        return True

    def usb(self, now):
        """Service feedback before evaluating deadlines and producing the next frame."""
        if self.fd is None:
            self.open_usb(now)
            return
        try:
            self.read_feedback(now)
            if self.reference_at is not None and now - self.reference_at > .1:
                self.stop('ROS 轨迹连续 100 ms 无新采样点', rejected=True)
            if self.stream is not None and self.stream.pending:
                oldest = self.stream.pending[self.stream.applied]
                if now - oldest[1] > .1:
                    self.stop('H7 轨迹点超过 100 ms 未采用，已撤销当前段', rejected=True)
            if self.wire_command is not None and now - self.owner_time > 0.20 and self.wire_command['action'] != 'stop':
                self.stop('操作端租约超时；旧运动已取消')
            if not self.write_usb(now):
                return
            wire_at = self.port.selection()[0] * 1e-6 if self.port else self.feedback_time
            if wire_at and now - wire_at > 0.3:
                raise OSError('Fresh H7 feedback expired')
        except (OSError, ValueError, struct.error) as error:
            self.close_usb(f'USB stopped: {error}')

    def wait_for_io(self):
        """Wake on USB/peer readiness; periodic work also runs without incoming bytes."""
        readers = [self.listener]
        writers = []
        if self.peer is not None:
            readers.append(self.peer)
            if self.tx:
                writers.append(self.peer)
        if self.fd is not None:
            readers.append(self.fd)
            if self.serial_tx:
                writers.append(self.fd)
        select.select(readers, writers, [], .01)

    def publish_position_selection(self, now, selected):
        """Announce a physical grant on first fresh sample; refresh or revoke it in place."""
        identity = (0, 0)
        if self.host_selection and selected.get('flags', 0) & 1:
            key = (self.session, self.host_selection)
            if (key == self.position_selection or
                    (selected.get('sample_fresh') and selected['cartesian']['phase'] in (1, 2))):
                identity = key
        changed = identity != self.position_selection
        if changed:
            if self.position_selection != (0, 0) and self.peer and self.peer.getpeername()[0] == '127.0.0.1':
                self.close_peer('H7 已撤销本次上位机控制许可')
            self.position_selection = identity
            print(f'H7 position selection session={identity[0]} epoch={identity[1]}', flush=True)
        if changed or (identity != (0, 0) and now - self.selection_announced_at >= .02):
            self.selection_announced_at = now
            packet = struct.pack('<QII', time.monotonic_ns() // 1000, *identity)
            try:
                self.selection_socket.sendto(packet, self.selection_endpoint)
            except (BlockingIOError, ConnectionRefusedError, FileNotFoundError):
                pass  # The next heartbeat reaches a resident adapter that has started meanwhile.

    def tick(self):
        now = time.monotonic()
        self.receive_requests(now)
        self.usb(time.monotonic())
        self.send_feedback(time.monotonic())
        now = time.monotonic()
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
                                'feedback': feedback if live else None,
                                'last_impedance_hold': self.last_impedance_hold}
        # Read the native grant even during a slow observation backlog. A later, explicit H7
        # revocation takes precedence over the preceding fast status of the same selection.
        selected = feedback
        grant_live = live
        position_grant = {}
        if self.port:
            _, received_us, epoch, phase, mask = self.port.selection()
            native_live = received_us and now - received_us * 1e-6 <= .20
            mode = feedback.get('cartesian') or {}
            released = (mode.get('session') == self.session and mode.get('epoch') == epoch
                        and mode.get('phase') == 3)
            if native_live and not released:
                selected = dict(session=self.session, flags=1, sample_fresh=mask==255, host_effort=True,
                                host_load=bool(phase & HOST_LOAD_PHASE),
                                cartesian=dict(session=self.session, epoch=epoch, phase=phase & ~HOST_LOAD_PHASE))
                grant_live = True
                if phase & HOST_LOAD_PHASE:
                    position_grant = selected
        previous_host_selection = self.host_selection
        selected_mode = selected.get('cartesian') or {}
        self.host_selection = selected_mode.get('epoch') if (
            grant_live and selected.get('host_load') and selected_mode.get('phase') in (1, 2)) else None
        # On exiting the physical mode H7 stops sending its fast grant immediately.
        # Ordinary USB feedback remains live and cannot keep the headless motion owner.
        if previous_host_selection and not self.host_selection:
            grant_live = False
        if self.host_selection and self.peer and self.peer.getpeername()[0] != '127.0.0.1':
            self.close_peer('上位机控制模式已选中；实机 ROS 接管原 TCP 位置链路')
        self.publish_position_selection(time.monotonic(), position_grant)
        self.impedance_session.update(grant_live, selected)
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
            if self.port:
                self.port.close()
        self.selection_socket.close()
        self.listener.close()
        self.impedance_session.close()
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
            bridge.tick()
            bridge.wait_for_io()
    finally:
        bridge.close()


if __name__ == '__main__':
    main()
