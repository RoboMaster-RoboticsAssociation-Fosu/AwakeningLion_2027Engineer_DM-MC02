#!/usr/bin/env python3
"""Own the Pi motion connection and expose the same ROS planner to RViz and CoRig."""

from collections import OrderedDict
import errno
import ipaddress
import json
import math
import os
import select
import socket
import time

from action_msgs.msg import GoalStatus
from arm_v2_cat_interfaces.action import MoveArm
from h7_feedback_health import held_angles, hold_errors, unavailable_axes
from h7_observer import joint_sample
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import UInt8
from trajectory_msgs.msg import JointTrajectoryPoint


# Allow the previous STOP to reach H7 and the Pi stillness window to settle.
HOLD_WAIT_S = 1.5


H7_STOP_CAUSES = {0x022FF055: 'USB 控制租约超时', 0x062FF0A6: '遥控冻结，运动许可已撤销'}


def h7_stop_text(reason=None, code=None):
    """Name structured faults and the raw closing reason emitted by older bridges."""
    if reason:
        for value, label in H7_STOP_CAUSES.items():
            if reason == f'轨迹被 H7 中止（0x{value:08X}）':
                return f'{label}（0x{value:08X}）'
        return reason
    if code is None:
        return 'H7 已中止当前轨迹'
    return f"{H7_STOP_CAUSES.get(code, '轨迹被 H7 中止')}（0x{code:08X}）"


class LineConnection:
    """Bounded nonblocking JSON stream. Backpressure closes the motion connection."""

    def __init__(self, sock):
        self.sock = sock
        sock.setblocking(False)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.rx = bytearray()
        self.tx = bytearray()
        self.history_gap = False

    def queue(self, packet):
        # Ordinary observations yield space to the next status and control receipts.
        # Never discard a partial JSON line, a queued command or a discrete fault.
        kind = packet.get('kind')
        feedback = packet.get('feedback') or {}
        if kind == 'sample':
            if len(self.tx) >= 8192 and not feedback.get('faults') and not feedback.get('bridge_rejection'):
                self.history_gap = True
                return
            if self.history_gap:
                packet = dict(packet, feedback=dict(feedback, history_gap=True))
                self.history_gap = False
        elif kind == 'status' and len(self.tx) >= 16384:
            return  # Periodic state is sent again from the current snapshot.
        payload = json.dumps(packet, allow_nan=False, separators=(',', ':')).encode() + b'\n'
        if len(self.tx) + len(payload) > 32768:
            raise OSError('TCP send queue blocked')
        self.tx.extend(payload)

    def receive(self):
        try:
            if self.tx:
                count = self.sock.send(self.tx)
                del self.tx[:count]
        except BlockingIOError:
            pass
        try:
            data = self.sock.recv(65536)
        except BlockingIOError:
            return
        if not data:
            raise OSError('TCP peer disconnected')
        self.rx.extend(data)
        if len(self.rx) > 131072:
            raise OSError('TCP receive queue blocked')
        lines = self.rx.split(b'\n')
        self.rx = bytearray(lines.pop())
        for line in lines:
            packet = json.loads(line)
            if not isinstance(packet, dict) or packet.get('v') != 1:
                raise ValueError('Unexpected TCP packet')
            yield packet


class H7Control(Node):
    """Arbitrate physical commands in one ROS executor and never replay a lost trajectory."""

    floor_top_m = None

    def __init__(self):
        super().__init__('h7_control')
        if self.floor_top_m is not None and os.environ.get('PITCH_BENCH_FLOOR_TOP_M') != str(self.floor_top_m):
            raise RuntimeError('Pitch 实机适配器必须使用本工程的地面碰撞场景')
        ip = ipaddress.IPv4Address(self.declare_parameter('pi_host', '10.42.0.1').value)
        port = self.declare_parameter('pi_port', 18791).value
        local_port = self.declare_parameter('local_port', 18792).value
        self.address = (str(ip), port)
        self.listener = socket.socket()
        self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.listener.bind(('127.0.0.1', local_port))
        self.listener.listen(1)
        self.listener.setblocking(False)
        self.pi = self.operator = None
        self.connecting = False
        self.connect_at = self.retry_at = self.status_at = self.sample_at = self.heartbeat_at = 0.
        self.operator_at = self.operator_status_at = 0.
        self.operator_compact = False
        self.operator_feedback = None
        self.pi_link_reason = '正在连接泰山派'
        self.status = self.operator_status = self.feedback = None
        self.sample_id = None
        self.sequence = self.operator_id = 0
        self.ids = OrderedDict()
        self.manual_id = None
        self.manual_until = 0.
        self.reference_at = None
        self.reference_first = 0
        self.reference_failed = False
        self.ros_motion = self.task = None
        self.joints = self.create_publisher(JointState, '/joint_states', qos_profile_sensor_data)
        self.display_joints = self.create_publisher(JointState, '/h7/display_joint_states', qos_profile_sensor_data)
        self.held_joints = self.create_publisher(JointState, '/right_arm/held_joint_targets', qos_profile_sensor_data)
        self.control = self.create_publisher(UInt8, '/right_arm/transport_ready', 5)
        self.references = self.create_subscription(JointTrajectoryPoint, '/right_arm/joint_reference', self.reference, 5)
        self.planner = ActionClient(self, MoveArm, '/right/move_arm')
        # Match the I/O watchdog clock even if WSL system time is corrected.
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(.01, self.tick, clock=self.steady_clock)

    def send(self, action, *, manual_id=None, **fields):
        if self.pi is None or self.connecting:
            raise OSError('Pi 控制连接不可用')
        self.sequence += 1
        self.pi.queue(dict(fields, v=1, id=self.sequence, action=action))
        self.ids[self.sequence] = (action, manual_id)
        while len(self.ids) > 128:
            self.ids.popitem(last=False)
        return self.sequence

    def cancel(self, reason):
        """Clear a queued goal or cancel the active goal and revoke its timed output."""
        if self.task is not None and not self.task['cancelled']:
            self.ros_motion = dict(id=self.task['id'], phase='failed', message=reason)
            if 'future' not in self.task:
                self.task = None
            else:
                self.task['cancelled'] = True
                if self.task.get('handle') is not None:
                    self.task['handle'].cancel_goal_async()
        if self.reference_at is not None:
            self.reference_at = None
            self.send('stop')

    def lose_pi(self, now, reason):
        if self.status is not None:
            self.get_logger().warning('Pi control TCP disconnected: ' + reason)
        if self.pi is not None:
            self.pi.sock.close()
        self.pi = None
        self.connecting = False
        self.retry_at = now + .5
        self.status = self.operator_status = self.operator_feedback = self.feedback = self.sample_id = None
        self.manual_id = self.reference_at = None
        self.reference_failed = True
        self.pi_link_reason = f'ROS 适配器与泰山派的 TCP 连接中断：{reason}'
        self.cancel(self.pi_link_reason)

    def accept_operator(self, now):
        try:
            sock, _ = self.listener.accept()
        except BlockingIOError:
            return
        if self.operator is not None:
            sock.close()
            return
        self.operator = LineConnection(sock)
        self.operator_at = now
        self.operator_status_at = 0.
        self.operator_id = 0
        self.operator_compact = False
        self.ros_motion = None

    def drop_operator(self):
        if self.operator is not None:
            self.operator.sock.close()
        self.operator = None
        if self.task is not None or self.manual_id is not None:
            self.cancel('CoRig 连接已断开')
            if self.manual_id is not None:
                self.manual_id = None
                self.send('stop')

    def pi_tick(self, now):
        if self.pi is None and now >= self.retry_at:
            self.pi = LineConnection(socket.socket())
            error = self.pi.sock.connect_ex(self.address)
            if error not in (0, errno.EINPROGRESS, errno.EWOULDBLOCK):
                raise OSError(error, 'Pi TCP connect failed')
            self.sequence = 0
            self.ids.clear()
            self.connect_at = now
            self.connecting = True
        if self.pi is None:
            return
        if self.connecting:
            if now - self.connect_at > 1.:
                raise OSError('Pi TCP connect timed out')
            _, writable, _ = select.select([], [self.pi.sock], [], 0)
            if not writable:
                return
            error = self.pi.sock.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
            if error:
                raise OSError(error, 'Pi TCP connect failed')
            self.connecting = False
            self.status_at = now
            self.send('stop', feedback_stream='compact')
            self.reference_failed = False
        if now - self.heartbeat_at >= .04:
            self.pi.queue(dict(v=1, id=self.sequence, action='heartbeat'))
            self.heartbeat_at = now
        for packet in self.pi.receive():
            self.on_feedback(packet, now)
        if now - self.status_at > .45:
            raise OSError('Pi 状态流超时')

    def hold_position(self, feedback):
        """Return the anchor the selected transport allows for a new trajectory."""
        return held_angles(feedback)

    def on_feedback(self, packet, now):
        """Use ordered fresh H7 samples for ROS, and translate request IDs for CoRig."""
        kind = packet.get('kind')
        if kind == 'status':
            self.status = packet
            self.status_at = now
            progress = packet.get('trajectory_progress') or {}
            if (self.reference_at is not None and self.task is not None and self.ros_motion and
                    not self.task['cancelled'] and progress.get('first_request') == self.reference_first):
                if progress.get('phase') == 2:
                    self.reference_failed = True
                    self.cancel(h7_stop_text(progress.get('reason')))
                else:
                    applied = progress['applied']
                    self.ros_motion['message'] = ('等待 H7 接收并采用首点' if not applied else
                        f"H7 执行中，已收到 {progress['received']} 点，已采用 {applied} 点")
        elif kind != 'sample':
            raise ValueError('Unknown Pi response')
        feedback = packet.get('feedback')
        translated = packet
        if isinstance(feedback, dict):
            identity = (feedback.get('session'), feedback.get('time_ms'))
            fresh_sample = kind == 'sample' and feedback.get('sample_fresh') and identity != self.sample_id
            sequence = feedback.get('request_id')
            action, local_id = self.ids.get(sequence, (None, None))
            translated = dict(packet, feedback=dict(feedback, request_id=local_id))
            events = feedback.get('faults', [])
            translated_faults = []
            manual_failed = False
            for event in events:
                event_id = event.get('request_id')
                event_action, operator_id = self.ids.get(event_id, (None, None))
                translated_faults.append(dict(event, request_id=operator_id))
                manual_failed |= event_id is not None and event_id == self.manual_id
                if (event_action == 'timed_reference' and self.reference_at is not None
                        and event_id >= self.reference_first):
                    self.reference_failed = True
                    self.cancel(h7_stop_text(event.get('reason'), event['code']))
            if events:
                translated['feedback']['faults'] = translated_faults
            if fresh_sample and (manual_failed or (
                    sequence == self.manual_id and sequence is not None and (
                        feedback.get('bridge_rejection') or feedback.get('flags', 0) & 64))):
                self.manual_id = None
            if (action == 'timed_reference' and self.reference_at is not None and
                    sequence >= self.reference_first and feedback.get('bridge_rejection')):
                self.reference_failed = True
                self.cancel(feedback['bridge_rejection'])
            # The Pi can send a newer status snapshot before older queued history.
            # Only the ordered sample stream drives ROS feedback and watchdog timing.
            if fresh_sample:
                self.sample_id = identity
                self.feedback = feedback
                self.operator_feedback = translated['feedback']
                self.sample_at = now
                msg = joint_sample(feedback, self.get_clock().now().to_msg())
                if msg is not None:
                    held = self.hold_position(feedback)
                    self.held_joints.publish(JointState(
                        header=msg.header, name=list(msg.name[:7]) if held is not None else [],
                        position=held if held is not None else []))
                    self.joints.publish(msg)
                    if len(msg.name) == 7:
                        # Keep the fingers attached in RViz before calibration. The planner
                        # receives the original measured topic, with these two axes absent.
                        msg = JointState(header=msg.header,
                            name=list(msg.name) + [f'right_link_009_{i}_joint' for i in (1, 2)],
                            position=list(msg.position) + [0., 0.])
                    self.display_joints.publish(msg)
        if kind == 'status':
            self.operator_status = translated
        elif self.operator is not None:
            try:
                self.operator.queue(translated)
            except OSError:
                self.drop_operator()

    def readiness(self, now):
        """Use the bench client's existing admission contract for explicit commands."""
        reason = self.readiness_error(now)
        if not reason:
            if not self.operator_id:
                reason = '等待操作端建立控制连接'
            elif self.task is not None or self.reference_at is not None:
                reason = '上一条轨迹仍在执行或释放中'
            elif self.hold_position(self.feedback or {}) is None:
                reason = '等待 H7 返回有效保持参考'
            elif not self.planner.server_is_ready():
                reason = 'ROS 实机规划服务未就绪'
        return dict(ros_ready=not reason, ros_ready_reason=reason)

    def publish_operator_status(self, now):
        """Keep the local CoRig socket observable even when the Pi link is down."""
        if now - self.operator_status_at < .05:
            return
        self.operator_status_at = now
        connected = self.operator_status is not None
        packet = dict(self.operator_status or {}, v=1, kind='status', ros_planning=True,
                      pi_connected=connected, ros_motion=self.ros_motion, **self.readiness(now))
        if self.floor_top_m is not None:
            packet['bench_floor_top_m'] = self.floor_top_m
        if not connected:
            packet.update(usb_feedback_live=False, owner=self.pi_link_reason)
        elif not packet.get('usb_feedback_live'):
            reason = packet.get('owner')
            packet['owner'] = '泰山派已连接，等待 H7 USB 实测反馈' + (f'：{reason}' if reason else '')
        if self.operator_compact:
            packet.pop('feedback', None)
            packet.pop('remote', None)
            packet['feedback_in_samples'] = True
        else:
            packet.pop('feedback_in_samples', None)
            packet['feedback'] = self.operator_feedback if packet.get('usb_feedback_live') else None
        self.operator.queue(packet)

    def feedback_error(self, now):
        """Keep transport, lease and motor faults separate from the normal handoff."""
        feedback = self.feedback or {}
        if self.status is None:
            return self.pi_link_reason
        if not self.status.get('usb_feedback_live'):
            return '泰山派未收到有效 H7 USB 反馈'
        if now - self.sample_at >= .10:
            return 'H7 有序实测反馈超过 100 ms 未更新'
        if not feedback.get('timed_reference') or feedback.get('flags', 0) & 7 != 7:
            return 'H7 运动许可、夹爪归零或定时轨迹能力未就绪'
        if error := unavailable_axes(feedback):
            return error
        return ''

    def handoff_error(self, now):
        """Explain why the previous action has not released its hold yet."""
        if self.manual_id is not None:
            return '正在等待 H7 确认上一动作'
        if now < self.manual_until:
            return '正在等待上一动作停止并保持'
        if self.reference_failed:
            return '上一条轨迹中止，等待反馈确认停稳'
        return ''

    def readiness_error(self, now):
        return self.feedback_error(now) or self.handoff_error(now)

    def ready(self, now):
        return not self.readiness_error(now)

    def transport_mode(self, now):
        """ROS motion readiness (bit 0) and measured stillness (bit 1)."""
        if not self.ready(now):
            return 0
        return 3 if (self.feedback or {}).get('joints_still') else 1

    def reference(self, msg):
        """An empty point stops; a sample is legal only in a fresh, increasing stream."""
        now = time.monotonic()
        try:
            if not msg.positions:
                if self.reference_at is not None:
                    self.reference_at = None
                    # Wait for acknowledgement of this STOP, not a previous timed sample.
                    self.manual_id = self.send('stop')
                    self.manual_until = now + .05
                return
            if not self.ready(now):
                return
            stamp = msg.time_from_start.sec * 1000 + msg.time_from_start.nanosec // 1000000
            if self.reference_at is None and stamp != 0:
                return
            fields = dict(trajectory_time_ms=stamp, joint_rad=list(msg.positions),
                          joint_velocity_rad_s=list(msg.velocities))
            point_id = self.send('timed_reference', **fields)
            if self.reference_at is None:
                self.reference_first = point_id
            self.reference_at = now
        except (OSError, ValueError) as error:
            self.lose_pi(now, str(error))

    def handle_operator(self, message, now):
        request_id = message.get('id')
        action = message.get('action')
        if type(request_id) is not int or not 1 <= request_id <= 0xffffffff:
            raise ValueError('Invalid CoRig action ID')
        if action == 'heartbeat':
            if request_id == self.operator_id:
                self.operator_at = now
            return
        if request_id <= self.operator_id:
            return
        if self.operator_id == 0 and action == 'stop':
            self.operator_compact = message.get('feedback_stream') == 'compact'
        self.operator_id = request_id
        self.operator_at = now
        if action == 'ros_move':
            self.move(request_id, message, now)
        elif action == 'stop':
            if self.reference_at is not None:
                self.reference_failed = True
                self.manual_until = now + .20
            self.reference_at = None
            self.cancel('收到 CoRig 停止指令')
            if self.pi is not None and not self.connecting:
                self.manual_id = self.send('stop', manual_id=request_id)
                self.manual_until = now + .05
        elif self.task is None and self.reference_at is None:
            if self.pi is not None and not self.connecting:
                fields = {k: v for k, v in message.items() if k not in ('id', 'v', 'action')}
                sequence = self.send(action, manual_id=request_id, **fields)
                self.manual_id = None if action == 'set_zero' else sequence
                self.manual_until = now + .25 if action == 'set_zero' else now

    def move(self, request_id, message, now):
        """Validate the request and reserve the planner while the handoff settles."""
        error = self.feedback_error(now)
        # ROS can report completion before its empty reference reaches this subscriber.
        finishing = (self.ros_motion or {}).get('phase') == 'completed'
        if self.task is not None or (self.reference_at is not None and not finishing):
            error = 'ROS 实机规划器正在执行其他动作'
        elif not self.planner.server_is_ready():
            error = 'ROS 实机规划服务未就绪'
        if error:
            self.ros_motion = dict(id=request_id, phase='failed', message=error)
            return
        goal = MoveArm.Goal(execute_after_planning=True)
        axis = None
        if message.get('named_state') == 'initial':
            goal.goal_type = MoveArm.Goal.GOAL_NAMED_STATE
            goal.named_state = 'initial'
        else:
            if 'joint' in message:
                axis, value = message['joint'], message.get('value')
                if (type(axis) is not int or not 0 <= axis < 7 or
                        type(value) not in (int, float) or not math.isfinite(value)):
                    self.ros_motion = dict(id=request_id, phase='failed', message='ROS 单轴目标无效')
                    return
            else:
                target = message.get('joint_rad')
                if (not isinstance(target, list) or len(target) != 7 or
                        any(type(q) not in (int, float) or not math.isfinite(q) for q in target)):
                    self.ros_motion = dict(id=request_id, phase='failed', message='ROS 目标必须为七轴有限关节角')
                    return
                goal.joint_targets_rad = [float(q) for q in target]
            # The planner snapshots current joints and rechecks that actual plan
            # start after solving. A second comparison with CoRig's sample is stale.
            goal.goal_type = MoveArm.Goal.GOAL_JOINT_POSITIONS
            goal.joint_names = [f'right_link_{i:03d}_joint' for i in range(2, 9)]
        self.ros_motion = dict(id=request_id, phase='waiting', message='正在等待 H7 新鲜反馈')
        self.task = dict(id=request_id, goal=goal, sample_id=self.sample_id,
                         deadline=now + HOLD_WAIT_S, cancelled=False,
                         finishing=self.reference_at is not None)
        if axis is not None:
            self.task.update(axis=axis, value=float(value))

    def poll_handoff(self, task, now):
        """Dispatch only after a newer sample confirms a stationary hold in the same session."""
        if self.operator is None or self.operator_id != task['id']:
            # Preserve the status of the newer operator request.
            self.task = None
            return
        error = self.feedback_error(now)
        if self.reference_at is not None and not task['finishing']:
            error = 'ROS 实机规划器正在执行其他动作'
        elif not self.planner.server_is_ready():
            error = 'ROS 实机规划服务未就绪'
        elif not error and self.sample_id[0] != task['sample_id'][0]:
            error = 'H7 USB 会话已变化，请重新发起动作'
        if not error:
            missing = hold_errors(self.feedback)
            if self.reference_at is not None:
                missing.append('上一段轨迹尚未关闭')
            else:
                task['finishing'] = False
            if handoff := self.handoff_error(now):
                missing.insert(0, handoff)
            if self.sample_id == task['sample_id']:
                missing.append('尚未收到请求之后的新反馈')
            if now >= task['deadline']:
                detail = '、'.join(missing) if missing else '保持确认和停稳反馈到达过晚'
                error = f'等待 H7 保持与停稳超时（{HOLD_WAIT_S:g} s）：{detail}'
            elif missing:
                self.ros_motion['message'] = '正在等待：' + '、'.join(missing)
            else:
                try:
                    goal = task.pop('goal')
                    if 'axis' in task:
                        # Other axes keep the targets acknowledged in this same sample.
                        target = self.hold_position(self.feedback)
                        target[task['axis']] = task['value']
                        goal.joint_targets_rad = target
                    task['start_joint_rad'] = self.feedback['position'][:7]
                    task['future'] = self.planner.send_goal_async(goal)
                except Exception as failure:
                    error = f'ROS 实机规划请求发送失败：{failure}'
                else:
                    self.ros_motion.update(phase='running', message='ROS 正在规划和执行')
        if error:
            self.get_logger().warning(f"CoRig 动作 {task['id']}：{error}")
            self.ros_motion = dict(id=task['id'], phase='failed', message=error)
            self.task = None

    def poll_goal(self, now):
        task = self.task
        if task is None:
            return
        if 'future' not in task:
            self.poll_handoff(task, now)
            return
        if not task['future'].done():
            return
        try:
            response = task['future'].result()
            if 'handle' not in task:
                if response.accepted:
                    task['handle'] = response
                    task['future'] = response.get_result_async()
                    if task['cancelled']:
                        response.cancel_goal_async()
                    return
                phase, message = 'failed', 'ROS 拒绝动作，请等待停稳并检查是否有其他操作'
            else:
                ok = response.status == GoalStatus.STATUS_SUCCEEDED and response.result.success
                phase, message = ('completed' if ok else 'failed'), response.result.message
        except Exception as error:
            phase, message = 'failed', str(error)
        if not task['cancelled'] and self.operator is not None and self.operator_id == task['id']:
            self.ros_motion = dict(id=task['id'], phase=phase, message=message)
            if phase == 'completed':
                if 'start_joint_rad' in task:
                    self.ros_motion['start_joint_rad'] = task['start_joint_rad']
                # A status frame can overtake older samples in CoRig's processing queue.
                # Mark the earliest device sample usable after this action completes.
                stamp = (self.feedback or {}).get('sample_time_s')
                if type(stamp) in (int, float) and math.isfinite(stamp):
                    self.ros_motion['completed_sample_time_s'] = stamp
                else:
                    self.ros_motion.update(phase='failed', message='ROS 到位时缺少有效的 H7 反馈时间')
        self.task = None

    def tick(self):
        now = time.monotonic()
        try:
            self.pi_tick(now)
            self.accept_operator(now)
            if self.operator is not None:
                try:
                    for message in self.operator.receive():
                        self.handle_operator(message, now)
                    if now - self.operator_at > .35:
                        self.get_logger().warning('Local CoRig heartbeat expired')
                        self.drop_operator()
                    else:
                        self.publish_operator_status(now)
                except (OSError, ValueError, TypeError) as error:
                    self.get_logger().warning(str(error))
                    self.drop_operator()
            if self.reference_at is not None:
                reason = ('ROS 轨迹连续 100 ms 无新采样点' if now - self.reference_at >= .10
                          else self.readiness_error(now))
                if reason:
                    self.reference_failed = True
                    self.manual_until = now + .20
                    self.cancel(reason)
            if (self.reference_failed and self.reference_at is None and now >= self.manual_until and
                    self.hold_position(self.feedback or {}) is not None):
                self.reference_failed = False
        except (OSError, ValueError, TypeError, KeyError) as error:
            self.lose_pi(now, str(error))
        self.control.publish(UInt8(data=self.transport_mode(now)))
        self.poll_goal(now)

    def close(self):
        # Closing Pi's only TCP owner revokes its USB command lease.
        for peer in (self.operator, self.pi):
            if peer is not None:
                peer.sock.close()
        self.listener.close()


def run(control_type=H7Control):
    """Launch the project-selected controller in its ROS context."""
    rclpy.init()
    node = control_type()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
