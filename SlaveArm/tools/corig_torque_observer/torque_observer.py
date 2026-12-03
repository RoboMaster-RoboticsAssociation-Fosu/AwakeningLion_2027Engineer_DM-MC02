"""Observe the Pi's ordered samples and explicitly lease H7 torque-mode control."""
import errno
import ipaddress
import json
import math
import select
import socket
import time
import threading
from urllib.request import urlopen


AXES = ('yaw', 'pitch1', 'roll1', 'pitch2', 'roll2', 'pitch3', 'roll3', 'grip')
CHANNELS = ('gravity_nm', 'closed_loop_nm', 'output_nm', 'friction_nm', 'inertia_nm', 'measured_nm', 'target_rad', 'actual_rad')


def numbers(values):
    if not isinstance(values, list) or len(values) != len(AXES):
        raise ValueError('H7 八轴样本格式无效')
    return [value if type(value) in (int, float) and math.isfinite(value) else None for value in values]


def sample_from_feedback(feedback):
    """Use a single timestamp and grip drive angle in rad for the eighth axis."""
    torque = feedback.get('torque')
    if not feedback.get('sample_fresh') or not isinstance(torque, dict):
        return None
    stamp = feedback.get('sample_time_s')
    mode = torque.get('mode')
    if type(stamp) not in (int, float) or not math.isfinite(stamp) or mode not in (0, 1, 2, *range(16, 32)):
        raise ValueError('H7 力矩时间戳或模式无效')
    values = {field: numbers(torque.get(field)) for field in CHANNELS[:3]}
    extended = 'friction_nm' in torque and 'inertia_nm' in torque
    for field in ('friction_nm','inertia_nm'):
        values[field] = numbers(torque[field]) if extended else [None]*8
    values['measured_nm'] = numbers(feedback['feedback_torque_nm']) if 'feedback_torque_nm' in feedback else [None]*8
    sources = mode - 16 if mode >= 16 else ((15 if extended else 3), 1, 2)[mode]
    values['target_rad'] = numbers(feedback.get('applied_target'))
    values['actual_rad'] = numbers(feedback.get('position'))
    values['target_rad'][7], values['actual_rad'][7] = [
        value if type(value) in (int, float) and math.isfinite(value) else None
        for value in (feedback.get('grip_drive_target_rad'), feedback.get('grip_drive_rad'))
    ]
    mask = feedback.get('motion_feedback_mask', 0)
    for joint in range(8):
        if not mask & (1 << joint):
            values['actual_rad'][joint] = values['measured_nm'][joint] = None
        if not torque.get('valid_mask', 0) & (1 << joint):
            values['target_rad'][joint] = None
    return dict(values, time=stamp, mode=mode, sources=sources, selectable=extended, enabled=bool(feedback.get('flags', 0) & 1),
                session=feedback.get('session'), request_id=feedback.get('request_id'),
                accepted=bool(feedback.get('flags', 0) & 32), rejection=feedback.get('bridge_rejection'))


class Observer:
    def __init__(self):
        self.socket = None
        self.reader = None
        self.close('运行工程后连接泰山派')

    def close(self, message):
        if self.reader:
            self.reader.set()
            self.reader = None
        if self.socket is not None:
            self.socket.close()
        self.socket = None
        self.rx, self.tx = bytearray(), bytearray()
        self.connecting = False
        self.started = self.heartbeat_at = self.last_receive = 0.0
        self.request_id = 0
        self.pending = self.sample = None
        self.usb_live = False
        self.message = message

    def connect(self, host, port):
        self.close('正在连接泰山派')
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.socket.setblocking(False)
        self.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        error = self.socket.connect_ex((host, port))
        if error not in (0, errno.EINPROGRESS, errno.EWOULDBLOCK, errno.EALREADY, 10035, 10036):
            self.close(f'TCP 连接失败（{error}）')
            raise ValueError(self.message)
        self.connecting = True
        self.started = time.monotonic()

    def send(self, action, **arguments):
        if action != 'heartbeat':
            self.request_id += 1
        packet = dict(arguments, v=1, id=self.request_id, action=action)
        self.tx.extend(json.dumps(packet, allow_nan=False).encode('utf-8') + b'\n')
        if len(self.tx) > 16384:
            raise OSError('控制发送队列积压')

    def observe(self, host):
        """Monitor snapshots on HTTP without acquiring the motion owner's TCP lease."""
        self.close('正在只读观测')
        stop = threading.Event()
        mailbox = {}
        self.reader, self.mailbox = stop, mailbox

        def read():
            while not stop.is_set():
                try:
                    with urlopen(f'http://{host}:8080/api/arm', timeout=.45) as response:
                        packet = json.load(response)
                    sample = sample_from_feedback(packet.get('feedback') or {}) if packet.get('usb_feedback_live') else None
                    mailbox['latest'] = (time.monotonic(), sample, '只读观测' if sample else '等待新鲜 H7 遥测')
                except (OSError, ValueError, TypeError) as error:
                    mailbox['latest'] = (time.monotonic(), None, str(error))
                stop.wait(.05)
        threading.Thread(target=read, name='H7 torque monitor', daemon=True).start()

    def update(self):
        if self.reader:
            result = self.mailbox.get('latest')
            if result:
                stamp, sample, message = result
                self.sample = sample if time.monotonic()-stamp < .5 else None
                self.usb_live = self.sample is not None
                self.message = message if self.sample is not None else '等待新鲜 H7 遥测'
            return
        if self.socket is None:
            return
        now = time.monotonic()
        if self.connecting:
            if now - self.started > 2.0:
                raise OSError('TCP 连接超时')
            _, writable, failed = select.select([], [self.socket], [self.socket], 0)
            if not writable and not failed:
                return
            error = self.socket.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
            if error:
                raise OSError(error, 'TCP 连接失败')
            self.connecting = False
            self.last_receive = now
            self.message = '已连接，等待 H7 力矩遥测'
            self.send('stop', feedback_stream='compact')
        if now - self.heartbeat_at >= 0.05:
            self.send('heartbeat')
            self.heartbeat_at = now
        if self.tx:
            try:
                sent = self.socket.send(self.tx)
                del self.tx[:sent]
            except BlockingIOError:
                pass
        try:
            payload = self.socket.recv(65536)
            if not payload:
                raise OSError('泰山派已断开，试验租约已撤销')
            self.rx.extend(payload)
            self.last_receive = now
        except BlockingIOError:
            pass
        if len(self.rx) > 262144 or now - self.last_receive > 0.5:
            raise OSError('泰山派反馈超时或接收积压')
        while b'\n' in self.rx:
            line, _, remainder = self.rx.partition(b'\n')
            self.rx = bytearray(remainder)
            self.receive(json.loads(line))
        if self.pending and now - self.pending[2] > 1.0:
            self.message = '切换未确认，保留面板上的 H7 实际模式'
            self.pending = None

    def receive(self, packet):
        if packet.get('v') != 1:
            raise ValueError('泰山派消息版本不匹配')
        if packet.get('kind') == 'status':
            self.usb_live = bool(packet.get('usb_feedback_live'))
            if not self.usb_live:
                self.sample = None
                self.message = packet.get('owner', '等待 USB 反馈')
            return
        if packet.get('kind') != 'sample':
            return
        feedback = packet.get('feedback') or {}
        if self.pending and feedback.get('request_id') == self.pending[0] and feedback.get('bridge_rejection'):
            self.message = feedback['bridge_rejection']
            self.pending = None
        sample = sample_from_feedback(feedback)
        if sample is None:
            self.sample = None
            if self.usb_live:
                self.message = '等待支持力矩观测的 H7 固件及泰山派桥接服务'
            return
        first = self.sample is None
        self.sample = sample
        if self.pending and sample['request_id'] == self.pending[0]:
            if sample['accepted'] and sample['mode'] == self.pending[1]:
                self.message = 'H7 已确认切换'
                self.pending = None
            elif not sample['accepted']:
                self.message = 'H7 拒绝切换，请检查使能和关节反馈'
                self.pending = None
        elif first and not self.pending:
            self.message = '正在接收 H7 实时数据'

    def status(self):
        return {'passive': self.reader is not None, 'connected': self.reader is not None or (self.socket is not None and not self.connecting),
                'connecting': self.connecting, 'usb_live': self.usb_live, 'sample': self.sample,
                'pending': self.pending[1] if self.pending else None, 'message': self.message}


observer = Observer()


def on_start(service):
    observer.close('请选择只读观测或试验控制')


def on_pause(service):
    observer.close('已暂停，试验租约已撤销')


def on_stop(service):
    observer.close('已停止，试验租约已撤销')


def process(inputs, state):
    try:
        observer.update()
    except (OSError, ValueError, TypeError) as error:
        observer.close(str(error))
    state.update(observer.status())
    outputs = {'status': observer.status()}
    sample = observer.sample
    if sample is not None:
        identity = [sample['session'], sample['time']]
        if state.get('published') != identity:
            state['published'] = identity
            values = {f'{axis}.{field}': value for field in CHANNELS
                      for axis, value in zip(AXES, sample[field]) if value is not None}
            values['mode'] = sample['mode']
            outputs['samples'] = {'time': sample['time'], 'values': values}
    return outputs


def action_connect(inputs, state):
    args = inputs['args']
    host = str(ipaddress.IPv4Address(args['host'].strip()))
    port = args['port']
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError('请输入有效的泰山派端口')
    observer.connect(host, port)
    state.update(observer.status())
    return {'result': {'connecting': True}}


def action_disconnect(inputs, state):
    observer.close('连接已断开，试验租约已撤销')
    state.update(observer.status())
    return {'result': {'connected': False}}


def action_set_mode(inputs, state):
    args = inputs['args']
    mode = args['mode']
    if type(mode) is not int or mode not in (0, 1, 2):
        raise ValueError('无效的力矩模式')
    if not observer.socket or not observer.usb_live or not observer.sample or not observer.sample['enabled']:
        raise ValueError('需有新鲜 H7 样本且 SW2 已使能')
    if observer.pending:
        raise ValueError('上一条切换指令正在等待 H7 确认')
    if mode == 2 and args['supported'] is not True:
        raise ValueError('仅重补不保持位置，请先确认机械臂已获得支撑')
    observer.send('torque_mode', mode=mode)
    observer.pending = (observer.request_id, mode, time.monotonic())
    observer.message = '切换请求已发送，等待 H7 确认'
    state.update(observer.status())
    return {'result': {'requested_mode': mode, 'id': observer.request_id}}

def action_observe(inputs, state):
    """Use the Pi HTTP observer alongside an active ROS planner."""
    observer.observe(str(ipaddress.IPv4Address(inputs['args']['host'].strip())))
    state.update(observer.status())
    return {'result': {'observing': True}}


def action_set_sources(inputs, state):
    """Request the exact source mask; only the matching H7 acknowledgement changes actual state."""
    args = inputs['args']
    mask = args.get('mask')
    issue = None
    if type(mask) is not int or not 0 <= mask <= 15:
        issue = '输出组合无效'
    elif not observer.socket or not observer.usb_live or not observer.sample or not observer.sample['enabled']:
        issue = '需要试验控制连接、新鲜反馈及 H7 使能'
    elif not observer.sample['selectable']:
        issue = 'H7 或桥接版本尚未支持独立输出选择'
    elif observer.pending:
        issue = '上一条选择正在等待 H7 确认'
    elif not (mask & 1) and args.get('supported') is not True:
        issue = '请先确认机械臂已有支撑'
    if issue:
        observer.message = issue
    else:
        mode = 16 + mask
        observer.send('torque_mode', mode=mode)
        observer.pending = (observer.request_id, mode, time.monotonic())
        observer.message = '已提交输出组合，等待 H7 回执'
    state.update(observer.status())
    return {'result': {'submitted': issue is None}}
