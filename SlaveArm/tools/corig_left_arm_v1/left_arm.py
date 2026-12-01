"""CoRig left-arm client: current status and every historical sample use separate paths.

A lifecycle-owned background producer performs TCP IO and publishes each sample
through the native service interface. The 50ms source tick only refreshes UI state.
"""
import copy
import errno
import ipaddress
import json
import math
import select
import socket
import threading
import time
from collections import deque

_socket = None
_connecting = False
_connect_at = 0.0
_last_feedback = 0.0
_last_heartbeat = 0.0
_tx = bytearray()
_rx = bytearray()
_connection_token = 0
_lock = threading.RLock()
_current = {'connected': False, 'connecting': False, 'feedback': None, 'transport': None,
            'message': '未连接；先运行工程，再连接泰山派'}
_samples = deque()
_worker_generation = 0
_engine_time = 0.0
_last_identity = None
_last_device_time = None
_last_plot_time = 0.0
_plot_offset = 0.0
_last_sample_arrival = 0.0
_interrupted = False


def _disconnect(state, reason):
    """Revoke native resources, pending commands and queued samples on pause/reset/loss."""
    global _socket, _connecting, _interrupted
    if _socket is not None:
        _socket.close()
        _interrupted = True
    _socket = None
    _connecting = False
    _tx.clear(); _rx.clear(); _samples.clear()
    state.update(connected=False, connecting=False, feedback=None, transport=None, message=reason)
    state.pop('connection_token', None)


def _queue(message):
    """Keep command buffering bounded; old user goals never accumulate behind a blocked socket."""
    encoded = json.dumps(message, allow_nan=False, separators=(',', ':')).encode() + b'\n'
    if len(_tx) + len(encoded) > 4096:
        raise ValueError('发送阻塞，请断开后重新连接')
    _tx.extend(encoded)


def _request(state, action, arguments=None):
    """One id per explicit user action; transport heartbeats retain the current id."""
    if _socket is None or _connecting:
        raise ValueError('请先运行工程并连接泰山派')
    request_id = int(state.get('request_id', 0)) + 1
    if request_id > 0xffffffff:
        raise ValueError('动作编号已满，请断开并重置工程')
    _queue(dict(arguments or {}, v=1, id=request_id, action=action))
    state.update(request_id=request_id, message='请求已排队；等待ROS接受和H7真实反馈', requested_action=action)


def _poll(state):
    """Nonblocking IO; status may replace status, historical samples are individually retained."""
    global _socket, _connecting, _last_feedback, _last_heartbeat
    now = time.monotonic()
    if _socket is None:
        return
    try:
        if _connecting:
            _, writable, errors = select.select([], [_socket], [_socket], 0)
            if errors or now - _connect_at > 2.0:
                raise OSError('TCP连接超时')
            if not writable:
                return
            error = _socket.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
            if error:
                raise OSError(error, 'TCP连接失败')
            _connecting = False
            _last_feedback = now
            state.update(connected=True, connecting=False)
            _request(state, 'stop')
        if now - _last_heartbeat >= 0.05 and state.get('request_id'):
            _queue({'v': 1, 'id': state['request_id'], 'action': 'heartbeat'})
            _last_heartbeat = now
        if _tx:
            try:
                sent = _socket.send(_tx); del _tx[:sent]
            except BlockingIOError:
                pass
        try:
            data = _socket.recv(65536)
        except BlockingIOError:
            data = None
        if data == b'':
            raise OSError('泰山派连接已关闭')
        if data:
            _rx.extend(data)
            if len(_rx) > 1048576:
                raise ValueError('反馈流缓存已满，记录流中断')
            for _ in range(128):
                marker = _rx.find(b'\n')
                if marker < 0:
                    break
                line = bytes(_rx[:marker]); del _rx[:marker + 1]
                packet = json.loads(line)
                if packet.get('v') != 1 or packet.get('kind') not in ('status', 'sample'):
                    raise ValueError('上位机消息格式不匹配')
                _last_feedback = now
                if packet['kind'] == 'status':
                    state['transport'] = packet
                    state['feedback'] = packet.get('feedback') if packet.get('usb_feedback_live') else None
                    state['message'] = packet.get('owner', '等待设备反馈')
                else:
                    feedback = packet.get('feedback')
                    if not isinstance(feedback, dict):
                        raise ValueError('历史样本格式无效')
                    if len(_samples) >= 1024:
                        raise ValueError('历史样本发布阻塞，记录流中断')
                    if feedback.get('faults'):
                        state['last_h7_fault'] = feedback['faults'][-1]
                    _samples.append(feedback)
        if now - _last_feedback > 1.0:
            raise OSError('泰山派反馈超时')
    except (OSError, ValueError, TypeError, UnicodeError) as error:
        _disconnect(state, str(error))


def _sample_output(feedback):
    """Keep H7 sample spacing and raw timestamps; identify reconnect/reset gaps explicitly."""
    global _last_identity, _last_device_time, _last_plot_time, _plot_offset, _last_sample_arrival, _interrupted
    identity = (feedback.get('session'), feedback.get('time_ms'))
    if identity == _last_identity:
        return None
    stamp = feedback.get('sample_time_s')
    if type(stamp) not in (int, float) or not math.isfinite(stamp):
        raise ValueError('历史样本缺少有效采样时间')
    now = time.monotonic()
    gap = _interrupted or (_last_identity is not None and identity[0] != _last_identity[0])
    if _last_device_time is None:
        _plot_offset = _engine_time - stamp
    elif gap and stamp + _plot_offset <= _last_plot_time:
        _plot_offset = _last_plot_time + max(0.001, now-_last_sample_arrival) - stamp
    elif not gap and stamp < _last_device_time:
        raise ValueError('历史样本时间倒退')
    channels = {}
    names = ('yaw', 'pitch1', 'roll1', 'pitch2', 'roll2', 'pitch3', 'roll3', 'grip')
    for field in ('position', 'applied_target'):
        for name, value in zip(names, feedback.get(field, [])):
            if type(value) in (int, float) and math.isfinite(value):
                channels[name+'.'+field] = value
    for field in ('grip_drive_rad', 'closed_coordinate_rad', 'grip_drive_target_rad',
                  # 临时归零诊断：定位接触判定故障后移除。
                  'home_closing_torque_nm', 'home_relative_speed_rad_s', 'home_contact_elapsed_ms', 'home_contact_flags',
                  'phase', 'motor_fault_mask', 'flags', 'valid_mask',
                  'h7_request_id', 'time_ms', 'session'):
        value = feedback.get(field)
        if type(value) in (int, float) and math.isfinite(value):
            channels[field] = value
    for field in ('motor_link',):
        for name, value in zip(names, feedback.get(field, [])):
            if type(value) in (int, float) and math.isfinite(value):
                channels[name+'.'+field] = value
    channels['stream_gap'] = 1 if gap else 0
    channels['sample_fresh'] = 1 if feedback.get('sample_fresh') else 0
    remote = feedback.get('remote') or {}
    for field in ('source', 'generation', 'physical_live', 'web_live', 'rearm_required'):
        value = remote.get(field)
        if isinstance(value, (int, float)) and math.isfinite(value):
            channels['remote.'+field] = int(value) if type(value) is bool else value
    _last_identity = identity
    _last_device_time = stamp
    _last_plot_time = stamp + _plot_offset
    _last_sample_arrival = now
    _interrupted = False
    return {'time': _last_plot_time, 'values': channels}


def _run(context, generation):
    """Use the host's owned producer lifecycle; every sample is a separate native output event."""
    try:
        while not context.cancelled():
            context.checkpoint()
            with _lock:
                if generation != _worker_generation:
                    return
                _poll(_current)
                connection = _connection_token
                batch = [_samples.popleft() for _ in range(min(128, len(_samples)))]
            for feedback in batch:
                context.checkpoint()
                with _lock:
                    if generation != _worker_generation or connection != _connection_token or _socket is None:
                        break
                    try:
                        output = _sample_output(feedback)
                    except (ValueError, TypeError, KeyError) as error:
                        _disconnect(_current, '历史数据格式错误：'+str(error))
                        break
                if output is not None:
                    context.publish({'samples': output})
            context.sleep(0.005)
    finally:
        with _lock:
            if generation == _worker_generation:
                _disconnect(_current, '后台连接已停止')


def on_start(service):
    """Prepare one producer per runtime generation; importing the plugin never opens a device."""
    global _worker_generation, _last_identity, _last_device_time, _last_plot_time, _plot_offset, _engine_time, _interrupted
    with _lock:
        _disconnect(_current, '未连接；先运行工程，再连接泰山派')
        _worker_generation += 1
        _last_identity = _last_device_time = None
        _last_plot_time = _plot_offset = _engine_time = 0.0
        _interrupted = False
        generation = _worker_generation
    service.background(_run, generation, name='Pi ordered feedback')


def on_pause(service):
    """Pause revokes old motion/network state; resume waits for a new explicit connection."""
    with _lock:
        _disconnect(_current, '工程已暂停，请恢复后重新连接并提交新指令')


def on_stop(service):
    """Cancel the current producer generation and close its socket without touching a later run."""
    global _worker_generation
    with _lock:
        _worker_generation += 1
        _disconnect(_current, '工程已停止')


def process(inputs, state):
    """UI refresh only; acquisition/recording is independent of this source interval."""
    global _engine_time
    with _lock:
        _engine_time = inputs.get('__context__', {}).get('time', 0.0)
        if _socket is not None and state.get('connection_token') != _connection_token:
            _disconnect(_current, '工程状态已重置，请重新连接')
        state.clear(); state.update(copy.deepcopy(_current))
        return {'status': copy.deepcopy(_current)}


def action_connect(inputs, state):
    """Connect only to the operator-selected IPv4; no implicit reconnection or queued goal replay."""
    global _socket, _connecting, _connect_at, _connection_token
    arguments = inputs.get('args', {})
    host = str(arguments.get('host', '')).strip()
    address = ipaddress.ip_address(host)
    port = arguments.get('port', 18791)
    if address.version != 4 or type(port) is not int or not 1 <= port <= 65535:
        raise ValueError('请填写泰山派IPv4地址和有效TCP端口')
    with _lock:
        _disconnect(_current, '正在连接')
        _socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        _socket.setblocking(False); _socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        error = _socket.connect_ex((host, port))
        if error not in (0, errno.EINPROGRESS, errno.EWOULDBLOCK, errno.EALREADY, 10035, 10036):
            _disconnect(_current, 'TCP连接失败：'+str(error)); raise ValueError(_current['message'])
        _connecting = True; _connect_at = time.monotonic(); _connection_token += 1
        _current.update(connecting=True, host=host, port=port, connection_token=_connection_token)
        state.update(copy.deepcopy(_current))
        return {'result': {'connecting': True}, 'outputs': {'status': copy.deepcopy(_current)}}


def action_disconnect(inputs, state):
    """Explicit disconnection revokes the network lease and discards unsent operations."""
    with _lock:
        _disconnect(_current, '已断开；泰山派取消旧运动，H7独立超时保护')
        state.update(copy.deepcopy(_current))
        return {'result': {'connected': False}, 'outputs': {'status': copy.deepcopy(_current)}}


def action_command(inputs, state):
    """Left motor targets and center gripper operations remain distinct on the wire."""
    supplied = dict(inputs.get('args', {}))
    action = supplied.get('action')
    if action not in ('axis_target', 'coupled_roll', 'opening', 'stop', 'jog',
                      'capture_closed', 'set_zero', 'home'):
        raise ValueError('请选择左侧单电机发送，或中间夹爪测试动作')
    arguments = {}
    if action in ('axis_target', 'set_zero'):
        joint = supplied.get('joint')
        if type(joint) is not int or not 0 <= joint < 8:
            raise ValueError('请选择一个电机')
        if action == 'set_zero':
            arguments['mask'] = 1 << joint
        else:
            arguments['joint'] = joint
    if action in ('axis_target', 'coupled_roll', 'opening', 'jog'):
        key = 'opening' if action == 'opening' else 'value'
        value = supplied.get(key)
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError('目标必须是有限数值')
        if action == 'opening' and not 0 <= value <= 1:
            raise ValueError('Opening必须在0～1之间')
        if action == 'jog' and not 0 < abs(value) <= 8.6:
            raise ValueError('点动行程须非零且不超过8.6rad')
        arguments[key] = value
    if action == 'home':
        names = ('home_speed_rad_s', 'home_acceleration_rad_s2', 'grip_torque_limit_nm',
                 'contact_torque_nm', 'contact_speed_rad_s', 'home_max_travel_rad',
                 'level_speed_rad_s', 'contact_duration_ms', 'home_timeout_ms')
        home = {name: supplied.get(name) for name in names}
        for name in names[:7]:
            value = home[name]
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError('请填写完整、有限且大于零的归零参数')
        if home['grip_torque_limit_nm'] > 5.5 or home['contact_torque_nm'] > home['grip_torque_limit_nm']:
            raise ValueError('夹持力矩差须不超过5.5 N·m，接触阈值须不超过它')
        if home['home_max_travel_rad'] > 8.384:
            raise ValueError('归零最大行程须不超过实测行程8.384 rad')
        for name in names[7:]:
            value = home[name]
            if type(value) is not int or not 1 <= value <= 0xffffffff:
                raise ValueError('持续时间和超时须为正整数毫秒')
        if home['home_timeout_ms'] <= home['contact_duration_ms']:
            raise ValueError('归零总超时须大于接触持续时间')
        arguments['home_parameters'] = home
    with _lock:
        _request(_current, action, arguments)
        if action == 'set_zero':
            _current['message'] = '标零已排队一次；请核对真实反馈，无专用执行应答'
        state.update(copy.deepcopy(_current))
    return {'result': {'request_id': state['request_id'], 'stage': 'queued'},
            'outputs': {'status': dict(state)}}



def action_read_status(inputs, state):
    """Read the live producer's state; no socket or operation is created by this action."""
    with _lock:
        return {'result': copy.deepcopy(_current), 'outputs': {}}
