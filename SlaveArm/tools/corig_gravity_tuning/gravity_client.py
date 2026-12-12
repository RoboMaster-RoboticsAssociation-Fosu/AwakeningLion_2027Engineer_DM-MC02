"""CoRig single-arm gravity client: current status and every historical sample use separate paths.

A lifecycle-owned background producer performs TCP IO and publishes each sample
through the native service interface. The 50ms source tick only refreshes UI state.
"""
import copy
import errno
import ipaddress
import os
import json
import math
import select
import socket
import subprocess
import sys
from pathlib import Path
import threading
import time
from collections import deque

try:
    from .h7_history import append_sample  # Standalone embedded plugin.
except ImportError:
    from h7_history import append_sample  # Source checkout, shared tools directory.

_socket = None
_connecting = False
_connected_via_ros = False
_last_fresh_feedback = 0.0
_connect_at = 0.0
_last_feedback = 0.0
_last_heartbeat = 0.0
_tx = bytearray()
_rx = bytearray()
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
_ros_process = None
_ros_endpoint = None
_ros_relay = None
_connection_target = None
_next_connection_attempt = 0.0
_ROS_TCP_PORT = 18792
_experiment = None
_experiment_generation = 0


def _disconnect(state, reason, *, recoverable=False):
    """Revoke native resources, pending commands and queued samples on pause/reset/loss."""
    global _socket, _connecting, _interrupted
    if _socket is not None:
        _socket.close()
        _interrupted = True
    _socket = None
    _connecting = False
    _tx.clear(); _rx.clear(); _samples.clear()
    state.update(connected=False, connecting=False, feedback=None, transport=None, message=reason)
    if recoverable and state.get('sampling', {}).get('phase') == 'running':
        _abort_sampling(reason, recoverable=True)
    elif state.get('sampling', {}).get('phase') in ('positioning', 'planning', 'ready', 'running', 'homing', 'fitting', 'suspended'):
        if recoverable and state['sampling']['phase'] == 'suspended':
            return
        _cancel_sampling(reason)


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
    state.update(request_id=request_id, message='请求已排队；等待 H7 反馈', requested_action=action)


def _poll(state):
    """Nonblocking IO; status may replace status, historical samples are individually retained."""
    global _socket, _connecting, _last_feedback, _last_heartbeat, _last_fresh_feedback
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
            _last_feedback = _last_fresh_feedback = now
            state.update(connected=True, connecting=False)
            _request(state, 'stop', {'feedback_stream': 'compact'})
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
            raise OSError('CoRig 与本机 ROS 适配器的连接已关闭' if _connected_via_ros else '泰山派 TCP 连接已关闭')
        if data:
            _rx.extend(data)
            if len(_rx) > 1048576:
                raise ValueError('反馈流缓存已满，记录流中断')
        # Drain complete messages already buffered even if recv() would block.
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
                if not packet.get('usb_feedback_live'):
                    state['feedback'] = None
                elif not packet.get('feedback_in_samples'):
                    state['feedback'] = packet.get('feedback')
                state['message'] = packet.get('owner', '等待设备反馈')
                if packet.get('pi_connected') is False and state.get('sampling', {}).get('phase') in (
                        'positioning', 'planning', 'ready', 'running', 'homing'):
                    _abort_sampling(state['message'], recoverable=True)
            else:
                feedback = packet.get('feedback')
                if not isinstance(feedback, dict):
                    raise ValueError('历史样本格式无效')
                if (state.get('transport') or {}).get('feedback_in_samples') and (
                        state['transport'].get('usb_feedback_live') and feedback.get('sample_fresh')):
                    state['feedback'] = feedback
                append_sample(_samples, feedback)
        if now - _last_feedback > 1.0:
            raise OSError('本机 ROS 适配器状态超时' if _connected_via_ros else '泰山派 TCP 状态超时')
    except (OSError, ValueError, TypeError, UnicodeError) as error:
        layer = 'CoRig ↔ ROS 适配器' if _connected_via_ros else 'CoRig ↔ 泰山派'
        _disconnect(state, f'{layer}：{error}', recoverable=True)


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
    reconnect = _interrupted or (_last_identity is not None and identity[0] != _last_identity[0])
    gap = feedback.get('history_gap', False) or reconnect or (_last_device_time is not None and stamp - _last_device_time > .06)
    if _last_device_time is None:
        _plot_offset = _engine_time - stamp
    elif reconnect and stamp + _plot_offset <= _last_plot_time:
        _plot_offset = _last_plot_time + max(0.001, now-_last_sample_arrival) - stamp
    elif not reconnect and stamp < _last_device_time:
        raise ValueError(f'H7 设备时钟倒退（{_last_device_time:.3f} → {stamp:.3f} s）')
    channels = {}
    names = ('yaw', 'pitch1', 'roll1', 'pitch2', 'roll2', 'pitch3', 'roll3', 'grip')
    for field in ('position', 'applied_target', 'velocity_rad_s', 'feedback_torque_nm'):
        for name, value in zip(names, feedback.get(field, [])):
            if type(value) in (int, float) and math.isfinite(value):
                channels[name+'.'+field] = value
    for field in ('grip_drive_rad', 'closed_coordinate_rad', 'grip_drive_target_rad',
                  # 临时归零诊断：定位接触判定故障后移除。
                  'home_closing_torque_nm', 'home_relative_speed_rad_s', 'home_contact_elapsed_ms', 'home_contact_flags',
                  'phase', 'motor_fault_mask', 'flags', 'valid_mask', 'motion_feedback_mask', 'diagnostics_version',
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


def _poll_feedback(generation, stopped, output_queue):
    """Service the motion connection independently of native sample publication."""
    global _last_fresh_feedback, _next_connection_attempt
    while not stopped.is_set():
        with _lock:
            if generation != _worker_generation:
                return
            _poll(_current)
            now = time.monotonic()
            if _socket is None and _connection_target is not None and now >= _next_connection_attempt:
                host, port, via_ros = _connection_target
                if not via_ros or (_ros_process is not None and _ros_process.poll() is None):
                    _next_connection_attempt = now + 1.0
                    _connect_to(_current, host, port, via_ros)
            batch = [_samples.popleft() for _ in range(min(128, len(_samples)))]
            connection = _socket
        for feedback in batch:
            with _lock:
                if generation != _worker_generation:
                    return
                if _socket is not connection:
                    break
                try:
                    output = _sample_output(feedback)
                    if output is None:
                        continue
                    if feedback.get('sample_fresh') is True:
                        _last_fresh_feedback = now
                    if _experiment is not None and _experiment.active is not None:
                        _sample_experiment(feedback)
                except (ValueError, TypeError, KeyError) as error:
                    _disconnect(_current, '历史数据格式错误：' + str(error))
                    break
                if len(output_queue) == output_queue.maxlen:
                    output_queue.popleft()
                    output_queue[0]['values']['stream_gap'] = 1
                output_queue.append(output)
        with _lock:
            if generation != _worker_generation:
                return
            if _experiment is not None and _experiment.active is not None:
                motion = (_current.get('transport') or {}).get('ros_motion') or {}
                if motion.get('id') == _experiment.request_id and motion.get('phase') == 'failed':
                    _abort_sampling(motion.get('message') or 'ROS 轨迹已中止', recoverable=True)
                elif now - _last_fresh_feedback > .5:
                    _abort_sampling('泰山派未收到连续的新鲜 H7 反馈（500 ms）', recoverable=True)
                elif _experiment.deadline is not None and now >= _experiment.deadline:
                    _abort_sampling('等待 ROS 执行或 H7 停稳超时', recoverable=True)
        stopped.wait(.005)


def _run(context, generation):
    """Publish ordered samples through the host, without blocking the transport heartbeat."""
    stopped = threading.Event()
    output_queue = deque(maxlen=1024)
    poller = threading.Thread(target=_poll_feedback, args=(generation, stopped, output_queue), daemon=True)
    poller.start()
    try:
        while not context.cancelled():
            context.checkpoint()
            with _lock:
                if generation != _worker_generation:
                    return
                output = output_queue.popleft() if output_queue else None
            if output is not None:
                context.publish({'samples': output})
            context.sleep(.002 if output is not None else .005)
    finally:
        stopped.set()
        with _lock:
            if generation == _worker_generation:
                _disconnect(_current, '后台连接已停止')


def on_start(service):
    """Prepare one producer per runtime generation; importing the plugin never opens a device."""
    global _worker_generation, _last_identity, _last_device_time, _last_plot_time, _plot_offset, _engine_time, _interrupted
    global _connection_target
    with _lock:
        _connection_target = None
        _disconnect(_current, '未连接；先运行工程，再连接泰山派')
        _worker_generation += 1
        _last_identity = _last_device_time = None
        _last_plot_time = _plot_offset = _engine_time = 0.0
        _interrupted = False
        generation = _worker_generation
    service.background(_run, generation, name='Pi ordered feedback')


def on_pause(service):
    """Pause revokes old motion/network state; resume waits for a new explicit connection."""
    global _connection_target
    with _lock:
        _connection_target = None
        _disconnect(_current, '工程已暂停，请恢复后重新连接并提交新指令')


def _close_owned_ros():
    """Close the Pi relay and let the launcher shut down its own ROS children."""
    global _ros_endpoint, _ros_relay
    if _ros_relay is not None:
        _ros_relay.close()
        _ros_relay = None
    if _ros_process is not None and _ros_process.stdin is not None and not _ros_process.stdin.closed:
        _ros_process.stdin.close()
    _ros_endpoint = None


def on_stop(service):
    """Stop the producer and any ROS launch started by this runtime generation."""
    global _worker_generation, _connection_target
    with _lock:
        _worker_generation += 1
        _connection_target = None
        _disconnect(_current, '工程已停止')
        _close_owned_ros()


def process(inputs, state):
    """UI refresh only; acquisition/recording is independent of this source interval."""
    global _engine_time
    with _lock:
        _engine_time = inputs.get('__context__', {}).get('time', 0.0)
        _current['reconnecting'] = bool(_socket is None and _connection_target is not None and
            (not _connection_target[2] or (_ros_process is not None and _ros_process.poll() is None)))
        snapshot = copy.deepcopy(_current)
    state.clear()
    state.update(snapshot)
    return {'status': snapshot}


def _connect_to(state, host, port, via_ros):
    """Reconnect to the selected transport without falling back to a different owner."""
    global _socket, _connecting, _connect_at, _connected_via_ros
    reason = '正在连接本机 ROS 适配器' if via_ros else '正在连接泰山派'
    _disconnect(state, reason, recoverable=True)
    _connected_via_ros = via_ros
    endpoint = ('127.0.0.1', _ROS_TCP_PORT) if via_ros else (host, port)
    _socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    _socket.setblocking(False)
    _socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    error = _socket.connect_ex(endpoint)
    if error not in (0, errno.EINPROGRESS, errno.EWOULDBLOCK, errno.EALREADY, 10035, 10036):
        _disconnect(state, 'TCP连接失败：' + str(error), recoverable=True)
        return
    _connecting = True
    _connect_at = time.monotonic()
    state.update(connecting=True, host=host, port=port)


def action_connect(inputs, state):
    """Keep the selected link connected. Every new connection starts with STOP."""
    global _connection_target, _next_connection_attempt
    arguments = inputs.get('args', {})
    host = str(arguments.get('host', '')).strip()
    address = ipaddress.ip_address(host)
    port = arguments.get('port', 18791)
    if address.version != 4 or type(port) is not int or not 1 <= port <= 65535:
        raise ValueError('请填写泰山派IPv4地址和有效TCP端口')
    with _lock:
        via_ros = _ros_endpoint == (host, port) and _ros_process is not None and _ros_process.poll() is None
        _connection_target = (host, port, via_ros)
        _next_connection_attempt = time.monotonic() + 1.0
        _connect_to(_current, host, port, via_ros)
        if _socket is None:
            raise ValueError(_current['message'])
        state.update(copy.deepcopy(_current))
        return {'result': {'connecting': True}, 'outputs': {'status': copy.deepcopy(_current)}}


def action_disconnect(inputs, state):
    """Explicit disconnection revokes the network lease and discards unsent operations."""
    global _connection_target
    with _lock:
        _connection_target = None
        _disconnect(_current, '已断开；泰山派取消旧运动，H7独立超时保护')
        state.update(copy.deepcopy(_current))
        return {'result': {'connected': False}, 'outputs': {'status': copy.deepcopy(_current)}}


def action_command(inputs, state):
    """Validate supervisory actions before sending them to the Pi."""
    supplied = dict(inputs.get('args', {}))
    action = supplied.get('action')
    if action == 'axis_target' and inputs.get('__config__', {}).get('allow_axis_targets') is False:
        raise ValueError('请使用 ROS/RViz 控制机械臂；本界面提供观测、标零和夹爪操作')
    if action not in ('axis_target', 'coupled_roll', 'opening', 'stop', 'jog',
                      'capture_closed', 'set_zero', 'home'):
        raise ValueError('请选择标零、夹爪或停止动作')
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
    with _lock:
        phase = _current.get('sampling', {}).get('phase')
        if phase in ('positioning', 'running', 'homing') and action != 'stop':
            raise ValueError('机械臂正在自动运行；先停止再使用标零或夹爪')
        if phase in ('positioning', 'planning', 'ready', 'running', 'homing', 'fitting', 'suspended'):
            _cancel_sampling('已取消旧计划')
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


def _relay_pi(listener, endpoint, process):
    """Use Windows TCP for the Pi while preserving the ROS connection and command lease."""
    with listener:
        while listener.fileno() != -1 and process.poll() is None:
            try:
                ros_socket, _ = listener.accept()
            except TimeoutError:
                continue
            except OSError:
                return
            with ros_socket:
                try:
                    with socket.create_connection(endpoint, timeout=.30) as pi_socket:
                        for peer in (ros_socket, pi_socket):
                            peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                            peer.settimeout(.12)
                        destinations = {ros_socket: pi_socket, pi_socket: ros_socket}
                        while listener.fileno() != -1 and process.poll() is None:
                            readable, _, _ = select.select(tuple(destinations), [], [], .05)
                            for source in readable:
                                data = source.recv(16384)
                                if not data or listener.fileno() == -1:
                                    raise ConnectionError('Pi relay connection closed')
                                destinations[source].sendall(data)
                except OSError:
                    # Close both legs together. The ROS adapter must reconnect and send STOP.
                    continue


def action_launch_ros(inputs, state):
    """Launch the same single-arm planner/RViz with the H7 transport adapter."""
    global _ros_process, _ros_endpoint, _ros_relay, _connection_target, _next_connection_attempt
    from .gravity_sampling import WORKSPACE
    arguments = inputs.get('args', {})
    host = str(ipaddress.IPv4Address(arguments.get('host')))
    port = arguments.get('port', 18791)
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError('请输入有效的泰山派 TCP 端口')
    with _lock:
        if _ros_process is not None and _ros_process.poll() is None:
            if _ros_endpoint is None:
                raise ValueError('上一次 ROS 启动正在关闭，请稍候重试')
            if _ros_endpoint != (host, port):
                raise ValueError('请先关闭当前的实机 RViz，再切换泰山派地址')
            return {'result': {'running': True, 'pid': _ros_process.pid}}
        if _current.get('sampling', {}).get('phase') in ('positioning', 'homing', 'running'):
            raise ValueError('请先结束正在执行的动作')
        reconnect = _connection_target is not None and _connection_target[:2] == (host, port)
        adapter = Path(__file__).resolve().parent / 'ros_adapter'
        launcher = str(adapter / 'start_h7_control.sh')
        options = dict(stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        command = []
        relay = process = None
        launch_endpoint = ['host:=' + host, f'pi_tcp_port:={port}']
        try:
            if os.name == 'nt':
                command = ['wsl.exe', '-d', 'Ubuntu-24.04-E', '--cd', str(adapter), '--']
                options['creationflags'] = subprocess.CREATE_NO_WINDOW
                launcher = './start_h7_control.sh'
                # The WSL mirrored Wi-Fi path can reset established Pi connections.
                # Keep WSL on loopback and open the real LAN socket from Windows.
                relay = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                relay.bind(('127.0.0.1', 0))
                relay.listen(1)
                relay.settimeout(.2)
                launch_endpoint = ['--windows-pi-relay', str(relay.getsockname()[1]), host, str(port)]
            command += ['bash', launcher, WORKSPACE, '--owner-stdin', *launch_endpoint,
                        f'local_tcp_port:={_ROS_TCP_PORT}']
            process = subprocess.Popen(command, **options)
            if relay is not None:
                threading.Thread(target=_relay_pi, args=(relay, (host, port), process),
                                 name='Pi TCP relay', daemon=True).start()
        except (OSError, RuntimeError):
            if relay is not None:
                relay.close()
            if process is not None:
                process.stdin.close()
            raise
        _ros_process = process
        _ros_relay = relay
        _ros_endpoint = (host, port)
        if reconnect:
            _disconnect(_current, '正在切换到 ROS 实机连接')
            _connection_target = (host, port, True)
            _next_connection_attempt = time.monotonic()
        return {'result': {'running': True, 'pid': _ros_process.pid}}


def action_fit_gravity(inputs, state):
    """Fit an operator-selected dataset using the same single-arm geometry as RViz."""
    from pathlib import Path
    from .gravity_identification import fit_dataset
    path = Path(str(inputs.get('args', {}).get('path', '')).strip().strip('"'))
    if not path.is_file():
        raise ValueError('请选择有效的双向停稳采样 JSON')
    from .gravity_sampling import arm_model
    try:
        result = fit_dataset(path, arm_model())
    except (ValueError, KeyError, TypeError, AttributeError, OSError, ImportError, ArithmeticError,
            subprocess.TimeoutExpired) as error:
        with _lock:
            _current.update(fit_report=None, fit_error=str(error))
            state.update(copy.deepcopy(_current))
        return {'result': {'ok': False, 'error': str(error)}, 'outputs': {'status': dict(state)}}
    with _lock:
        _current.update(fit_report=result, fit_error=None)
        state.update(copy.deepcopy(_current))
    return {'result': {'ok': True, 'fit': result}, 'outputs': {'status': dict(state)}}

def _cancel_sampling(message):
    """Invalidate all in-flight planning and fitting associated with the current run."""
    global _experiment, _experiment_generation
    _experiment_generation += 1
    _experiment = None
    _current['sampling'] = {'phase': 'cancelled', 'message': message}


def _abort_sampling(message, *, recoverable=False):
    """Stop motion and retain completed pairs only for an interrupted sampling run."""
    if recoverable and _experiment is not None and _current['sampling'].get('phase') == 'running':
        _experiment.suspend()
        _current['sampling'].update(phase='suspended', message=message + '。恢复后可继续采样',
                                    done=_experiment.completed, pose=None, direction=None)
    else:
        _cancel_sampling(message)
    if _socket is not None and not _connecting:
        try:
            _request(_current, 'stop')
        except ValueError:
            _disconnect(_current, '控制输出拥塞，已撤销连接', recoverable=recoverable)


def _sampling_request(action, payload):
    _request(_current, action, payload)
    return _current['request_id']


def _sample_experiment(feedback):
    """Dispatch each succeeding command only from the feedback owner."""
    global _experiment
    current = _experiment
    motion = (_current.get('transport') or {}).get('ros_motion') or {}
    if motion.get('id') == current.request_id and motion.get('phase') == 'failed':
        _abort_sampling(motion.get('message') or 'ROS 轨迹已中止', recoverable=True)
        return
    if (feedback.get('session') == current.session and feedback.get('sample_fresh') is True
            and feedback.get('flags', 0) & 1 == 0):
        _abort_sampling('H7 已撤销运动使能', recoverable=True)
        return
    try:
        done = current.observe(feedback, _sampling_request, time.monotonic(), _current.get('transport'))
    except (ValueError, TypeError, KeyError) as error:
        _abort_sampling(str(error), recoverable=feedback.get('session') == current.session)
        return
    _current['sampling'].update(done=current.completed, warning=current.warning)
    if current.active is not None:
        _, _, _, pose, direction = current.active
        _current['sampling'].update(pose=pose, direction=direction)
    if not done:
        return
    if current.setup:
        # The ROS completion marker has been matched to a fresh settled frame.
        # Plan the sampling routes at the attained pose and keep collection idle.
        state = _current['sampling']
        radius, count = state['radius'], state['poses']
        position = feedback['position']
        _experiment = None
        _current['sampling'] = {'phase': 'planning', 'message': '已到准备姿态，正在检查双向采样路线'}
        thread = threading.Thread(target=_prepare_experiment,
                                  args=(position[:7], position[7], current.session, radius, count,
                                        _experiment_generation), daemon=True)
        thread.start()
        return
    _sampling_request('stop', {})
    current.deadline = None
    if current.home:
        q = feedback['position']
        error = max(abs(angle) for angle in (*q[:6], math.remainder(q[6], math.tau)))
        _current['sampling'] = {'phase': 'completed',
                                'message': f'已在回零容差内停稳，最大关节偏差 {math.degrees(error):.1f}°'}
        return
    _current['sampling'].update(phase='fitting', message='已采齐双向停稳数据，正在辨识')
    thread = threading.Thread(target=_fit_experiment, args=(current, _experiment_generation), daemon=True)
    thread.start()


def _compute_sampling(operation, data, timeout):
    """Run model I/O and numerical fitting outside the plugin's request process."""
    options = {'creationflags': subprocess.CREATE_NO_WINDOW} if os.name == 'nt' else {}
    script = Path(__file__).resolve().parent / 'gravity_sampling.py'
    run = subprocess.run([sys.executable, '-B', str(script), operation], input=json.dumps(data),
                         capture_output=True, text=True, encoding='utf-8', timeout=timeout, **options)
    if run.returncode:
        raise ValueError((run.stderr or '采样计算失败').strip().splitlines()[-1])
    return json.loads(run.stdout)


def _fit_experiment(experiment, generation):
    try:
        result = _compute_sampling('fit', [experiment.pairs, experiment.model_xml,
                                           {}], 30)
    except Exception as error:
        with _lock:
            if generation == _experiment_generation:
                _cancel_sampling(f'辨识失败：{error}')
        return
    with _lock:
        if generation == _experiment_generation:
            _current.update(fit_report=result, fit_error=None)
            _current['sampling'].update(phase='completed', message='辨识完成，机械臂已停止保持')


def _preflight(*, home=False):
    """Read the same verified device state that the Pi applies to motion commands."""
    from .gravity_sampling import feedback_values
    feedback = _current.get('feedback') or {}
    transport = _current.get('transport') or {}
    if not _current.get('connected') or not transport.get('usb_feedback_live'):
        raise ValueError('先连接 Pi 并取得有效 H7 实测反馈')
    if transport.get('ros_planning') is not True:
        raise ValueError('请先在左下角启动 ROS 实机模式并连接')
    if not feedback.get('timed_reference'):
        raise ValueError('当前 H7 固件未启用带时间的七轴轨迹')
    if transport.get('ros_ready') is not True:
        raise ValueError('ROS 实机规划器未就绪或当前正在执行其他动作')
    q, _, opening = feedback_values(feedback, home=home)
    still = feedback.get('joints_still') is True
    if not still:
        raise ValueError('请等待机械臂停稳')
    return q, opening, feedback['session']


def _prepare_experiment(anchor, opening, session, radius, count, generation):
    """Check all routes in WSL while the network owner continues servicing heartbeats."""
    global _experiment
    from .gravity_sampling import SamplingRun, START_ERROR_RAD, OPENING_ERROR, SAMPLE_APPROACH_RAD, ROLL2_AXIS
    from .ros_adapter.h7_feedback_health import JOINT_NAMES, planning_angles
    try:
        anchor = planning_angles(anchor)
        program, rank, model_xml = _compute_sampling('prepare', [anchor, opening, radius, count], 60)
        experiment = SamplingRun(anchor, opening, session, program, model_xml=model_xml)
        # 报出实际安排了双向接近的轴，现场可确认 Roll 的覆盖范围。
        axes = {axis for _, _, axis, _, direction in experiment.steps if direction is not None}
        missing_rolls = '、'.join(JOINT_NAMES[axis] for axis in (2, 6) if axis not in axes)
        roll2_travel = next(abs(target[axis] - start[axis]) for start, target, axis, _, direction
                           in experiment.steps if axis == ROLL2_AXIS and direction is not None)
        message = f'已在准备姿态停稳，路线已通过碰撞检查。Roll2 双向接近各 {roll2_travel:g} rad'
        if missing_rolls:
            message += f'。{missing_rolls} 未排入 {SAMPLE_APPROACH_RAD:g} rad 双向采样路线'
        with _lock:
            if generation != _experiment_generation:
                return
            q, current_opening, current_session = _preflight()
            if current_session != session:
                raise ValueError('准备期间 H7 USB 会话发生变化')
            if abs(current_opening-opening) > OPENING_ERROR or max(abs(a-b) for a,b in zip(q,anchor)) > START_ERROR_RAD:
                experiment.warning = '准备期间实测角或开度变化，ROS 将从当前状态规划下一段'
                message += '。' + experiment.warning
            _experiment = experiment
            _current['sampling'] = {'phase':'ready', 'message': message,
                                    'poses': len(program), 'rank': rank, 'done':0}
    except Exception as error:
        with _lock:
            if generation == _experiment_generation:
                _cancel_sampling(str(error))


def _request_experiment(inputs, state, home):
    """Start one supervised move to model zero or the fixed sampling pose."""
    global _experiment, _experiment_generation
    from .gravity_sampling import SamplingRun
    arguments = inputs.get('args', {})
    if arguments.get('confirmed') is not True:
        raise ValueError('请核对机械臂的方向、零位和工作区，再确认')
    radius = arguments.get('radius', .20)
    count = arguments.get('poses', 8)
    if type(radius) not in (int, float) or not .08 <= radius <= .20 or type(count) is not int or not 6 <= count <= 16:
        raise ValueError('采样半径须为 0.08～0.20 rad，姿态数须为 6～16')
    with _lock:
        if _current.get('sampling', {}).get('phase') in ('positioning', 'running', 'homing'):
            raise ValueError('请先停止当前机械臂动作')
        try:
            anchor, opening, session = _preflight(home=home)
            experiment = SamplingRun(anchor, opening, session, [], home=home, setup=not home)
            experiment.begin(_sampling_request, time.monotonic())
        except (ValueError, KeyError, TypeError) as error:
            _cancel_sampling(str(error))
            state.update(copy.deepcopy(_current))
            return {'result': {'ok':False, 'error':str(error)}, 'outputs': {'status': dict(state)}}
        _experiment_generation += 1
        _experiment = experiment
        _current['sampling'] = ({'phase': 'homing', 'message': '正在回到机械臂模型零位'} if home else
                                {'phase': 'positioning', 'message': '正在移动到固定采样准备姿态',
                                 'radius': radius, 'poses': count})
        state.update(copy.deepcopy(_current))
        return {'result': {'ok':True}, 'outputs': {'status': dict(state)}}


def action_prepare_sampling(inputs, state):
    """Move to the fixed setup pose before checking paired sampling routes."""
    return _request_experiment(inputs, state, home=False)


def action_arm_home(inputs, state):
    """Check a bounded path and command the arm back to its model zero."""
    return _request_experiment(inputs, state, home=True)


def action_start_sampling(inputs, state):
    """Require a prepared route and a matching current snapshot before any waypoint."""
    from .gravity_sampling import START_ERROR_RAD, OPENING_ERROR
    if inputs.get('args', {}).get('confirmed') is not True:
        raise ValueError('请确认机械臂与工作区已核对')
    with _lock:
        if _experiment is None or _current.get('sampling', {}).get('phase') != 'ready':
            return {'result': {'ok': False, 'error': '请先完成自动采样准备'},
                    'outputs': {'status': copy.deepcopy(_current)}}
        try:
            q, opening, session = _preflight()
            if session != _experiment.session:
                raise ValueError('起始 USB 会话已变化，请重新准备')
            if abs(opening - _experiment.opening) > OPENING_ERROR or max(abs(a-b) for a,b in zip(q,_experiment.anchor)) > START_ERROR_RAD:
                _experiment.warning = '实测起点偏离准备值，ROS 将从当前状态规划下一段'
            _experiment.begin(_sampling_request, time.monotonic())
            _current.update(fit_report=None, fit_error=None)
            _current['sampling'].update(phase='running', message='执行双向停稳采样')
        except (ValueError, TypeError, KeyError) as error:
            _cancel_sampling(str(error))
            state.update(copy.deepcopy(_current))
            return {'result': {'ok':False, 'error':str(error)}, 'outputs': {'status': dict(state)}}
        state.update(copy.deepcopy(_current))
        return {'result': {'ok':True}, 'outputs': {'status': dict(state)}}


def action_resume_sampling(inputs, state):
    """Explicitly restart the unfinished pair after a fresh settled preflight."""
    from .gravity_sampling import OPENING_ERROR
    if inputs.get('args', {}).get('confirmed') is not True:
        raise ValueError('请确认机械臂与工作区已核对')
    with _lock:
        if _experiment is None or _current.get('sampling', {}).get('phase') != 'suspended':
            raise ValueError('没有暂停的采样任务')
        _, opening, session = _preflight()
        if session != _experiment.session:
            raise ValueError('H7 USB 会话已变化，请重新准备采样')
        if abs(opening - _experiment.opening) > OPENING_ERROR:
            _experiment.warning = '续采时开度变化，按当前实测开度规划'
        _experiment.begin(_sampling_request, time.monotonic())
        _current['sampling'].update(phase='running', message='正在重新规划并继续采样')
        state.update(copy.deepcopy(_current))
    return {'result': {'ok': True}, 'outputs': {'status': dict(state)}}


def action_cancel_sampling(inputs, state):
    """Discard a plan or request a physical stop if a route was active."""
    with _lock:
        if _current.get('sampling', {}).get('phase') in ('positioning', 'running', 'homing'):
            _abort_sampling('已取消自动动作，等待 H7 停止反馈')
        else:
            _cancel_sampling('已取消')
        state.update(copy.deepcopy(_current))
    return {'result': {'ok':True}, 'outputs': {'status': dict(state)}}


def action_export_fit(inputs, state):
    """Save the identified candidate parameters to a user-selected new file."""
    from pathlib import Path
    supplied = str(inputs.get('args', {}).get('path', '')).strip()
    if not supplied:
        raise ValueError('请填写导出文件路径')
    with _lock:
        report = copy.deepcopy(_current.get('fit_report'))
    if not report:
        raise ValueError('请先完成辨识')
    destination = Path(supplied)
    with destination.open('x', encoding='utf-8') as output:
        json.dump({'format':'corig-gravity-fit', 'version':1, **report}, output,
                  ensure_ascii=False, allow_nan=False, indent=2)
        output.write('\n')
    return {'result': {'path':str(destination)}}
