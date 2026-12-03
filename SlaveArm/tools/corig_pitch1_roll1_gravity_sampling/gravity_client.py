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
    elif state.get('sampling', {}).get('phase') in ('positioning', 'planning', 'ready', 'running', 'homing', 'suspended'):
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
                if len(_samples) >= 1024:
                    raise ValueError('历史样本发布阻塞，记录流中断')
                if (state.get('transport') or {}).get('feedback_in_samples') and (
                        state['transport'].get('usb_feedback_live') and feedback.get('sample_fresh')):
                    state['feedback'] = feedback
                _samples.append(feedback)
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
    gap = reconnect or (_last_device_time is not None and stamp - _last_device_time > .06)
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
                    taking_window = _experiment.active[-1] is not None
                    detail = '等待 ROS 完成、停稳和同帧重补遥测超时' if taking_window else '等待 ROS 执行或 H7 停稳超时'
                    _abort_sampling(detail, recoverable=True)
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
        _disconnect(_current, '控制连接已释放，运行后可启动 ROS 并连接泰山派')


def _close_owned_ros():
    """Close the Pi relay and let the launcher shut down its own ROS children."""
    global _ros_endpoint, _ros_relay
    if _ros_relay is not None:
        _ros_relay.close()
        _ros_relay = None
    if _ros_process is not None and _ros_process.stdin is not None and not _ros_process.stdin.closed:
        _ros_process.stdin.close()
    _ros_endpoint = None
    _current.update(ros_running=False, ros_window_message='')
    _current.pop('ros_rviz_config', None)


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
    if action == 'confirm_hold':
        with _lock:
            transport = _current.get('transport') or {}
            if (not _connected_via_ros or not transport.get('can_reset_hold')
                    or _current.get('sampling', {}).get('phase') in ('positioning', 'planning', 'running', 'homing')):
                raise ValueError('当前状态不需要重新确认保持')
            # Clear a superseded preflight error while keeping resumable runs and saved samples.
            previous = _current.get('sampling') or {}
            if previous.get('phase') == 'cancelled' and previous.get('message') == transport.get('ros_ready_reason'):
                _current.pop('sampling', None)
            _request(_current, 'stop')
            transport.update(can_reset_hold=False, ros_ready=False, ros_ready_reason='已请求停止保持，等待 H7 回执')
            state.update(copy.deepcopy(_current))
            return {'result': {'request_id': _current['request_id']}, 'outputs': {'status': dict(state)}}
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
        if phase in ('positioning', 'planning', 'ready', 'running', 'homing', 'suspended'):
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


def _desktop_rviz(config, *, show=False):
    """Find the WSLg window for this launch on the calling Windows desktop."""
    import ctypes
    from ctypes import wintypes
    user32 = ctypes.WinDLL('user32', use_last_error=True)
    callback_type = ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
    user32.EnumWindows.argtypes = [callback_type, wintypes.LPARAM]
    user32.GetWindowTextW.argtypes = [wintypes.HWND, wintypes.LPWSTR, ctypes.c_int]
    user32.IsWindowVisible.argtypes = user32.IsIconic.argtypes = [wintypes.HWND]
    user32.ShowWindow.argtypes = [wintypes.HWND, ctypes.c_int]
    user32.SetForegroundWindow.argtypes = [wintypes.HWND]
    matches = []

    @callback_type
    def find(hwnd, unused):
        title = ctypes.create_unicode_buffer(1024)
        user32.GetWindowTextW(hwnd, title, len(title))
        if user32.IsWindowVisible(hwnd) and config in title.value and 'RViz' in title.value:
            matches.append(hwnd)
        return True

    user32.EnumWindows(find, 0)
    if matches and show:
        hwnd = matches[0]
        if user32.IsIconic(hwnd):
            user32.ShowWindow(hwnd, 9)  # SW_RESTORE
        user32.SetForegroundWindow(hwnd)
    return bool(matches)


def _watch_rviz(config, process):
    """Wait for a desktop window without stalling the control heartbeat."""
    with _lock:
        if process is not _ros_process or _ros_endpoint is None or _current.get('ros_window_checking'):
            return
        _current['ros_window_checking'] = True
    started = time.monotonic()
    attempted = False
    background_display = False
    try:
        while process.poll() is None:
            visible = _desktop_rviz(config)
            with _lock:
                if process is not _ros_process or _ros_endpoint is None:
                    return
                if visible:
                    _current['ros_window_message'] = 'RViz 窗口已显示在当前 Windows 桌面'
                    return
                age = time.monotonic() - started
                if age >= 35:
                    cause = ('WSLg 显示客户端位于 Windows 后台会话，登录桌面未收到 RViz。'
                             if background_display else '当前 Windows 桌面未检测到本次启动的 RViz。')
                    _current['ros_window_message'] = (cause + '请在机械臂已支撑并失能后停止工程，保存 Ubuntu 工作，'
                        '从桌面 PowerShell 运行 wsl --terminate Ubuntu-24.04-E。等待 WSL 虚拟机退出，'
                        '再从桌面 CoRig 启动 ROS。')
                    return
                if age >= 4 and not attempted:
                    _current['ros_window_message'] = '正在把 WSLg 窗口连接到当前 Windows 桌面'
            if age >= 4 and not attempted:
                attempted = True
                script = Path(__file__).resolve().parent / 'ros_adapter/show_wslg.ps1'
                powershell = Path(os.environ['SystemRoot']) / 'System32/WindowsPowerShell/v1.0/powershell.exe'
                try:
                    attempt = subprocess.run([str(powershell), '-NoProfile', '-NonInteractive', '-File', str(script)],
                                             stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                             creationflags=subprocess.CREATE_NO_WINDOW, timeout=22)
                    background_display = attempt.returncode == 2
                except (OSError, subprocess.TimeoutExpired):
                    pass  # Continue checking the native window even if the display client is unavailable.
            time.sleep(.4)
    finally:
        with _lock:
            if process is _ros_process:
                _current['ros_window_checking'] = False


def _watch_ros(process):
    """Drain launcher output and associate window and exit diagnostics with its owner."""
    last_line = failure = ''
    with process.stdout as stream:
        for raw in stream:
            line = raw.decode('utf-8', 'replace').replace('\x00', '').strip()
            if line.startswith('CORIG_RVIZ_CONFIG='):
                config = line.partition('=')[2]
                with _lock:
                    if _ros_process is not process or _ros_endpoint is None:
                        continue
                    _current['ros_rviz_config'] = config
                if os.name == 'nt':
                    threading.Thread(target=_watch_rviz, args=(config, process), daemon=True).start()
            elif line:
                last_line = line[-260:]
                if not failure and ('[ERROR]' in line or 'could not connect to display' in line or 'Traceback' in line):
                    failure = last_line
    code = process.wait()
    with _lock:
        if process is _ros_process and _ros_endpoint is not None:
            _close_owned_ros()
            _current['ros_window_message'] = f'ROS 已退出（{code}）。' + (failure or last_line)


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
            config = _current.get('ros_rviz_config')
            if config and os.name == 'nt':
                if _desktop_rviz(config, show=True):
                    _current['ros_window_message'] = '已找到本工程的 RViz 窗口'
                else:
                    threading.Thread(target=_watch_rviz, args=(config, _ros_process), daemon=True).start()
            return {'result': {'running': True, 'pid': _ros_process.pid}}
        if _current.get('sampling', {}).get('phase') in ('positioning', 'homing', 'running'):
            raise ValueError('请先结束正在执行的动作')
        reconnect = _connection_target is not None and _connection_target[:2] == (host, port)
        adapter = Path(__file__).resolve().parent / 'ros_adapter'
        launcher = str(adapter / 'start_h7_control.sh')
        options = dict(stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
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
        _current.pop('ros_rviz_config', None)
        _current.update(ros_running=True, ros_window_checking=False, ros_window_message='正在启动 ROS，等待 RViz 窗口')
        threading.Thread(target=_watch_ros, args=(process,), daemon=True).start()
        if reconnect:
            _disconnect(_current, '正在切换到 ROS 实机连接')
            _connection_target = (host, port, True)
            _next_connection_attempt = time.monotonic()
        return {'result': {'running': True, 'pid': _ros_process.pid}}


def _cancel_sampling(message):
    """Invalidate all in-flight planning associated with the current run."""
    global _experiment, _experiment_generation
    _experiment_generation += 1
    _experiment = None
    _current['sampling'] = {'phase': 'cancelled', 'message': message}


def _abort_sampling(message, *, recoverable=False):
    """Stop motion and retain completed pairs only for an interrupted sampling run."""
    if recoverable and _experiment is not None and _current['sampling'].get('phase') == 'running':
        _experiment.suspend()
        _current['sampling'].update(phase='suspended', message=message + '。恢复后可继续采样',
                                    done=_experiment.previous_count + _experiment.completed, pose=None, direction=None)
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
    except (ValueError, TypeError, KeyError, OSError) as error:
        _abort_sampling(str(error), recoverable=True)
        return
    _current['sampling']['done'] = current.previous_count + current.completed
    _current['sampling']['sample_warning'] = current.sample_warning
    if current.completed:
        pair = current.pairs[current.completed-1]
        _current['sampling']['last'] = dict(angle=pair['angle_deg'], **pair['summary'])
    if current.active is not None:
        _, _, _, pose, direction = current.active
        _current['sampling'].update(pose=pose, direction=direction)
    if not done:
        return
    if current.setup:
        # The ROS completion marker has been matched to a fresh settled frame.
        # Plan the sampling routes at the attained pose and keep collection idle.
        position = feedback['position']
        _experiment = None
        _current['sampling'].update(phase='planning', message='已到准备姿态，正在检查双向采样路线')
        thread = threading.Thread(target=_prepare_experiment,
                                  args=(position[:7], position[7], current.session,
                                        _experiment_generation, current.group, current.series, current.host), daemon=True)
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
    _current['sampling'].update(phase='completed', message='本组可达点已采齐，已请求停止保持')


def _compute_sampling(operation, data, timeout):
    """Run ROS collision checks outside the plugin's request process."""
    options = {'creationflags': subprocess.CREATE_NO_WINDOW} if os.name == 'nt' else {}
    script = Path(__file__).resolve().parent / 'gravity_sampling.py'
    run = subprocess.run([sys.executable, '-B', str(script), operation], input=json.dumps(data),
                         capture_output=True, text=True, encoding='utf-8', timeout=timeout, **options)
    if run.returncode:
        raise ValueError((run.stderr or '采样计算失败').strip().splitlines()[-1])
    return json.loads(run.stdout)


def _preflight():
    """Read the same verified device state that the Pi applies to motion commands."""
    from .gravity_sampling import feedback_values
    from .ros_adapter.bench_floor import FLOOR_TOP_M
    feedback = _current.get('feedback') or {}
    transport = _current.get('transport') or {}
    if not _current.get('connected') or not transport.get('usb_feedback_live'):
        raise ValueError('先连接 Pi 并取得有效 H7 实测反馈')
    if transport.get('ros_planning') is not True:
        raise ValueError('请先在左下角启动 ROS 实机模式并连接')
    if transport.get('bench_floor_top_m') != FLOOR_TOP_M:
        raise ValueError('请从专项工程重新启动 ROS 实机规划，当前规划端未启用地面场景')
    if not feedback.get('timed_reference'):
        raise ValueError('当前 H7 固件未启用带时间的七轴轨迹')
    if transport.get('ros_ready') is not True:
        raise ValueError(transport.get('ros_ready_reason') or '尚未收到 ROS 就绪原因，请重新启动专项工程的 ROS')
    q, _, opening = feedback_values(feedback)
    still = feedback.get('joints_still') is True
    if not still:
        raise ValueError('请等待机械臂停稳')
    return q, opening, feedback['session']


def _series_dir(series, host):
    """Use an operator-selected acquisition round independent of the embedded plugin cache."""
    if type(series) is not int or not 1 <= series <= 99:
        raise ValueError('采样轮次须为 1～99')
    address = ipaddress.IPv4Address(host)
    return Path(os.environ['LOCALAPPDATA']) / 'CoRig' / '重补薄弱区' / str(address) / f'第{series:02d}轮'


def _prepare_experiment(anchor, opening, session, generation, group, series, host):
    """Plan at the attained setup and reload only complete, matching on-disk pairs."""
    global _experiment
    from .gravity_sampling import (SamplingRun, START_WARNING_RAD, POSE_WARNING_RAD, OPENING_ERROR, GROUPS,
                                   pair_path, pose_warning, setup_pose)
    from .ros_adapter.h7_feedback_health import planning_angles
    try:
        anchor = planning_angles(anchor)
        setup_error = pose_warning([anchor], setup_pose(group), POSE_WARNING_RAD)
        program, skipped = _compute_sampling('prepare', [anchor, opening, group], 90)
        axis = GROUPS[group][0]
        directory = _series_dir(series, host) / group
        remaining = []
        for point in program:
            degree = round(math.degrees(point[0][axis]))
            path = pair_path(directory, degree)
            if not path.exists():
                remaining.append(point)
                continue
            pair = json.loads(path.read_text(encoding='utf-8'))
            if (pair.get('group') != group or pair.get('device_host') != host or
                    pair.get('angle_deg') != degree or not pair.get('positive') or not pair.get('negative')
                    or pair.get('series') != series or not isinstance(pair.get('summary'), dict)):
                raise ValueError(f'{path.name} 记录不完整，请核对原件或改用新轮次')
        saved = len(program) - len(remaining)
        experiment = SamplingRun(anchor, opening, session, remaining, group=group, series=series,
                                 host=host, directory=directory)
        experiment.previous_count = saved
        with _lock:
            if generation != _experiment_generation:
                return
            q, current_opening, current_session = _preflight()
            if current_session != session or abs(current_opening-opening) > OPENING_ERROR:
                raise ValueError('准备期间夹爪开度或 USB 会话发生变化，请按当前反馈重新准备')
            start_error = pose_warning([q], anchor, START_WARNING_RAD)
            _experiment = experiment if remaining else None
            message = ('已核对路线与历史，等待开始' if remaining else
                       ('本组可达点均已保存' if saved else '本组没有可达的双向采样点'))
            _current['sampling'].update(phase='ready' if remaining else 'completed', message=message,
                                        poses=len(program), done=saved, skipped=skipped,
                                        setup_warning=setup_error, start_warning=start_error)
    except Exception as error:
        with _lock:
            if generation == _experiment_generation:
                _cancel_sampling(str(error))


def _request_experiment(inputs, state, home):
    """Start one supervised move to model zero or the fixed sampling pose."""
    global _experiment, _experiment_generation
    from .gravity_sampling import GROUPS, SamplingRun
    arguments = inputs.get('args', {})
    if arguments.get('confirmed') is not True:
        raise ValueError('请核对机械臂的方向、零位和工作区，再确认')
    with _lock:
        if _current.get('sampling', {}).get('phase') in ('positioning', 'running', 'homing'):
            raise ValueError('请先停止当前机械臂动作')
        try:
            anchor, opening, session = _preflight()
            group, series = arguments.get('group', 'pitch'), arguments.get('series', 1)
            host = _current['host']
            if group not in GROUPS:
                raise ValueError('请选择有效采样工况')
            if not home:
                _series_dir(series, host)
            experiment = SamplingRun(anchor, opening, session, [], home=home, setup=not home,
                                     group=group, series=series, host=host)
            experiment.begin(_sampling_request, time.monotonic())
        except (ValueError, KeyError, TypeError) as error:
            _cancel_sampling(str(error))
            state.update(copy.deepcopy(_current))
            return {'result': {'ok':False, 'error':str(error)}, 'outputs': {'status': dict(state)}}
        _experiment_generation += 1
        _experiment = experiment
        _current['sampling'] = ({'phase': 'homing', 'message': '正在回到机械臂模型零位'} if home else
                                {'phase': 'positioning', 'message': '正在移动到固定采样准备姿态',
                                 'group':group, 'series':series})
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
    from .gravity_sampling import START_WARNING_RAD, OPENING_ERROR, pose_warning
    if inputs.get('args', {}).get('confirmed') is not True:
        raise ValueError('请确认机械臂与工作区已核对')
    with _lock:
        if _experiment is None or _current.get('sampling', {}).get('phase') != 'ready':
            return {'result': {'ok': False, 'error': '请先完成自动采样准备'},
                    'outputs': {'status': copy.deepcopy(_current)}}
        try:
            q, opening, session = _preflight()
            if session != _experiment.session or abs(opening - _experiment.opening) > OPENING_ERROR:
                raise ValueError('夹爪开度或 USB 会话已变化，请按当前反馈重新准备')
            # ROS snapshots live joints and collision-checks the actual approach to each saved target.
            _current['sampling']['start_warning'] = pose_warning([q], _experiment.anchor, START_WARNING_RAD)
            _experiment.begin(_sampling_request, time.monotonic())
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
            return {'result': {'ok':False, 'error':'没有暂停的采样任务'}, 'outputs':{'status':dict(_current)}}
        try:
            _, opening, session = _preflight()
            if session != _experiment.session or abs(opening - _experiment.opening) > OPENING_ERROR:
                raise ValueError('会话或夹爪几何已改变，请重新准备。已存点保留')
            _experiment.begin(_sampling_request, time.monotonic())
        except (ValueError, TypeError, KeyError) as error:
            _current['sampling']['message'] = str(error)
            state.update(copy.deepcopy(_current))
            return {'result':{'ok':False, 'error':str(error)}, 'outputs':{'status':dict(state)}}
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


def action_export_samples(inputs, state):
    """Bundle every completed pair in this round, including partial runs after a restart."""
    from .gravity_sampling import GROUPS
    args = inputs.get('args', {})
    try:
        with _lock:
            host = _current.get('host') or str(args.get('host', '10.42.0.1'))
        series = args.get('series', 1)
        directory = _series_dir(series, host)
        # Export earlier 30-degree elbow captures with their original group and measured geometry.
        export_groups = (*GROUPS, 'roll35', 'roll70', 'roll105')
        pairs = [json.loads(path.read_text(encoding='utf-8')) for group in export_groups
                 for path in sorted((directory / group).glob('*deg.json'))]
        if not pairs:
            raise ValueError('本轮尚无已落盘的双向样本')
        destination = Path(args['path'])
        with destination.open('x', encoding='utf-8') as out:
            try:
                json.dump(dict(format='corig-focus-gravity', version=1, device_host=host,
                               series=series, pairs=pairs), out, ensure_ascii=False, allow_nan=False)
            except Exception:
                out.close()
                destination.unlink(missing_ok=True)
                raise
        message = f'已导出第 {series} 轮的 {len(pairs)} 对样本到 {destination}'
        result = {'ok':True, 'pairs':len(pairs)}
    except (KeyError, TypeError, ValueError, OSError) as error:
        message = str(error)
        result = {'ok':False, 'error':message}
    with _lock:
        _current['export_message'] = message
        state.update(copy.deepcopy(_current))
    return {'result':result, 'outputs':{'status':dict(state)}}
