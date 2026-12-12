"""Windows operator channel and owned WSL ROS launch for dynamic capture."""
import errno
import ipaddress
import os
import json
import select
import socket
import subprocess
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
_connect_at = 0.0
_last_feedback = 0.0
_last_heartbeat = 0.0
_tx = bytearray()
_rx = bytearray()
_lock = threading.RLock()
_current = {'connected': False, 'connecting': False, 'feedback': None, 'transport': None,
            'message': '未连接；先运行工程，再连接泰山派'}
_samples = deque()
_ros_process = None
_ros_endpoint = None
_ros_relay = None
_connection_target = None
_next_connection_attempt = 0.0
_ROS_TCP_PORT = 18792


def _disconnect(state, reason):
    """Revoke native resources, pending commands and queued samples on pause/reset/loss."""
    global _socket, _connecting
    if _socket is not None:
        _socket.close()
    _socket = None
    _connecting = False
    _tx.clear(); _rx.clear(); _samples.clear()
    state.update(connected=False, connecting=False, feedback=None, transport=None, message=reason)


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
        _disconnect(state, f'{layer}：{error}')

def _close_owned_ros():
    """Close the Pi relay and let the launcher shut down its own ROS children."""
    global _ros_endpoint, _ros_relay
    if _ros_relay is not None:
        _ros_relay.close()
        _ros_relay = None
    if _ros_process is not None and _ros_process.stdin is not None and not _ros_process.stdin.closed:
        _ros_process.stdin.close()
    _ros_endpoint = None

def _connect_to(state, host, port, via_ros):
    """Reconnect to the selected transport without falling back to a different owner."""
    global _socket, _connecting, _connect_at, _connected_via_ros
    reason = '正在连接本机 ROS 适配器' if via_ros else '正在连接泰山派'
    _disconnect(state, reason)
    _connected_via_ros = via_ros
    endpoint = ('127.0.0.1', _ROS_TCP_PORT) if via_ros else (host, port)
    _socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    _socket.setblocking(False)
    _socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    error = _socket.connect_ex(endpoint)
    if error not in (0, errno.EINPROGRESS, errno.EWOULDBLOCK, errno.EALREADY, 10035, 10036):
        _disconnect(state, 'TCP连接失败：' + str(error))
        return
    _connecting = True
    _connect_at = time.monotonic()
    state.update(connecting=True, host=host, port=port)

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
    from .ros_adapter.profiles import WORKSPACE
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
