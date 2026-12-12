"""Use the existing Pitch bench controller for explicit ROS moves to the three weighing presets."""
import socket
import threading
import time

from . import gravity_client as control
from .ros_adapter.bench_floor import FLOOR_TOP_M
from .ros_adapter.h7_feedback_health import hold_errors, unavailable_axes
from .weighing import POSES

pending_id = None
pending_connection = None
requested_pose = None
last_message = ''
last_failure = ''
worker_stop = None
hold_request = None


def reset_request(message):
    """Forget only the current motion request; captured weighing trials live in the database."""
    global pending_id, pending_connection, requested_pose, last_message, hold_request
    pending_id = pending_connection = requested_pose = hold_request = None
    last_message = message


def poll_operator(stopped):
    """Service the ROS heartbeat independently of the CoRig UI and the HTTP scale reader."""
    while not stopped.is_set():
        with control._lock:
            if stopped.is_set():
                return
            control._poll(control._current)
            # The ROS status already holds the latest sample. HTTP supplies the weighing history.
            control._samples.clear()
            now = time.monotonic()
            if (control._socket is None and control._connection_target is not None
                    and now >= control._next_connection_attempt and control._ros_process is not None
                    and control._ros_process.poll() is None):
                control._next_connection_attempt = now + 1.0
                control._connect_to(control._current, *control._connection_target)
        stopped.wait(.005)


def launch(host):
    """Start the packaged real-arm profile and connect the operator only through its loopback adapter."""
    global worker_stop
    with control._lock:
        if control._ros_process is None or control._ros_process.poll() is not None:
            with socket.socket() as reservation:
                reservation.bind(('127.0.0.1', 0))
                control._ROS_TCP_PORT = reservation.getsockname()[1]
        control.action_launch_ros({'args':{'host':host,'port':18791}}, {})
        if control._ros_process.poll() is not None:
            raise ValueError('ROS 启动失败，请重试')
        target = (host, 18791, True)
        if control._connection_target != target:
            control._connection_target = target
            control._next_connection_attempt = time.monotonic() + 1
            control._connect_to(control._current, *target)
            reset_request('')
        if worker_stop is None:
            worker_stop = threading.Event()
            threading.Thread(target=poll_operator, args=(worker_stop,), name='Weighing ROS', daemon=True).start()


def link_state():
    """Caller holds the transport lock. Verify this launch, its floor scene and its H7 status."""
    peer = control._current.get('transport') or {}
    fresh = time.monotonic()-control._last_feedback < .35
    owned = control._ros_process is not None and control._ros_process.poll() is None
    linked = bool(owned and fresh and control._connected_via_ros and control._current.get('connected')
                  and peer.get('ros_planning') and peer.get('bench_floor_top_m') == FLOOR_TOP_M)
    return owned, linked, peer


def status(session):
    global pending_id, pending_connection, last_message, hold_request, last_failure
    with control._lock:
        owned, linked, peer = link_state()
        feedback = control._current.get('feedback') or {}
        reply = peer.get('ros_motion') or {}
        if pending_id is not None:
            if (not linked or not peer.get('usb_feedback_live') or control._socket is not pending_connection[0]
                    or feedback.get('session') != pending_connection[1]):
                last_failure = '控制会话已变化，恢复后请重新规划当前姿态'
                reset_request(last_failure)
            elif reply.get('id') == pending_id:
                last_message = reply.get('message') or reply.get('phase','')
                if reply.get('phase') == 'failed':
                    last_failure = last_message
                if reply.get('phase') in ('completed','failed'):
                    pending_id = pending_connection = None
            elif time.monotonic() - pending_connection[2] > 2.0:
                # No acknowledgement for this id. Drop the lease before offering another request.
                control._disconnect(control._current, 'ROS 未确认请求，重新连接中', recoverable=True)
                last_failure = 'ROS 未确认本次请求，请在恢复后重试'
                reset_request(last_failure)
                linked = False
        flags = feedback.get('flags', 0)
        invalid = ''
        if not owned:
            invalid = 'ROS 实机规划未启动'
        elif not linked:
            invalid = control._current.get('message') or '等待 ROS 适配器'
        elif not peer.get('usb_feedback_live') or not feedback.get('sample_fresh'):
            invalid = '等待新鲜 H7 反馈'
        elif session is None or feedback.get('session') != session:
            invalid = '等待称重与 ROS 收到同一 H7 会话的新反馈'
        elif not flags & 1:
            invalid = 'H7 未使能'
        elif flags & 7 != 7 or not feedback.get('timed_reference'):
            invalid = '等待 H7 运动许可、夹爪归零和定时轨迹能力'
        else:
            invalid = unavailable_axes(feedback, require_motion_feedback=True)

        holding = flags & 0x60 == 0x60
        hold_expired = False
        if hold_request is not None:
            rid, connection, requested_session, deadline = hold_request
            if not linked or connection is not control._socket or session != requested_session:
                hold_request = None
                last_message = '保持请求的连接已变化，请重新确认'
            elif not invalid and holding and feedback.get('request_id') == rid:
                hold_request = None
                last_message = 'H7 已确认保持'
            else:
                hold_expired = time.monotonic() >= deadline

        ready = False
        can_prepare = False
        detail = invalid
        if not invalid:
            if pending_id is not None:
                detail = last_message
            elif hold_request is not None and not hold_expired:
                detail = '已请求保持，等待 H7 确认'
            elif not feedback.get('joints_still'):
                detail = '等待关节停稳'
            elif not holding or hold_expired:
                can_prepare = True
                detail = 'H7 未确认保持。遥控掉线或换源后，请核对 SW2 的上位许可，再点「请求确认保持」。'
                if hold_expired:
                    detail = '本次保持回执超时。' + detail
            elif errors := hold_errors(feedback):
                detail = '、'.join(errors)
            elif not peer.get('ros_ready'):
                detail = peer.get('ros_ready_reason') or 'H7 已保持，等待 ROS 规划器和上一动作释放'
            else:
                ready = True
                detail = last_message if last_message and last_message != last_failure else 'ROS 已就绪，等待选择姿态'
        if last_failure and last_failure not in detail:
            detail = f'{detail} ｜ 上次动作：{last_failure}'
        return dict(owned=owned, linked=linked, ready=ready, can_prepare=can_prepare,
                    pending=pending_id is not None or (hold_request is not None and not hold_expired),
                    pose=requested_pose, message=detail)


def move(pose, session):
    """ROS snapshots the measured joints, collision-checks and times the full path before execution."""
    global pending_id, pending_connection, requested_pose, last_message, last_failure
    if type(pose) is not int or pose not in range(len(POSES)):
        raise ValueError('请选择姿态 1、2 或 3')
    with control._lock:
        if not status(session)['ready']:
            raise ValueError('ROS 实机规划未就绪，请核对连接、H7 许可、夹爪归零和停稳反馈')
        control._request(control._current,'ros_move',{'joint_rad':list(POSES[pose])})
        pending_id = control._current['request_id']
        pending_connection = (control._socket, session, time.monotonic())
        requested_pose = pose
        last_failure = ''
        last_message = f'已提交姿态 {pose+1}，等待 ROS 规划'
        return pending_id


def stop():
    """Cancel the current ROS goal through its owner and hold; never replay it after reconnect."""
    global hold_request
    with control._lock:
        if not link_state()[1]:
            raise ValueError('ROS 连接已断开，无法发送停止请求')
        feedback = control._current.get('feedback') or {}
        control._request(control._current,'stop')
        reset_request('')
        hold_request = (control._current['request_id'], control._socket, feedback.get('session'),
                        time.monotonic() + 3.0)


def request_hold(session):
    """A recovery click renews STOP only. Movement requires a later, separate operator click."""
    with control._lock:
        if not status(session)['can_prepare']:
            return False
        stop()
        return True


def close():
    """Disconnect the motion owner and shut down just the ROS launch it created."""
    global worker_stop, last_failure
    with control._lock:
        last_failure = ''
        if worker_stop is not None:
            worker_stop.set()
            worker_stop = None
        control._connection_target = None
        control._disconnect(control._current,'已断开 ROS 实机规划')
        control._close_owned_ros()
        reset_request('')
