"""Passive HTTP observer. Only a user-initiated connection starts the network reader."""
from collections import deque
from datetime import datetime
import http.client
import ipaddress
import json
import math
import queue
import sqlite3
import threading
import time

from .records import Records
from .weighing import joint_effort, LABELS, WARN_RAD, TIMEOUT_MS, WeightWindow, deviation, estimate, means, nearest


class Reader:
    """The single background worker performs GET only; UI actions never block on Pi I/O."""
    def __init__(self, host, port):
        self.stop = threading.Event()
        self.events = queue.Queue(maxsize=12)
        self.worker = threading.Thread(target=self.poll, args=(host, port), daemon=True)
        self.worker.start()

    def poll(self, host, port):
        session = after = None
        while not self.stop.is_set():
            conn = http.client.HTTPConnection(host, port, timeout=.4)
            started = time.monotonic()
            try:
                path = '/api/weighing'
                if after is not None:
                    path += f'?session={session}&after={after}'
                conn.request('GET', path)
                resp = conn.getresponse()
                if resp.status != 200:
                    raise ValueError('Pi 称重接口 HTTP ' + str(resp.status))
                batch = json.loads(resp.read(2_000_000))
                if batch.get('v') != 1 or not isinstance(batch.get('frames'), list):
                    raise ValueError('Pi 称重响应格式不符')
                if batch['session'] != session:
                    after = None
                session = batch['session']
                if batch['frames']:
                    after = batch['frames'][-1]['ms']
                event = (started, batch, '')
            except (OSError, http.client.HTTPException, KeyError, ValueError) as exc:
                event = (started, None, str(exc))
            finally:
                conn.close()
            while not self.stop.is_set():
                try:
                    self.events.put(event, timeout=.1)
                    break
                except queue.Full:
                    continue
            self.stop.wait(.08)


class Observer:
    def __init__(self):
        self.reader = None
        self.store = Records('10.42.0.1:8080')
        self.models = self.store.model()
        self.summaries = []
        self.refresh_trials()
        self.reset_stream()

    def refresh_trials(self):
        self.summaries = [{k: r[k] for k in ('id','token','pose','label','at','grams','nearest','error_rad')}
                          for r in self.store.trials()]

    def reset_stream(self):
        self.window = WeightWindow()
        self.pending = self.frame = self.session = self.last_at = self.grams = None
        self.seen_ms = None
        self.reason = '等待反馈'
        self.message = ''
        self.reader_error = ''
        self.trend = deque(maxlen=220)
        self.trace_at = 0.

    def disconnect(self):
        if self.reader:
            self.reader.stop.set()
            self.reader = None
        self.reset_stream()

    def connect(self, host, port):
        host = str(ipaddress.IPv4Address(host.strip()))
        if type(port) is not int or not 1 <= port <= 65535:
            raise ValueError('端口无效')
        self.disconnect()
        self.store = Records(f'{host}:{port}')
        self.models = self.store.model()
        self.refresh_trials()
        self.reader = Reader(host, port)

    def consume(self, batch, started, now):
        """Keep the H7 clock for continuity and the local monotonic clock for deadline and button edges."""
        if batch['session'] != self.session:
            self.window.clear()
            if self.pending:
                self.message = 'H7 会话已变化，本次记录已取消'
            self.pending = self.frame = self.grams = self.last_at = self.seen_ms = None
            self.session = batch['session']
            self.trend.clear()
        elif batch['gap']:
            self.window.clear()
            self.grams = None
            if self.pending:
                self.message = '记录历史缺段，正在重新收集当前窗口'
        latest_ready = False
        for f in batch['frames']:
            if self.seen_ms is not None and f['ms'] <= self.seen_ms:
                continue
            if self.seen_ms is not None and f['ms'] - self.seen_ms >= TIMEOUT_MS:
                self.window.clear()
                if self.pending:
                    self.message = '反馈超时，本次记录已取消'
                self.pending = self.grams = None
            self.seen_ms = f['ms']
            observed_at = started - f['age_ms']/1000.
            self.frame = f
            latest_ready = self.window.push(f)
            if f['sample_fresh']:
                self.last_at = observed_at
            if self.pending and self.window.reason == 'H7 未使能':
                self.pending = None
                self.message = 'H7 已失能，本次记录已取消'
            elif self.pending and self.window.reason == '反馈无效':
                self.message = '本帧反馈无效，正在重新收集当前窗口'
            self.reason = self.window.reason
            if not latest_ready:
                self.grams = None
            if self.pending and latest_ready and now - observed_at < TIMEOUT_MS/1000:
                span = (f['ms'] - self.window.frames[0]['ms'])/1000.
                if observed_at - span >= self.pending[2]:
                    self.save_window()
        if batch['frames'] and latest_ready and self.window.frames:
            pose = self.calibration_pose(self.frame['position'][:7])
            self.grams, self.reason = self.weight(self.window.frames, pose)

    def motion_session(self):
        """Only synchronize motion to a USB session still visible to the weighing observer."""
        if self.last_at is not None and time.monotonic() - self.last_at < TIMEOUT_MS / 1000:
            return self.session
        return None

    def calibration_pose(self, q):
        """Offer a reference estimate from the nearest calibrated preset even during partial calibration."""
        return min((int(k) for k in self.models),
                   key=lambda p: max(map(abs, deviation(q, p))), default=None)

    def weight(self, frames, pose):
        model = self.models.get(str(pose))
        if not model:
            return None, '待标定'
        mass, residual = estimate(model, means(frames, 'feedback_torque_nm'))
        if residual > 3:
            return None, '力矩不一致'
        return mass, '稳定'

    def save_window(self):
        """Freeze the blind prediction with the calibration that existed at capture time."""
        pose, label, _ = self.pending
        frames = list(self.window.frames)
        q = means(frames, 'position')
        actual = nearest(q)
        reference = self.calibration_pose(q)
        grams, reason = self.weight(frames, reference)
        rec = dict(pose=pose, label=label, at=datetime.now().astimezone().isoformat(timespec='seconds'),
                   session=self.session, frames=frames, grams=grams, state=reason, nearest=actual,
                   error_rad=max(map(abs, deviation(q, pose))), model_pose=reference, model=self.models.get(str(reference)))
        self.pending = None
        rid, token = self.store.save_trial(rec)
        # CoRig keeps previously published state for its next commit. Publish a new list per capture.
        summary = {k: rec[k] for k in ('pose','label','at','grams','nearest','error_rad')}
        self.summaries = [*self.summaries, dict(summary, id=rid, token=token)]
        self.message = f'已记录姿态 {pose+1} · {label} g，共 {len(frames)} 帧'

    def tick(self):
        now = time.monotonic()
        if self.reader:
            while True:
                try:
                    started, batch, error = self.reader.events.get_nowait()
                except queue.Empty:
                    break
                if error:
                    self.reader_error = '称重读取失败：' + error
                else:
                    self.reader_error = ''
                    self.consume(batch, started, now)
        age = None if self.last_at is None else max(0., (now - self.last_at)*1000)
        expired = age is not None and age >= TIMEOUT_MS
        if expired:
            self.window.clear()
            self.grams = self.pending = None
            self.reason = '反馈超时'
        f = self.frame or {}
        q = f.get('position', [])[:7]
        has_q = len(q)==7 and all(isinstance(v,(float,int)) and math.isfinite(v) for v in q)
        pose = nearest(q) if has_q else None
        delta = deviation(q, pose) if has_q else []
        tau = joint_effort(f) or []
        reference = self.calibration_pose(q) if has_q else None
        model = self.models.get(str(reference))
        if now - self.trace_at >= .11:
            self.trace_at = now
            self.trend.append([now, self.grams, tau if not expired and f.get('sample_fresh') else []])
        while self.trend and self.trend[0][0] < now-15:
            self.trend.popleft()
        return dict(connected=bool(self.reader), status=self.reason if self.reader else '未连接',
                    age_ms=None if age is None else round(age), grams=self.grams, message=self.reader_error or self.message,
                    nearest=pose, reference=reference, delta=delta, q=q, tau=tau, empty=model['empty'] if model else [],
                    warn=bool(delta and max(map(abs, delta)) > WARN_RAD),
                    can_record=age is not None and not expired and self.reason not in ('H7 未使能', '反馈无效'),
                    pending=self.pending[:2] if self.pending else None, trials=self.summaries,
                    trace=list(self.trend), now=now, calibrated=list(self.models))


observer = Observer()


def on_start(service):
    from . import motion
    observer.disconnect()
    motion.close()


def on_stop(service):
    from . import motion
    observer.disconnect()
    motion.close()


def on_pause(service):
    on_stop(service)


def process(inputs, state):
    try:
        view = observer.tick()
    except (sqlite3.Error, OSError) as exc:
        observer.pending = None
        observer.message = '记录失败：'+str(exc)
        view = observer.tick()
    from . import motion
    view['motion'] = motion.status(observer.motion_session())
    state.update(view)
    return {'weight': {'grams':view['grams'], 'status':view['status'], 'pose_warning':view['warn']}}


def action_connect(inputs, state):
    observer.connect(inputs['args']['host'], inputs['args']['port'])
    return {'result': {'connected': True}}


def action_disconnect(inputs, state):
    from . import motion
    motion.close()
    observer.disconnect()
    return {'result': {'connected': False}}


def action_record(inputs, state):
    pose, label = (inputs['args'][k] for k in ('pose','label'))
    if type(pose) is not int or pose not in range(3) or label not in LABELS:
        raise ValueError('选择一个采样格')
    if observer.pending or not observer.reader or observer.last_at is None or time.monotonic()-observer.last_at >= .5:
        raise ValueError('等待有效反馈或当前记录完成')
    if observer.reason in ('H7 未使能', '反馈无效'):
        raise ValueError(observer.reason)
    from . import motion
    if motion.status(observer.motion_session())['pending']:
        raise ValueError('请等本次 ROS 动作结束')
    observer.pending = (pose, label, time.monotonic())
    observer.message = '等待停稳并采集 0.5 秒'
    return {'result': {'armed': True}}


def action_cancel(inputs, state):
    observer.pending = None
    observer.message = '本次记录已取消'
    return {'result': {'cancelled': True}}


def action_fit(inputs, state):
    models = observer.store.calibrate()
    if not models:
        raise ValueError('同姿态需有空夹和 400 g 记录，且七轴力矩变化可辨识')
    observer.models = models
    observer.message = '已标定姿态 '+ '、'.join(str(int(k)+1) for k in models)
    return {'result': {'poses': sorted(models)}}

def action_delete_trial(inputs, state):
    """Act only on the confirmed identity in this device's current history."""
    args = inputs['args']
    if observer.pending:
        return {'result': {'deleted': False, 'message': '请先结束本次采样'}}
    old_models = observer.models
    try:
        deleted = observer.store.delete_trial(args['id'], args['token'])
        observer.refresh_trials()
        observer.models = observer.store.model()
    except (OSError, sqlite3.Error) as exc:
        observer.message = '删除失败：' + str(exc)
        return {'result': {'deleted': False}}
    observer.message = '已删除所选记录' if deleted else '记录已变化，已刷新'
    if old_models.keys() - observer.models.keys():
        observer.grams = None
        observer.reason = '待标定'
        observer.message += '，请重新计算该姿态的标定'
    return {'result': {'deleted': deleted}}


def action_request_hold(inputs, state):
    from . import motion
    if observer.pending:
        return {'result': {'requested': False}}
    return {'result': {'requested': motion.request_hold(observer.motion_session())}}


def action_launch_ros(inputs, state):
    """Explicit launch owns the H7 planner; opening the project alone starts no connection."""
    from . import motion
    host = str(ipaddress.IPv4Address(inputs['args']['host'].strip()))
    if not observer.reader or observer.store.host != f'{host}:8080':
        observer.connect(host, 8080)
    motion.launch(host)
    return {'result': {'launched': True}}


def action_move_preset(inputs, state):
    from . import motion
    if observer.pending:
        observer.message = '请先完成或取消这一条采样'
        return {'result': {'submitted': False}}
    try:
        rid = motion.move(inputs['args']['pose'], observer.motion_session())
    except ValueError as exc:
        # A feedback update can disable the button while its click is in flight.
        observer.message = str(exc)
        return {'result': {'submitted': False}}
    return {'result': {'submitted': True, 'request_id': rid}}


def action_stop_motion(inputs, state):
    from . import motion
    motion.stop()
    return {'result': {'stop_requested': True}}
