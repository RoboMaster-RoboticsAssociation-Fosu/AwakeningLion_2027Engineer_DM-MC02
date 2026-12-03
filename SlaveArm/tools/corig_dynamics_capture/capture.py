"""CoRig capture lifecycle. UI actions enqueue explicit work; only ROS may actuate the arm."""
import ipaddress
import json
import os
from pathlib import Path
import socket
import subprocess
import threading
import time
import urllib.request
from . import transport as tx
from .records import Attempt, RunLock, completed, data_dir, frame_ok
from .ros_adapter.profiles import ROWS, WORKSPACE, profile
from .ros_adapter.h7_feedback_health import hold_errors, unavailable_axes
from .ros_adapter.bench_floor import FLOOR_TOP_M

class Engine:
    def __init__(self):
        self.host = '10.42.0.1'
        self.note = '等待操作'
        self.health = ''
        self.preview = ''
        self.event = None
        self.attempt = self.lock = self.connection = None
        self.stage = self.leg = self.goal = self.session = None
        self.deadline = 0
        self.last_sample = 0
        self.busy = set()
        self.done = []
        self.folder = None
        self.select(self.host)

    def select(self, host):
        """Discover completed checkpoints on reopening without creating an empty batch."""
        host = str(ipaddress.IPv4Address(host))
        if self.connection or tx._connection_target:
            if host != self.host:
                raise ValueError('请先释放当前 ROS 连接再更换地址')
        self.host = host
        self.folder = data_dir(host)
        self.done = [completed(self.folder,i) for i in range(len(ROWS))]

    def gates(self):
        c = tx._current
        peer, f = c.get('transport') or {}, c.get('feedback') or {}
        if not c.get('connected') or not peer.get('ros_planning'):
            return c.get('message') if tx._connection_target else '等待连接实机 ROS'
        if peer.get('bench_floor_top_m') != FLOOR_TOP_M:
            return '台架碰撞场景未就绪'
        if not peer.get('usb_feedback_live') or time.monotonic()-self.last_sample > .35:
            return '等待 H7 新鲜反馈'
        if f.get('flags',0)&7 != 7 or not f.get('timed_reference'):
            return '等待 H7 使能、运动许可及夹爪归零'
        errors = unavailable_axes(f,require_motion_feedback=True) or '、'.join(hold_errors(f))
        return errors or ('' if peer.get('ros_ready') else '等待 ROS 释放上一动作或规划器就绪')

    def send_leg(self, leg):
        if leg == 0 and self.attempt is None:
            self.attempt = Attempt(self.folder,self.stage,self.session)
        self.leg = leg
        tx._request(tx._current,'ros_move',dict(stage=self.stage,leg=leg))
        self.goal = tx._current['request_id']
        self.deadline = time.monotonic()+60
        self.note = f'段 {self.stage+1} · ' + ('正在返回本段起点' if leg==-1 else f'第 {leg+1} 程规划／执行中')

    def begin(self):
        """A restart repositions only to the anchor of the earliest unfinished segment."""
        if self.connection:
            return
        error = self.gates()
        if error:
            raise ValueError(error)
        self.lock = RunLock(self.folder)
        try:
            self.select(self.host)
            if all(self.done):
                raise ValueError('13 段均已完成')
            self.stage = self.done.index(False)
            feedback = tx._current['feedback']
            self.session, self.connection = feedback['session'], tx._socket
            anchor, _, _ = profile(self.stage,-1)
            near = max(abs(a-b) for a,b in zip(anchor,feedback['position'][:7])) <= .002
            self.send_leg(0 if near else -1)
        except Exception:
            self.finish('开始失败')
            raise

    def finish(self, reason, stop=True):
        """Revoke motion first, then retain the partial attempt and release its process lock."""
        try:
            if stop and self.connection and tx._socket is self.connection:
                try:
                    tx._request(tx._current,'stop')
                    tx._poll(tx._current)
                except (ValueError,OSError):
                    tx._disconnect(tx._current,'停止时控制连接已中断')
            if self.attempt and not self.attempt.file.closed:
                self.attempt.close(False,reason)
        finally:
            if self.lock:
                self.lock.close()
            self.attempt = self.lock = self.connection = self.goal = None
            self.stage = self.leg = None
            self.note = reason

    def tick(self):
        """One ordered receive loop feeds storage and goal handoff, independently of the UI."""
        tx._poll(tx._current)
        now = time.monotonic()
        peer = tx._current.get('transport') or {}
        f = tx._current.get('feedback') or {}
        while tx._samples:
            sample = tx._samples.popleft()
            if sample.get('sample_fresh'):
                self.last_sample = now
            if self.connection and sample.get('session') != self.session:
                raise ValueError('H7 会话改变，本段已暂停')
            if self.attempt and self.goal is not None:
                self.attempt.sample(self.leg,self.goal,sample)
        if self.connection:
            if (tx._socket is not self.connection or not peer.get('usb_feedback_live') or
                now-self.last_sample > .35 or f.get('session') != self.session or
                f.get('flags',0)&7 != 7 or f.get('motor_fault_mask')):
                raise ValueError('控制连接、运动许可或驱动状态改变，本段已暂停')
            reply = peer.get('ros_motion') or {}
            if now>self.deadline:
                raise ValueError('等待 ROS 或 H7 保持超时，本段已暂停')
            if self.goal is not None and reply.get('id') == self.goal:
                if reply.get('phase') == 'failed':
                    raise ValueError(reply.get('message') or 'ROS 执行失败')
                if reply.get('phase') == 'completed' and not self.gates():
                    if self.leg >= 0:
                        self.attempt.finish_leg(self.leg)
                    if self.leg+2 == len(ROWS[self.stage]['points']):
                        self.attempt.close(True,'各程执行成功并已停稳')
                        self.attempt = None
                        self.done[self.stage] = True
                        if all(self.done):
                            self.finish('13 段采集完成',False)
                            return
                        self.stage = self.done.index(False)
                        self.leg = -1
                    self.send_leg(self.leg+1)
        if (not self.connection and tx._connection_target and tx._socket is None
            and tx._ros_process and tx._ros_process.poll() is None and now>=tx._next_connection_attempt):
            tx._next_connection_attempt = now+1.
            tx._connect_to(tx._current,*tx._connection_target)

    def work(self, event):
        while not event.is_set():
            with tx._lock:
                if event.is_set():
                    return
                try:
                    self.tick()
                except Exception as error:
                    try:
                        self.finish(str(error))
                    except OSError as storage_error:
                        self.note = f'{error}；保存失败 {storage_error}'
            event.wait(.005)

    def launch(self,host):
        self.select(host)
        if tx._ros_process is None or tx._ros_process.poll() is not None:
            with socket.socket() as s:
                s.bind(('127.0.0.1',0))
                tx._ROS_TCP_PORT=s.getsockname()[1]
        tx.action_launch_ros({'args':{'host':self.host,'port':18791}}, {})
        tx._connection_target = (self.host,18791,True)
        self.note = 'ROS 正在连接，等待 H7 状态'

    def release(self):
        try:
            if self.connection:
                self.finish('已暂停，未完成段可续采')
        finally:
            tx._connection_target = None
            tx._disconnect(tx._current,'已释放实机 ROS')
            tx._close_owned_ros()

    def inspect(self,kind,host):
        """Both checks are read-only and never open the Pi motion channel."""
        if kind in self.busy:
            return
        host=str(ipaddress.IPv4Address(host))
        self.busy.add(kind)
        setattr(self,kind,'检查中…')
        def check():
            try:
                if kind=='health':
                    with urllib.request.urlopen(f'http://{host}:8080/api/arm',timeout=3) as response:
                        packet=json.load(response)
                    f=packet.get('feedback') or {}
                    if not packet.get('usb_feedback_live') or not frame_ok(f):
                        raise ValueError('未收到新鲜完整的关节反馈')
                    result=f"H7 会话 {f['session']} · 时间 {f['time_ms']} ms · 八通道反馈完整"
                else:
                    adapter=Path(__file__).resolve().parent/'ros_adapter'
                    proc=subprocess.run(['wsl.exe','-d','Ubuntu-24.04-E','--cd',str(adapter),'--','bash',
                         'preview.sh', WORKSPACE],stdin=subprocess.DEVNULL,capture_output=True,encoding='utf-8',errors='replace',
                         creationflags=subprocess.CREATE_NO_WINDOW,timeout=150)
                    if proc.returncode:
                        raise ValueError((proc.stderr or proc.stdout)[-320:])
                    result=proc.stdout.strip().splitlines()[-1]
            except Exception as error:
                result=str(error)
            with tx._lock:
                setattr(self,kind,result)
                self.busy.discard(kind)
        threading.Thread(target=check,daemon=True,name='Dynamics '+kind).start()

engine=Engine()

def on_start(service):
    with tx._lock:
        if engine.event:
            engine.event.set()
        engine.release()
        engine.select(engine.host)
        engine.event=threading.Event()
        threading.Thread(target=engine.work,args=(engine.event,),name='Dynamics recorder',daemon=True).start()

def on_stop(service):
    with tx._lock:
        if engine.event:
            engine.event.set()
        engine.release()

on_pause=on_stop
on_resume=on_start

def process(inputs,state):
    """Expose only bounded UI values; historical frames stay on disk."""
    if not tx._lock.acquire(blocking=False):
        return {'progress':state.get('count',0)}
    try:
        block=engine.gates() or ''
        state.update(ready=not block, gate=block, note=engine.note, connected=bool(tx._connection_target),
                     active=bool(engine.connection), current=engine.stage, finished=list(engine.done),
                     health=engine.health,preview=engine.preview, count=sum(engine.done),
                     frames=engine.attempt.frames if engine.attempt else 0,
                     rows=[f"{r['id']}|{r['role']}|{r['v']}%|{r['a']}%|{len(r['points'])-1}" for r in ROWS])
        return {'progress':sum(engine.done)}
    finally:
        tx._lock.release()

def act(operation,args):
    """Report recoverable action failures in the panel while keeping CoRig running."""
    with tx._lock:
        try:
            if operation=='probe': engine.inspect('health',args['host'])
            elif operation=='preview': engine.inspect('preview',engine.host)
            elif operation=='connect': engine.launch(args['host'])
            elif operation=='release': engine.release()
            elif operation=='begin': engine.begin()
            elif operation=='hold':
                if engine.connection: raise ValueError('请先暂停采集')
                tx._request(tx._current,'stop')
                engine.note='已请求 H7 确认保持'
            elif operation=='pause':
                if engine.connection: engine.finish('人工暂停，保留已完成段及本段原始数据')
            elif operation=='folder':
                engine.folder.mkdir(parents=True,exist_ok=True)
                os.startfile(engine.folder)
            return {'result':{'accepted':True}}
        except (ValueError,KeyError,OSError) as error:
            engine.note=str(error)
            return {'result':{'accepted':False,'message':str(error)}}


def action_probe(inputs,state):
    return act('probe',inputs.get('args',{}))

def action_preview(inputs,state):
    return act('preview',inputs.get('args',{}))

def action_connect(inputs,state):
    return act('connect',inputs.get('args',{}))

def action_release(inputs,state):
    return act('release',inputs.get('args',{}))

def action_begin(inputs,state):
    return act('begin',inputs.get('args',{}))

def action_hold(inputs,state):
    return act('hold',inputs.get('args',{}))

def action_pause(inputs,state):
    return act('pause',inputs.get('args',{}))

def action_folder(inputs,state):
    return act('folder',inputs.get('args',{}))
