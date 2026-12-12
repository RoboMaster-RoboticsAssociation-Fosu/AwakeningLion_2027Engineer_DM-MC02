"""Append-only attempts with an atomic completion marker for each matrix segment."""
import hashlib
import json
import math
import os
from pathlib import Path
import time
import uuid
from .ros_adapter.profiles import ROWS

VERSION = hashlib.sha256(json.dumps(ROWS, sort_keys=True).encode()).hexdigest()[:12]

def data_dir(host):
    return Path(os.environ.get('LOCALAPPDATA', str(Path.home()))) / 'CoRig' / '七轴动态采集' / host / VERSION

def completed(folder, stage):
    return (folder / f'{stage+1:02d}.complete.json').is_file()

class RunLock:
    """Process-owned lock is released by Windows even on abrupt runtime termination."""
    def __init__(self, folder):
        import msvcrt
        folder.mkdir(parents=True, exist_ok=True)
        self.file = (folder / '.lock').open('a+b')
        self.file.seek(0)
        try:
            msvcrt.locking(self.file.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError:
            self.file.close()
            raise ValueError('此批次由另一个采集窗口占用')

    def close(self):
        self.file.close()

def frame_ok(f):
    """Require jointly measured finite values, including the eighth gripper drive channel."""
    for name in ('position', 'velocity_rad_s', 'feedback_torque_nm', 'applied_target'):
        data = f.get(name)
        if not isinstance(data, list) or len(data) != 8 or not all(
                type(x) in (float, int) and math.isfinite(x) for x in data):
            return False
    return (f.get('sample_fresh') is True and f.get('motion_feedback_mask') == 255
            and f.get('valid_mask') == 255 and not f.get('motor_fault_mask') and
            type(f.get('sample_time_s')) in (int,float) and math.isfinite(f['sample_time_s']))

class Attempt:
    """Keep unsuccessful attempts readable; only acknowledged complete legs advance a segment."""
    def __init__(self, folder, stage, session):
        self.stage, self.session, self.folder = stage, session, folder
        self.path = folder / f'{stage+1:02d}-{time.strftime("%Y%m%d-%H%M%S")}-{uuid.uuid4().hex[:8]}.jsonl'
        self.file = self.path.open('x', encoding='utf-8', buffering=1)
        self.prev = None
        self.usable = set()
        self.dynamic = False
        self.finished = []
        self.frames = self.gaps = 0
        self.write(dict(event='begin', stage=stage+1, profile=ROWS[stage], session=session, matrix=VERSION))

    def write(self, row):
        self.file.write(json.dumps(row, ensure_ascii=False, separators=(',', ':'), allow_nan=False)+'\n')

    def sample(self, leg, goal, f):
        """Log raw frames and their quality. A timing discontinuity only splits a derivative window."""
        stamp = f.get('sample_time_s')
        dt = (stamp-self.prev) if isinstance(stamp,(int,float)) and self.prev is not None else None
        contiguous = not f.get('history_gap') and dt is not None and 0 < dt <= .0300001
        if dt is not None and not contiguous:
            self.gaps += 1
        ordered = dt is None or dt > 0
        if ordered and isinstance(stamp,(int,float)):
            self.prev = stamp
        ref = f.get('matrix_reference') or {}
        usable = frame_ok(f) and ordered and f.get('session') == self.session and ref.get('goal') == goal
        if usable:
            self.usable.add(stamp)
            self.dynamic |= any(abs(v)>0 for v in f['velocity_rad_s'][:7])
        self.frames += 1
        self.write(dict(event='frame', leg=leg+1, goal=goal, usable=usable,
                        contiguous=contiguous, delta_s=dt, feedback=f))

    def finish_leg(self, leg):
        if len(self.usable)<2 or not self.dynamic:
            raise ValueError(f'第 {leg+1} 程缺少可用于辨识的动态反馈')
        self.write(dict(event='leg_complete', leg=leg+1, samples=len(self.usable)))
        self.finished.append(leg)
        self.usable.clear()
        self.dynamic = False
        self.prev = None

    def close(self, success, reason):
        """Sync raw data before publishing a checkpoint; a crash can only repeat this one segment."""
        if success and self.finished != list(range(len(ROWS[self.stage]['points'])-1)):
            raise ValueError('当前段仍有未完成的分程')
        try:
            self.write(dict(event='end', completed=success, reason=reason, frames=self.frames, gaps=self.gaps))
            self.file.flush()
            os.fsync(self.file.fileno())
        finally:
            self.file.close()
        if success:
            marker = self.folder / f'{self.stage+1:02d}.complete.json'
            tmp = self.path.with_suffix('.tmp')
            with tmp.open('x', encoding='utf-8') as f:
                json.dump(dict(file=self.path.name, role=ROWS[self.stage]['role'],frames=self.frames), f, ensure_ascii=False)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, marker)

