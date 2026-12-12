"""Plan and execute bounded single-axis routes for horizontal-bench gravity fitting."""

from collections import deque
import json
import math
import os
from pathlib import Path
import subprocess

if __package__:
    from .ros_adapter.h7_feedback_health import JOINT_NAMES, unavailable_axes
else:
    from ros_adapter.h7_feedback_health import JOINT_NAMES, unavailable_axes

WORKSPACE = '/home/xuyan/workspace/vr_right_arm_ws'
START_WARNING_RAD = .012
POSE_WARNING_RAD = .052
OPENING_WARNING = .015
SAMPLE_DIRECTION_MIN_RAD = .003
LEG_MAX_RAD = .40
APPROACH_RAD = math.radians(5)
# Preparation is always a ROS joint goal. Only the tested coordinate varies during a sweep.
# Each setup supplies the tested joint index and the three pitch angles in radians.
GROUPS = {'pitch': (1, math.radians(22.6), math.radians(120), 0.),
          'roll35_p2_1rad': (2, math.radians(35), 1., 0.),
          'roll70_p2_1rad': (2, math.radians(70), 1., 0.),
          'roll105_p2_1rad': (2, math.radians(105), 1., 0.),
          'roll2_p3_pos_1p4': (4, 1.4, 1.4, 1.4),
          'roll2_p3_neg_1p4': (4, 1.4, 1.4, -1.4)}
PITCH_DEG = (30, 35, 40, 70, 80, 90, 100, 110, 120)
ROLL1_DEG = (30, 60, 90, 120, 150, 159, -30, -60, -90, -120, -150, -165)
ROLL2_DEG = (0, 15, 30, 60, 90, 120, 150, 165, -15, -30, -60, -90, -120, -150, -159)
# H7 limits are calibrated joint angles. The five-degree approaches also stay inside them.
SWEEPS = {1: (PITCH_DEG, (0., 2.898), (35, 80, 110)),
          2: (ROLL1_DEG, (-3.022, 2.910), (60, 120)),
          4: (ROLL2_DEG, (-2.918, 3.018), (60, 120))}


def setup_pose(group):
    _, pitch1, pitch2, pitch3 = GROUPS[group]
    return [0., pitch1, 0., pitch2, 0., pitch3, 0.]


def pose_warning(positions, target, threshold):
    """Report the largest settled joint error; Roll3 orientation is periodic but its encoder stays unwrapped."""
    peak, axis, measured = 0., 0, 0.
    for pose in positions:
        for i, (angle, desired) in enumerate(zip(pose, target)):
            difference = angle - desired
            if i == 6:
                difference = math.remainder(difference, math.tau)
            if abs(difference) > abs(peak):
                peak, axis, measured = difference, i, angle
    if abs(peak) <= threshold:
        return ''
    return f'{JOINT_NAMES[axis]} 偏差 {peak:+.3f} rad（实测 {measured:.3f}，目标 {target[axis]:.3f} rad）'


def feedback_values(feedback):
    """Use only fresh, enabled, calibrated observations for a hardware sampling run."""
    q = feedback.get('position')
    dq = feedback.get('velocity_rad_s')
    tau = feedback.get('feedback_torque_nm')
    if feedback.get('flags', 0) & 5 != 5:
        raise ValueError('请开启 SW2 并完成夹爪归零')
    if (feedback.get('diagnostics_version') != 3 or feedback.get('sample_fresh') is not True or
            type(feedback.get('session')) is not int or
            any(not isinstance(values, list) or len(values) != 8 for values in (q, dq, tau))):
        raise ValueError('H7 关节反馈缺失或无效')
    if error := unavailable_axes(feedback, require_motion_feedback=True):
        raise ValueError(error)
    if not all(type(v) in (int, float) and math.isfinite(v) for v in q + dq + tau):
        raise ValueError('采样反馈存在非有限值')
    if not 0. <= q[7] <= 1.:
        raise ValueError('夹爪实测开度超出已标定的 0～1 范围')
    return q[:7], dq[:7], q[7]


def legs(anchor, axis, start, end, label=None):
    """Split travel into bounded single-axis ROS goals; label only the final arrival."""
    count = math.ceil(abs(end - start) / LEG_MAX_RAD)
    for i in range(1, count + 1):
        q = list(anchor)
        q[axis] = end if i == count else start + (end - start) * i / count
        yield q, label if i == count else None


def make_plan(anchor, opening, group):
    """Check both approaches and the full return in the actual bench collision model."""
    axis = GROUPS[group][0]
    degrees, (low, high), holdout = SWEEPS[axis]
    candidates, routes = [], []
    for degree in degrees:
        q = list(anchor)
        q[axis] = math.radians(degree)
        path = []
        start = anchor[axis]
        for end, label in [(q[axis]-APPROACH_RAD, None), (q[axis], 'positive'),
                           (q[axis]+APPROACH_RAD, None), (q[axis], 'negative'), (anchor[axis], None)]:
            path.extend(legs(anchor, axis, start, end, label))
            start = end
        # Per-axis motor bounds in calibrated joint coordinates. Both approach legs count.
        if any(not low <= point[axis] <= high for point, _ in path):
            raise ValueError(f'{degree}° 接近路线超出 H7 关节限位')
        role = 'check' if abs(degree) in holdout else 'fit'
        candidates.append((q, role, path))
        routes.append([point for point, _ in path])
    adapter = Path(__file__).resolve().parent / 'ros_adapter'
    command = ['python3', str(adapter / 'bench_floor.py'), 'check']
    options = {}
    if os.name == 'nt':
        command = ['wsl.exe','-d','Ubuntu-24.04-E','--cd',str(adapter),'--','python3','./bench_floor.py','check']
        options['creationflags'] = subprocess.CREATE_NO_WINDOW
    prefix = WORKSPACE + '/install/right_arm/arm_v2_cat_vr'
    joints = {f'right_link_{i:03d}_joint': v for i, v in enumerate(anchor, 2)}
    finger = (2*opening - 1) * math.pi / 12
    joints.update(right_link_009_1_joint=finger, right_link_009_2_joint=finger)
    run = subprocess.run(command+[prefix+'/lib/arm_v2_cat_vr/right_arm_plan', prefix+'/share/arm_v2_cat_vr/model'],
        input=json.dumps(dict(joints=joints,routes=routes)),capture_output=True,text=True,encoding='utf-8',timeout=60,**options)
    if run.returncode:
        raise ValueError((run.stderr or '台架碰撞检查失败').strip()[-450:])
    checks = json.loads(run.stdout)
    if not isinstance(checks,list) or len(checks)!=len(routes) or any(type(c.get('valid')) is not bool for c in checks):
        raise ValueError('规划器返回的路线数量或结果无效')
    accepted = [p for p,c in zip(candidates,checks) if c['valid']]
    skipped = {str(d):c.get('reason','不可达') for d,c in zip(degrees,checks) if not c['valid']}
    return accepted, skipped


def pair_path(directory, degree):
    return directory / f'{degree:+d}deg.json'


def save_pair(directory, pair):
    """Commit one completed pair before dispatching the next move. Existing samples are immutable."""
    import tempfile
    directory.mkdir(parents=True, exist_ok=True)
    path = pair_path(directory, pair['angle_deg'])
    with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',dir=directory,delete=False) as out:
        temp = Path(out.name)
        try:
            json.dump(pair, out, ensure_ascii=False, allow_nan=False)
            out.flush()
            os.fsync(out.fileno())
        except Exception:
            out.close()
            temp.unlink(missing_ok=True)
            raise
    try:
        os.link(temp, path)
    finally:
        temp.unlink(missing_ok=True)


def residual(pair):
    """Average directional window means equally. Report hysteresis separately from gravity bias."""
    from statistics import mean
    axis = pair['axis']
    angles, efforts, gravity = [], [], []
    for direction in ('positive','negative'):
        rows = pair[direction]
        angles.append(math.degrees(mean(r['position'][axis] for r in rows)))
        efforts.append(mean(r['feedback_torque_nm'][axis] for r in rows))
        gravity.append(mean(r['torque']['gravity_nm'][axis] for r in rows))
    delta = [t-g for t,g in zip(efforts,gravity)]
    return dict(measured_deg=angles, feedback_nm=efforts, gravity_nm=gravity,
                residual_nm=mean(delta), half_difference_nm=(delta[0]-delta[1])/2)


class SamplingRun:
    """Wait for execution completion and collect fresh, stationary H7 feedback."""

    def __init__(self, anchor, opening, session, program, home=False, *,
                 group='pitch', directory=None, setup=False, series=1, host=''):
        self.anchor, self.opening, self.session = list(anchor), opening, session
        self.program, self.group, self.directory = program, group, directory
        self.home, self.setup = home, setup
        self.series, self.host = series, host
        self.previous_count = 0
        self.sample_warning = ''
        self.awaiting_ros = False
        self.steps, self.pairs, self.window = deque(), [], []
        self.active = self.request_id = self.deadline = self.last_stamp = None
        self.completed = 0
        self._make_steps()

    def _make_steps(self):
        if self.home or self.setup:
            target = [0.]*7 if self.home else setup_pose(self.group)
            self.steps.append((self.anchor, target, None, 0, None))
            return
        axis = GROUPS[self.group][0]
        prev = self.anchor
        for i, (pose,role,_) in enumerate(self.program,1):
            if i <= self.completed:
                continue
            deg = round(math.degrees(pose[axis]))
            self.pairs.append(dict(id=f'{self.group}/{deg:+d}', role=role, group=self.group,
                axis=axis, angle_deg=deg, target_rad=pose, opening=self.opening,
                series=self.series, device_host=self.host, setup_rad=list(self.anchor)))
            # Consecutive pairs share a checked single-axis interval about the same preparation pose.
            for goal,label in [(pose[axis]-APPROACH_RAD,None),(pose[axis],'positive'),
                               (pose[axis]+APPROACH_RAD,None),(pose[axis],'negative')]:
                for point,mark in legs(self.anchor,axis,prev[axis],goal,label):
                    self.steps.append((prev,point,axis,i,mark))
                    prev=point
        for point,mark in legs(self.anchor,axis,prev[axis],self.anchor[axis]):
            self.steps.append((prev,point,axis,0,mark))
            prev=point

    def begin(self, request, now):
        self.awaiting_ros = False
        self.request_id = request('stop', {})
        self.deadline = now + 5.0
        self.active = (self.anchor, self.anchor, None, 0, None)

    def suspend(self):
        """Keep complete pairs and regenerate the first unfinished pose on resume."""
        self.active = self.request_id = self.deadline = self.last_stamp = None
        self.window.clear()
        self.steps.clear()
        del self.pairs[self.completed:]
        self._make_steps()
        # ROS checks the return from the actual interruption pose before the
        # original single-axis route can start again.
        self.steps.appendleft((self.anchor, self.anchor, None, 0, None))

    def _advance(self, request, now, measured):
        """Queue a waypoint so the bridge can bind it to a fresh stationary hold."""
        self.window.clear()
        if not self.steps:
            self.active = None
            self.request_id = None
            return True
        self.active = self.steps.popleft()
        start, target, axis, pose, direction = self.active
        if axis is not None:
            self.active = (list(measured), target, axis, pose, direction)
        payload = {'named_state': 'initial'} if self.home else {'joint_rad': target}
        self.request_id = request('ros_move', payload)
        self.awaiting_ros = True
        self.deadline = now + (125.0 if axis is None else 20.0)
        return False

    def _append_stationary_sample(self, frame, stamp):
        """Record a contiguous plateau after the Pi has identified a stationary arm."""
        if self.window and stamp - self.window[-1]['sample_time_s'] > .06:
            self.window.clear()
        keys = ('session', 'sample_time_s', 'sample_fresh', 'joints_still', 'position', 'velocity_rad_s',
                'feedback_torque_nm', 'flags', 'motion_feedback_mask', 'valid_mask')
        torque = frame.get('torque') or {}
        axis = GROUPS[self.group][0]
        mode = torque.get('mode')
        included = mode == 0 or (type(mode) is int and 16 <= mode <= 31 and mode & 3 == 3)
        g = torque.get('gravity_nm') or []
        if torque and not included:
            raise ValueError('采样时需启用闭环和重补，请核对 H7 输出组合')
        if (torque.get('session') != frame.get('session') or
                torque.get('time_ms') != frame.get('time_ms') or not torque.get('valid_mask',0) & (1<<axis)
                or len(g)!=8 or type(g[axis]) not in (float,int) or not math.isfinite(g[axis])):
            # A missing observation invalidates its plateau only. Wait for fresh matched frames.
            self.window.clear()
            return False
        self.window.append({**{key:frame[key] for key in keys}, 'time_ms':frame['time_ms'],
                            'torque':torque, 'applied_target':frame.get('applied_target')})
        return len(self.window) >= 10 and stamp - self.window[0]['sample_time_s'] >= .45

    def observe(self, feedback, request, now, transport=None):
        if feedback.get('session') != self.session:
            raise ValueError('H7 USB 会话变化，须重新准备采样')
        if feedback.get('sample_fresh') is not True:
            self.window.clear()
            return False
        motion = (transport or {}).get('ros_motion') or {}
        if self.awaiting_ros and motion.get('id') == self.request_id and motion.get('phase') == 'failed':
            raise ValueError(motion.get('message') or 'ROS 轨迹失败')
        q, _, opening = feedback_values(feedback)
        opening_warning = (f'当前开度 {opening:.3f}，准备开度 {self.opening:.3f}'
                           if abs(opening - self.opening) > OPENING_WARNING else '')
        if opening_warning:
            self.sample_warning = opening_warning
        start, end, axis, pose, direction = self.active
        stamp = feedback.get('sample_time_s')
        if type(stamp) not in (int, float) or not math.isfinite(stamp):
            raise ValueError('采样时钟无效')
        if feedback.get('history_gap'):
            self.window.clear()
        if self.last_stamp is not None:
            elapsed = stamp - self.last_stamp
            if elapsed == 0.0:
                return False
            if elapsed < 0.0:
                raise ValueError(f'H7 设备时钟倒退（{self.last_stamp:.3f} → {stamp:.3f} s）')
            if elapsed > .06:
                # A forward gap invalidates only this stationary window. The
                # transport and the actuator keep their own motion timeouts.
                self.window.clear()
        self.last_stamp = stamp
        if self.awaiting_ros:
            if motion.get('id') != self.request_id:
                return False
            completed_at = motion.get('completed_sample_time_s')
            accepted = (motion.get('phase') == 'completed' and
                        type(completed_at) in (int, float) and math.isfinite(completed_at) and
                        stamp >= completed_at)
        else:
            if feedback.get('request_id') != self.request_id:
                return False
            if feedback.get('bridge_rejection'):
                raise ValueError('Pi 转发中止：' + feedback['bridge_rejection'])
            for fault in feedback.get('faults', ()):
                if fault.get('request_id') == self.request_id:
                    raise ValueError(f"H7 拒绝或中断采样指令（0x{fault['code']:08X}）")
            accepted = feedback.get('flags', 0) & 96 == 96
        still = feedback.get('joints_still') is True
        valid = accepted and (still or (direction is None and not self.setup and not self.home))
        if not valid:
            self.window.clear()
            return False
        if direction is None:
            return self._advance(request, now, q)
        dispatched = motion.get('start_joint_rad')
        if isinstance(dispatched, list) and len(dispatched) == 7:
            start = dispatched
        sign = 1 if direction == 'positive' else -1
        if sign * (q[axis] - start[axis]) <= SAMPLE_DIRECTION_MIN_RAD:
            side = '正向' if sign > 0 else '反向'
            raise ValueError(f'姿态 {pose} 的{side}行程太小或方向不符，无法成对采样')
        if self._append_stationary_sample(frame=feedback, stamp=stamp):
            pair = self.pairs[pose-1]
            pair[direction] = list(self.window)
            # Keep the warning with exactly the plateau whose raw frames are recorded.
            warning = pose_warning((row['position'] for row in self.window), end, POSE_WARNING_RAD)
            if warning:
                side = '正向' if direction == 'positive' else '反向'
                pair.setdefault('pose_warnings', {})[direction] = f'{pair["angle_deg"]}° {side}：{warning}'
            openings = [row['position'][7] for row in self.window]
            pair.setdefault('measured_opening_range', {})[direction] = [min(openings), max(openings)]
            self.sample_warning = '；'.join(filter(None, [opening_warning, *pair.get('pose_warnings', {}).values()]))
            if direction == 'negative':
                setup_error = pose_warning([self.anchor], setup_pose(self.group), POSE_WARNING_RAD)
                if setup_error:
                    pair['setup_warning'] = setup_error
                pair['summary'] = residual(pair)
                save_pair(self.directory, pair)
                self.completed = pose
            return self._advance(request, now, q)
        return False

if __name__ == '__main__':
    # Run numerical preparation/fitting outside the CoRig plugin request worker.
    import sys
    operation = sys.argv[1]
    data = json.load(sys.stdin)
    if operation != 'prepare':
        raise ValueError('未知采样操作')
    print(json.dumps(make_plan(*data), ensure_ascii=True, allow_nan=False))
