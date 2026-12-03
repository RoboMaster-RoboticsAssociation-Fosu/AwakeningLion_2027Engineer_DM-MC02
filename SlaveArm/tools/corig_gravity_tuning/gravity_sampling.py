"""Plan and execute bounded single-axis routes for horizontal-bench gravity fitting."""

from collections import deque
from io import BytesIO
import json
import math
import os
from pathlib import Path
import subprocess

if __package__:
    from .gravity_identification import (PAIR_TOLERANCE_RAD, SamplePoseMismatch, check_pair_pose, fit_pairs,
                                         gravity_regressor, mean_joint_angles)
    from .ros_adapter.h7_feedback_health import unavailable_axes
else:
    from gravity_identification import (PAIR_TOLERANCE_RAD, SamplePoseMismatch, check_pair_pose, fit_pairs,
                                        gravity_regressor, mean_joint_angles)
    from ros_adapter.h7_feedback_health import unavailable_axes


WORKSPACE = '/home/xuyan/workspace/vr_right_arm_ws'
MODEL = 'install/right_arm/arm_v2_cat_description/share/arm_v2_cat_description/urdf/right_arm.urdf.xacro'
STEP_RAD = .02
START_ERROR_RAD = .012
OPENING_ERROR = .015
PAIR_RETRY_STEP_RAD = .010
# Operator-selected setup pose in model joint order: Yaw, Pitch1, Roll1,
# Pitch2, Roll2, Pitch3, Roll3. The gripper keeps its measured opening.
SAMPLING_SETUP_RAD = (0., .3945, 0., .5324, 0., 0., 0.)
# Verify that each directional sample moved farther than the Pi stillness window spread.
SAMPLE_DIRECTION_MIN_RAD = .003
SAMPLE_APPROACH_RAD = .5
ROLL2_AXIS = 4
# Search in 0.005 rad steps and verify that each Roll2 side has 0.010 rad of extra travel.
ROLL2_SEARCH_STEP_RAD = .005
ROLL2_CLEARANCE_RAD = .010


def arm_model():
    """Read the configured WSL model through its running distro from Windows workers."""
    path = Path(WORKSPACE) / MODEL
    if os.name != 'nt':
        return path
    process = subprocess.run(['wsl.exe', '-d', 'Ubuntu-24.04-E', '--', 'cat', path.as_posix()],
                             capture_output=True, timeout=10, creationflags=subprocess.CREATE_NO_WINDOW)
    if process.returncode:
        raise OSError('读取 WSL 单臂模型失败：' + process.stderr.decode(errors='replace').strip())
    return BytesIO(process.stdout)


def feedback_values(feedback, *, home=False):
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
    if not home and not .1 <= q[7] <= .9:
        raise ValueError('自动采样须固定在 0.1～0.9 的中间开度')
    return q[:7], dq[:7], q[7]


def _fraction(index, base):
    result = 0.0
    scale = 1.0
    while index:
        index, digit = divmod(index, base)
        scale /= base
        result += scale * digit
    return result


def _axis_route(start, finish):
    """A joint-space path with one moving coordinate per edge."""
    current = list(start)
    for axis in range(1, 7):
        if abs(finish[axis] - current[axis]) > 1e-9:
            current[axis] = finish[axis]
            yield list(current)


def make_plan(anchor, opening, radius, count, checker=None, *, model=None):
    """Select informative static poses after collision-checking the complete routes."""
    import numpy as np
    if not .08 <= radius <= .20 or not 6 <= count <= 16:
        raise ValueError('采样半径须为 0.08～0.20 rad，姿态数须为 6～16')
    proposed = []
    for index in range(1, 37):
        at = list(anchor)
        for axis, base in enumerate((2, 3, 5, 7, 11, 13), 1):
            f = _fraction(index, base)
            delta = .62 * radius * (2.0 * f - 1.0)
            # Pitch1 and Pitch2 have a lower stop at their installed zero.
            if axis in (1, 3) and anchor[axis] < radius:
                delta = (.18 + .44 * f) * radius
            at[axis] += delta
        # Pitch2 的机械下限为零；负向空间不足时沿用 Pitch3。
        pitch = 3 if at[3] >= SAMPLE_APPROACH_RAD else 5
        enter = [(q, None) for q in _axis_route(anchor, at)]
        leave = [(q, None) for q in _axis_route(at, anchor)]
        proposed.append((at, pitch, enter, leave))
    check = _check_routes if checker is None else checker

    def checked_routes(axis, travel, indices):
        """Check the complete approach and return route for each candidate pose."""
        routes = {}
        for index in indices:
            at, pitch, enter, leave = proposed[index]
            joint = pitch if axis is None else axis
            low, high = list(at), list(at)
            low[joint] -= travel
            high[joint] += travel
            routes[index] = enter + [(low, None), (at, 'positive'), (high, None), (at, 'negative')] + leave
        # 每批最多 36 条，遵守路径检查器每次 40 条的上限。
        allowed = check(anchor, opening, [[pt for pt, _ in route] for route in routes.values()])
        if not isinstance(allowed, list) or len(allowed) != len(routes) or any(type(x) is not bool for x in allowed):
            raise ValueError('碰撞检查器未返回有效路线')
        return {index: route for (index, route), valid in zip(routes.items(), allowed) if valid}

    # Roll2 单独搜索最长对称行程。先验证加上余量的路线，再复核实际下发的路线。
    indices = range(len(proposed))
    low_step, high_step = 0, round(SAMPLE_APPROACH_RAD / ROLL2_SEARCH_STEP_RAD)
    with_clearance = {}
    while low_step < high_step:
        middle = (low_step + high_step + 1) // 2
        routes = checked_routes(ROLL2_AXIS, middle * ROLL2_SEARCH_STEP_RAD, indices)
        if routes:
            low_step, with_clearance = middle, routes
        else:
            high_step = middle - 1
    roll2_travel = low_step * ROLL2_SEARCH_STEP_RAD - ROLL2_CLEARANCE_RAD
    if roll2_travel <= SAMPLE_DIRECTION_MIN_RAD:
        raise ValueError('当前准备姿态下，Roll2 没有留足碰撞余量的双向采样行程')
    roll2_routes = checked_routes(ROLL2_AXIS, roll2_travel, with_clearance)
    if not roll2_routes:
        raise ValueError('Roll2 双向采样路线未通过碰撞复核')

    safe = [(pose, {}) for pose, *_ in proposed]
    for axis in (None, 2, ROLL2_AXIS, 6):
        routes = roll2_routes if axis == ROLL2_AXIS else checked_routes(axis, SAMPLE_APPROACH_RAD, indices)
        for index, route in routes.items():
            joint = proposed[index][1] if axis is None else axis
            safe[index][1][joint] = route
    safe = [(pose, options) for pose, options in safe if options]
    if len(safe) < count:
        raise ValueError(f'当前位置仅找到 {len(safe)} 个无碰撞候选；移到工作区中间后重新准备')
    regressor = gravity_regressor(arm_model() if model is None else model)
    rows = [regressor(pose) for pose, _ in safe]
    selected = []
    observed = np.empty((0, 28))
    choices = list(range(len(safe)))
    axis_counts = dict.fromkeys(range(2, 7), 0)
    for _ in range(count):
        def information(i):
            singular = np.linalg.svd(np.vstack((observed, rows[i])), compute_uv=False)
            retained = singular[singular > max(1e-7, singular[0] * 1e-6)]
            return len(retained), float(np.log(retained).sum())
        # 先保证 Roll2 有样本，再为有可用路线的各轴分配姿态。
        eligible = {axis: [i for i in choices if axis in safe[i][1]] for axis in axis_counts}
        axis = (ROLL2_AXIS if not selected else
                min((j for j, candidates in eligible.items() if candidates),
                    key=lambda j: (axis_counts[j], len(eligible[j]), j)))
        candidate = max(eligible[axis], key=information)
        choices.remove(candidate)
        pose, routes = safe[candidate]
        selected.append((pose, routes[axis]))
        axis_counts[axis] += 1
        observed = np.vstack((observed, rows[candidate]))
    return selected, int(np.linalg.matrix_rank(observed, tol=1e-6))


def _check_routes(anchor, opening, routes, mode="sampling"):
    command = []
    options = {}
    if os.name == 'nt':
        command = ['wsl.exe', '-d', 'Ubuntu-24.04-E', '--']
        options['creationflags'] = subprocess.CREATE_NO_WINDOW
    command += [WORKSPACE + '/install/right_arm/arm_v2_cat_vr/lib/arm_v2_cat_vr/right_arm_plan',
                WORKSPACE + '/install/right_arm/arm_v2_cat_vr/share/arm_v2_cat_vr/model', '--check-routes']
    # This experiment permits single-axis trips that return to its prescribed endpoint.
    if mode not in ('home', 'sampling') or not 0 <= opening <= 1:
        raise ValueError('无效的运动类型或夹爪开度')
    if mode == 'sampling' and not .1 <= opening <= .9:
        raise ValueError('自动采样需要夹爪处于中间开度')
    if len(anchor) != 7 or not all(math.isfinite(x) for x in anchor) or not 1 <= len(routes) <= 40:
        raise ValueError('无效的准备姿态或路线数量')
    goal = list(anchor)
    if mode == 'home':
        goal = [0.] * 7
        goal[6] = math.copysign(math.floor(abs(anchor[6] / math.tau) + .5) * math.tau, anchor[6])
    accepted = []
    for index, route in enumerate(routes):
        if not 1 <= len(route) <= 24:
            raise ValueError('路线点数量无效')
        previous = anchor
        for point in route:
            if len(point) != 7 or not all(math.isfinite(x) for x in point):
                raise ValueError('无效的关节目标')
            delta = [abs(x - y) for x, y in zip(point, previous)]
            travel = max(delta)
            if sum(d > 1e-9 for d in delta) != 1 or travel > 3.7:
                break
            if mode == 'sampling' and (travel > .50 + 1e-9 or
                    max(abs(x - y) for x, y in zip(point, anchor)) > .625):
                break
            previous = point
        else:
            if max(abs(x - y) for x, y in zip(previous, goal)) <= 1e-9:
                accepted.append(index)
    flags = [False] * len(routes)
    if not accepted:
        return flags
    joints = {f'right_link_{i:03d}_joint': q for i, q in enumerate(anchor, 2)}
    finger = (2 * opening - 1) * math.pi / 12
    joints.update(right_link_009_1_joint=finger, right_link_009_2_joint=finger)
    request = dict(joints=joints, routes=[routes[i] for i in accepted])
    run = subprocess.run(command, input=json.dumps(request), capture_output=True, text=True,
                         encoding='utf-8', timeout=40, **options)
    if run.returncode:
        raise ValueError((run.stderr or '机械臂路径检查失败').strip()[-500:])
    results = json.loads(run.stdout)
    if (not isinstance(results, list) or len(results) != len(accepted) or
            any(not isinstance(r, dict) or type(r.get('valid')) is not bool for r in results)):
        raise ValueError('规划器返回的路线检查结果无效')
    for index, result in zip(accepted, results):
        flags[index] = result['valid']
    return flags


def home_plan(anchor, opening):
    """Find a checked single-axis order to the model zero, including continuous wrist semantics."""
    goal = [0.] * 7
    goal[6] = math.copysign(math.floor(abs(anchor[6] / math.tau) + .5) * math.tau, anchor[6])
    if max(abs(a - b) for a, b in zip(anchor, goal)) < .009:
        return []
    orders = [
        (5, 3, 1, 2, 4, 6, 0), (1, 3, 5, 2, 4, 6, 0),
        (3, 5, 1, 2, 4, 6, 0), (2, 4, 6, 3, 5, 1, 0),
        (0, 1, 2, 3, 4, 5, 6), (6, 5, 4, 3, 2, 1, 0),
    ]
    routes = []
    for order in orders:
        point = list(anchor)
        route = []
        for axis in order:
            if abs(point[axis] - goal[axis]) > 1e-9:
                point[axis] = goal[axis]
                route.append(point[:])
        routes.append(route)
    flags = _check_routes(anchor, opening, routes, mode='home')
    for route, valid in zip(routes, flags):
        if valid is True:
            return [(goal, [(point, None) for point in route])]
    raise ValueError('当前姿态找不到到模型零位的安全单轴路径')


class SamplingRun:
    """Wait for execution completion and collect fresh, stationary H7 feedback."""

    def __init__(self, anchor, opening, session, program, home=False, ros=False, *,
                 model_xml=None, setup=False):
        self.anchor = list(anchor)
        self.opening = opening
        self.session = session
        self.program = program
        self.home = home
        self.setup = setup
        self.model_xml = model_xml
        self.ros = ros
        self.awaiting_ros = False
        self.steps = deque()
        self.active = None
        self.request_id = None
        self.deadline = None
        self.pairs = []
        self.pair_tolerances = {}
        self.window = []
        self.last_stamp = None
        self.completed = 0
        self._make_steps()

    def _make_steps(self):
        if self.ros and self.home:
            self.steps.append((self.anchor, [0.0] * 7, None, 0, None))
            return
        if self.setup:
            self.steps.append((self.anchor, list(SAMPLING_SETUP_RAD), None, 0, None))
            return
        prev = self.anchor
        for i, (pose, path) in enumerate(self.program, 1):
            if i <= self.completed:
                continue
            if not self.home:
                self.pairs.append({'id': f'pose-{i}', 'role': 'fit'})
            for end, sample in path:
                axes = [j for j in range(7) if abs(prev[j] - end[j]) > 1e-9]
                if len(axes) != 1:
                    raise ValueError('采样路线必须逐轴连续')
                axis = axes[0]
                if self.ros:
                    self.steps.append((prev, end, axis, i, sample))
                    prev = end
                    continue
                delta = end[axis] - prev[axis]
                n = math.ceil(abs(delta) / STEP_RAD)
                origin = prev[:]
                for k in range(1, n + 1):
                    point = prev[:]
                    point[axis] = end[axis] if k == n else prev[axis] + delta * k / n
                    self.steps.append((origin, point, axis, i, sample if k == n else None))
                    origin = point
                prev = end

    def begin(self, request, now):
        self.awaiting_ros = False
        self.request_id = request('stop', {})
        self.deadline = now + (5.0 if self.ros else 3.0)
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
        if self.ros:
            if self.home:
                payload = {'named_state': 'initial'}
            elif axis is None:
                payload = {'joint_rad': target}
            else:
                self.active = (list(measured), target, axis, pose, direction)
                payload = {'joint': axis, 'value': target[axis]}
            self.request_id = request('ros_move', payload)
            self.awaiting_ros = True
            self.deadline = now + (125.0 if axis is None else 20.0)
        else:
            self.request_id = request('sample_waypoint', {'joint': axis, 'value': target[axis],
                                                          'start': start, 'opening': self.opening,
                                                          'mode': 'home' if self.home else 'sampling'})
            self.deadline = now + 3.0
        return False

    def _append_stationary_sample(self, frame, stamp):
        """Record a contiguous plateau after the Pi has identified a stationary arm."""
        if self.window and stamp - self.window[-1]['sample_time_s'] > .06:
            self.window.clear()
        keys = ('session', 'sample_time_s', 'sample_fresh', 'joints_still', 'position', 'velocity_rad_s',
                'feedback_torque_nm', 'flags', 'motion_feedback_mask', 'valid_mask')
        self.window.append({key: frame[key] for key in keys})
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
        q, _, opening = feedback_values(feedback, home=self.home)
        if abs(opening - self.opening) > OPENING_ERROR:
            raise ValueError('采样中夹爪开度变化')
        start, end, axis, pose, direction = self.active
        # ROS validates the actual pose to each timed reference in its collision scene.
        if not self.ros and any(x < min(a, b) - .018 or x > max(a, b) + .018 for x, a, b in zip(q, start, end)):
            raise ValueError('机械臂偏离碰撞检查过的单轴路径')
        stamp = feedback.get('sample_time_s')
        if type(stamp) not in (int, float) or not math.isfinite(stamp):
            raise ValueError('采样时钟无效')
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
        if self.ros:
            # The bridge admits the next goal. CoRig requires stillness when
            # consuming data or establishing the measured preparation pose.
            valid = accepted and (still or (direction is None and not self.setup and not self.home))
        else:
            valid = accepted and still and max(abs(actual - target) for actual, target in zip(q, end)) <= .009
        if not valid:
            self.window.clear()
            return False
        if direction is None:
            return self._advance(request, now, q)
        if self.ros:
            dispatched = motion.get('start_joint_rad')
            if isinstance(dispatched, list) and len(dispatched) == 7:
                start = dispatched
            sign = 1 if direction == 'positive' else -1
            if sign * (q[axis] - start[axis]) <= SAMPLE_DIRECTION_MIN_RAD:
                side = '正向' if sign > 0 else '反向'
                raise ValueError(f'姿态 {pose} 的{side}行程太小或方向不符，无法成对采样')
        if self._append_stationary_sample(frame=feedback, stamp=stamp):
            pair = self.pairs[pose-1]
            if direction == 'negative':
                positive = mean_joint_angles([frame['position'][:7] for frame in pair['positive']])
                negative = mean_joint_angles([frame['position'][:7] for frame in self.window])
                # Mark a pair complete only after both measured windows match.
                label = pair['id']
                tolerance = self.pair_tolerances.get(label, PAIR_TOLERANCE_RAD)
                try:
                    check_pair_pose(positive, negative, f'姿态 {pose}', tolerance)
                except SamplePoseMismatch as error:
                    # Keep the new tolerance through suspension for this pose only.
                    next_tolerance = round(tolerance + PAIR_RETRY_STEP_RAD, 3)
                    self.pair_tolerances[label] = next_tolerance
                    raise SamplePoseMismatch(f'{error}。下次补采容差 {next_tolerance:g} rad') from error
                self.completed = pose
            pair[direction] = list(self.window)
            return self._advance(request, now, q)
        return False

if __name__ == '__main__':
    # Run numerical preparation/fitting outside the CoRig plugin request worker.
    import sys
    operation = sys.argv[1]
    data = json.load(sys.stdin)
    if operation == 'prepare':
        # Preserve the exact model used for pose selection through the fit.
        model = arm_model()
        model_bytes = model.getvalue() if isinstance(model, BytesIO) else model.read_bytes()
        program, rank = make_plan(*data, model=BytesIO(model_bytes))
        result = [program, rank, model_bytes.decode('utf-8')]
    elif operation == 'fit':
        pairs, model_xml, tolerances = data
        result = fit_pairs({'version': 1, 'pairs': pairs}, BytesIO(model_xml.encode('utf-8')),
                           require_holdout=False, acquisition_tolerances=tolerances)
    else:
        raise ValueError(f'Unknown sampling operation: {operation}')
    print(json.dumps(result, allow_nan=False))

