"""Seven-axis static weighing. Units are joint radians, N·m, device ms, and displayed grams."""
from collections import deque
import math
from statistics import mean, median, pstdev

AXES = ('Yaw', 'Pitch1', 'Roll1', 'Pitch2', 'Roll2', 'Pitch3', 'Roll3')
POSES = (
    (.0109, .4042, .0014, .7482, -.0345, -.3442, .0337),
    (.4787, .2589, -.7010, .8750, -.3146, -.4329, -.3556),
    (-.2705, 1.8910, 1.1900, 1.1428, .8875, 1.1330, -1.0973),
)
LABELS = (0, 400, 800)
WARN_RAD = .01
WINDOW_MS = 500
TIMEOUT_MS = 500


def deviation(q, preset):
    """Compare the continuous Roll3 modulo one revolution; the other joints have limits."""
    delta = [a - b for a, b in zip(q, POSES[preset])]
    delta[-1] = math.remainder(delta[-1], 2 * math.pi)
    return delta


def nearest(q):
    """Use the maximum joint error, the same metric as the operator's pose warning."""
    return min(range(len(POSES)), key=lambda p: max(map(abs, deviation(q, p))))


def means(frames, field):
    return [mean(values) for values in zip(*(f[field][:7] for f in frames))]


def fit(records):
    """Fit each preset separately. Each independent placement contributes one equally weighted mean."""
    models = {}
    for pose in range(3):
        groups = [[r for r in records if r['pose'] == pose and r['label'] == label] for label in (0, 400)]
        if not all(groups):
            continue
        centers = [[means(r['frames'], 'feedback_torque_nm') for r in group] for group in groups]
        empty, loaded = ([median(v) for v in zip(*group)] for group in centers)
        slope = [(l - e) / .4 for l, e in zip(loaded, empty)]
        # Measure both stationary jitter and between-placement scatter, in joint-side N·m.
        noise = []
        for j in range(7):
            within = [pstdev(f['feedback_torque_nm'][j] for f in r['frames']) for group in groups for r in group]
            between = [pstdev(row[j] for row in group) for group in centers]
            noise.append(max(median(within), *between, .005))
        # A 400 g placement must change the combined signal beyond measured noise.
        if sum((.4 * s / n) ** 2 for s, n in zip(slope, noise)) < 9:
            continue
        models[str(pose)] = dict(empty=empty, slope=slope, noise=noise)
    return models


def estimate(model, tau):
    """Weighted scalar least squares; the operator's mass label is never an input."""
    delta = [t - e for t, e in zip(tau, model['empty'])]
    slope, noise = model['slope'], model['noise']
    info = sum((s/n)**2 for s, n in zip(slope, noise))
    kg = sum(s * d / n**2 for s, d, n in zip(slope, delta, noise)) / info
    residual = math.sqrt(mean(((d - kg*s)/n)**2 for d, s, n in zip(delta, slope, noise)))
    return kg * 1000, residual


class WeightWindow:
    """Build an uninterrupted stationary interval from distinct device samples."""
    def __init__(self):
        self.frames = deque()
        self.last_ms = None
        self.reason = '等待停稳'

    def clear(self, reason='等待停稳'):
        self.frames.clear()
        self.last_ms = None
        self.reason = reason

    def push(self, f):
        stamp = f['ms']
        if self.last_ms is not None:
            if stamp <= self.last_ms:
                return False
            if stamp - self.last_ms > 60:
                self.clear()
        self.last_ms = stamp
        ok = (f['sample_fresh'] and f['flags'] & 1 and f['valid_mask'] & 127 == 127
              and f['motion_feedback_mask'] & 127 == 127 and not f['motor_fault_mask'] & 127
              and f['motor_link'][:7] == [4]*7)
        grip = f['grip_drive_rad']
        if not f['flags'] & 1:
            self.clear('H7 未使能')
            return False
        finite = all(isinstance(v, (float, int)) and math.isfinite(v)
                     for key in ('position', 'feedback_torque_nm', 'velocity_rad_s') for v in f[key][:7])
        if not ok or not finite or grip is None or not math.isfinite(grip):
            self.clear('反馈无效')
            return False
        if not f['joints_still']:
            self.clear()
            return False
        # The gripper drive follows Roll3; this relative angle changes with opening.
        self.frames.append(f)
        while len(self.frames) > 1 and stamp - self.frames[1]['ms'] >= WINDOW_MS:
            self.frames.popleft()
        gripper = [v['grip_drive_rad'] - v['position'][6] for v in self.frames]
        if max(gripper) - min(gripper) > .003:
            self.clear('等待夹爪停稳')
            return False
        ready = stamp - self.frames[0]['ms'] >= WINDOW_MS
        self.reason = '稳定' if ready else '等待采样窗'
        return ready
