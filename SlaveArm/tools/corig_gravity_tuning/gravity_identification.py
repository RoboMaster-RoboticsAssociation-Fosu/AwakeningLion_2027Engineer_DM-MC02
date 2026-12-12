"""Validate paired H7 static samples and identify observable gravity parameters."""

import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET


AXES = ('Yaw', 'Pitch1', 'Roll1', 'Pitch2', 'Roll2', 'Pitch3', 'Roll3')
PAIR_TOLERANCE_RAD = .025


class SamplePoseMismatch(ValueError):
    """A complete pair stopped at different joint angles and needs resampling."""


def mean_joint_angles(positions):
    """Average the seven measured joints in a stationary window."""
    return [math.fsum(column) / len(positions) for column in zip(*positions)]


def check_pair_pose(positive, negative, label, tolerance=PAIR_TOLERANCE_RAD):
    """Apply the same measured-pose requirement at acquisition and fitting."""
    differences = [abs(a - b) for a, b in zip(positive, negative)]
    axis = max(range(len(AXES)), key=differences.__getitem__)
    error = differences[axis]
    if error > tolerance:
        raise SamplePoseMismatch(
            f'{label} 正反向停稳姿态不一致：{AXES[axis]} 相差 {error:.6f} rad'
            f'（约 {math.degrees(error):.2f}°），上限 {tolerance:g} rad')


def gravity_regressor(model_path):
    """Build joint-side holding torque rows from the active single-arm tool0 chain."""
    import numpy as np
    robot = ET.parse(model_path).getroot()
    joints = {joint.find('child').get('link'): joint for joint in robot.findall('joint')}
    chain = []
    roots = [link.get('name') for link in robot.findall('link') if link.get('name', '').endswith('base_link')]
    tips = [link.get('name') for link in robot.findall('link') if link.get('name', '').endswith('tool0')]
    if len(roots) != 1 or len(tips) != 1:
        raise ValueError('需要仅含一个基座和末端工具的单臂模型')
    link = tips[0]
    while link != roots[0]:
        joint = joints.get(link)
        if joint is None:
            raise ValueError('模型缺少机械臂 base_link 到 tool0 的关节链')
        link = joint.find('parent').get('link')
        if joint.get('type') == 'fixed':
            if chain or not joint.get('name', '').endswith('tool0_fixed'):
                raise ValueError('机械臂链含未建模的固定变换')
            continue
        if joint.get('type') not in ('revolute', 'continuous') or joint.find('axis') is None:
            raise ValueError('模型的机械臂关节类型或轴向无效')
        origin = joint.find('origin')
        offset = np.array([float(x) for x in origin.get('xyz', '0 0 0').split()])
        roll, pitch, yaw = [float(x) for x in origin.get('rpy', '0 0 0').split()]
        axis = np.array([float(x) for x in joint.find('axis').get('xyz').split()])
        if axis.shape != (3,) or not np.isfinite(axis).all() or np.linalg.norm(axis) < 1e-10:
            raise ValueError('模型含无效旋转轴')
        axis /= np.linalg.norm(axis)
        rx = axis_rotation(np.array([1., 0., 0.]), roll, np)
        ry = axis_rotation(np.array([0., 1., 0.]), pitch, np)
        rz = axis_rotation(np.array([0., 0., 1.]), yaw, np)
        chain.append((joint.get('name'), offset, rz @ ry @ rx, axis))
    chain.reverse()
    if len(chain) != 7 or any(not joint[0].endswith(f'link_{index:03d}_joint')
                              for index, joint in enumerate(chain, 2)):
        raise ValueError('模型轴序与 H7 七轴反馈不一致')

    def evaluate(q):
        """Each link contributes mass and three first moments in its local frame."""
        rotation = np.eye(3)
        pivot = np.zeros(3)
        rotations, pivots, axes = [], [], []
        for index, (_, offset, mount, local_axis) in enumerate(chain):
            pivot = pivot + rotation @ offset
            rotation = rotation @ mount
            axes.append(rotation @ local_axis)
            rotation = rotation @ axis_rotation(local_axis, q[index], np)
            rotations.append(rotation)
            pivots.append(pivot)
        gravity = np.array([0., 0., -9.80665])
        rows = np.zeros((7, 28))
        for actuator in range(7):
            normal = np.cross(gravity, axes[actuator])
            for body in range(actuator, 7):
                columns = 4 * body
                rows[actuator, columns] = -normal @ (pivots[body] - pivots[actuator])
                rows[actuator, columns+1:columns+4] = -normal @ rotations[body]
        return rows

    return evaluate


def axis_rotation(axis, angle, np):
    """Rodrigues rotation in the coordinate frame of the joint axis."""
    x, y, z = axis
    cross = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    c = math.cos(angle)
    return c * np.eye(3) + (1. - c) * np.outer(axis, axis) + math.sin(angle) * cross


def static_window(samples, label, np):
    """Reject missing, discontinuous or moving feedback before computing a plateau average."""
    if not isinstance(samples, list) or len(samples) < 10:
        raise ValueError(f'{label} 缺少足够的停稳样本')
    time, joint, torque, opening = [], [], [], []
    session = samples[0].get('session')
    for sample in samples:
        if (sample.get('sample_fresh') is not True or sample.get('session') != session or
                sample.get('motion_feedback_mask', 0) & 0x7f != 0x7f or
                sample.get('valid_mask', 0) & 0xff != 0xff or
                not sample.get('flags', 0) & 1):
            raise ValueError(f'{label} 含失效、跨会话或未使能的反馈')
        # 旧版导出没有停稳标记，仍可用下文的时间和姿态连续性复核。
        if 'joints_still' in sample and sample['joints_still'] is not True:
            raise ValueError(f'{label} 含未停稳的反馈')
        q = np.asarray(sample['position'], dtype=float)
        dq = np.asarray(sample['velocity_rad_s'][:7], dtype=float)
        tau = np.asarray(sample['feedback_torque_nm'][:7], dtype=float)
        stamp = float(sample['sample_time_s'])
        if (q.shape != (8,) or dq.shape != (7,) or tau.shape != (7,) or
                not all(np.isfinite(value).all() for value in (q, dq, tau)) or not math.isfinite(stamp) or
                not 0. <= q[7] <= 1.):
            raise ValueError(f'{label} 的关节数值无效')
        time.append(stamp); joint.append(q[:7]); torque.append(tau); opening.append(q[7])
    gaps = np.diff(time)
    if time[-1] - time[0] < .35 or np.any(gaps <= 0.) or np.any(gaps > .06):
        raise ValueError(f'{label} 的 H7 时间有中断或停稳时长不足')
    if np.max(np.ptp(joint, axis=0)) > .015 or np.ptp(opening) > .02:
        raise ValueError(f'{label} 的关节角或夹爪开度在采样时漂移')
    return np.asarray(mean_joint_angles(joint)), np.mean(torque, axis=0), float(np.mean(opening)), len(samples)


def fit_dataset(path, model_path):
    """Fit identifiable combinations with disjoint pose IDs for validation."""
    path = Path(path)
    if path.stat().st_size > 32 * 1024 * 1024:
        raise ValueError('辨识数据超过 32 MiB')
    data = json.loads(path.read_text(encoding='utf-8-sig'))
    return fit_pairs(data, model_path)


def fit_pairs(data, model_path, *, require_holdout=True, acquisition_tolerances=None):
    """Identify in memory. Auto-sampling can reserve on-arm validation for later."""
    import numpy as np
    if not isinstance(data, dict) or data.get('version') != 1 or not isinstance(data.get('pairs'), list):
        raise ValueError('需要 version=1 的双向停稳采样数据')
    regressor = gravity_regressor(model_path)
    train, validation = [], []
    poses = []
    ids = set()
    openings = []
    warnings = []
    samples = 0
    for entry in data['pairs']:
        name, role = entry.get('id'), entry.get('role')
        if not isinstance(name, str) or not name or name in ids or role not in ('fit', 'check'):
            raise ValueError('姿态编号须唯一，role 须为 fit 或 check')
        ids.add(name)
        q1, t1, opening1, n1 = static_window(entry['positive'], name + ' 正向', np)
        q2, t2, opening2, n2 = static_window(entry['negative'], name + ' 反向', np)
        tolerance = (acquisition_tolerances or {}).get(name, PAIR_TOLERANCE_RAD)
        try:
            check_pair_pose(q1, q2, name, tolerance)
        except SamplePoseMismatch as error:
            warnings.append(str(error))
        q = .5 * (q1 + q2)
        for old_q, old_role in poses:
            if old_role != role and np.max(np.abs(q - old_q)) < .025:
                raise ValueError('验证集与拟合集含同一姿态')
        poses.append((q, role))
        openings.extend((opening1, opening2))
        samples += n1 + n2
        (train if role == 'fit' else validation).append((.5 * (regressor(q1) + regressor(q2)), .5 * (t1 + t2)))
    if len(train) < 5:
        raise ValueError('至少需要 5 个拟合姿态')
    if require_holdout and len(validation) < 2:
        raise ValueError('离线验证至少需要 2 个独立姿态')
    if np.ptp(openings) > .02:
        warnings.append(f'夹爪开度跨度 {np.ptp(openings):.3f}')
    A = np.vstack([item[0] for item in train])
    y = np.concatenate([item[1] for item in train])
    parameters, _, rank, singular = np.linalg.lstsq(A, y, rcond=1e-6)
    if not rank:
        raise ValueError('当前姿态无法辨识重力参数')
    def errors(entries):
        return np.sqrt(np.mean(np.square([matrix @ parameters - target for matrix, target in entries]), axis=0))
    report = {
        'fit_poses': len(train), 'validation_poses': len(validation), 'samples': samples,
        'rank': int(rank), 'condition': float(singular[0] / singular[rank - 1]),
        'fit_rmse_nm': errors(train).tolist(), 'validation_rmse_nm': errors(validation).tolist() if validation else [],
        'warnings': warnings, 'parameters': parameters.tolist(), 'opening': float(np.mean(openings)),
    }
    if acquisition_tolerances:
        report['pair_tolerances_rad'] = acquisition_tolerances
    return report

