"""Offline static weighing in joint coordinates. All efforts are holding torques in N m."""
from dataclasses import dataclass
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import numpy as np

from weighing import AXES, WeightWindow, nearest

G = 9.80665
# Engineering resolution for offline qualification, in kg. One quarter of the 400 g reference.
RESOLUTION_KG = 0.100


def rotation_z(angle):
    """Rotate a link about its local URDF joint axis."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def mount_rotation(rpy):
    """URDF fixed-axis roll, pitch and yaw, applied to a local column vector."""
    r, p, y = rpy
    cr, sr, cp, sp = np.cos(r), np.sin(r), np.cos(p), np.sin(p)
    return rotation_z(y) @ np.array([[cp, sp*sr, sp*cr], [0, cr, -sr], [-sp, cp*sr, cp*cr]])


class ArmGeometry:
    """Use the rigid gravity table for the offline weighing candidate and validate its kinematic chain."""
    def __init__(self, firmware, urdf):
        source = Path(firmware).read_text(encoding='utf-8-sig')
        table = source.split('g_arm_fitted_model[ARM_GRAVITY_FITTED_AXES] = {', 1)[1].split('};', 1)[0]
        rows = re.findall(r'\{\{([^}]+)\},\s*\{([^}]+)\},\s*\{([^}]+)\},\s*([^}]+)\},\s*/\* (\w+) \*/', table)
        if tuple(row[-1] for row in rows) != AXES:
            raise ValueError('firmware joint order or fitted table layout changed')
        if not re.search(r'g_arm_gravity_m_s2\s*=\s*9\.80665f\s*;', source):
            raise ValueError('firmware gravity constant changed')
        self.links = []
        xml = ET.parse(urdf)
        parent = 'right_base_link'
        for index, (offset, mount, moment, mass, _) in enumerate(rows, 2):
            offset, mount, moment = (np.array([float(x.strip().removesuffix('f')) for x in col.split(',')])
                                     for col in (offset, mount, moment))
            mount = mount.reshape(3, 3)
            child = f'right_link_{index:03d}'
            joint = xml.find(f".//joint[@name='{child}_joint']")
            orig = joint.find('origin')
            xyz, rpy = (np.fromstring(orig.get(key), sep=' ') for key in ('xyz', 'rpy'))
            if (joint.find('parent').get('link') != parent or joint.find('child').get('link') != child
                    or not np.array_equal(np.fromstring(joint.find('axis').get('xyz'), sep=' '), [0, 0, 1])
                    or not np.allclose(xyz, offset, atol=1e-6, rtol=0)
                    or not np.allclose(mount_rotation(rpy), mount, atol=1e-6, rtol=0)):
                raise ValueError(f'firmware and planner geometry differ at {child}')
            self.links.append((offset, mount, moment, float(mass.strip().removesuffix('f'))))
            parent = child
        tool = xml.find(".//joint[@name='right_tool0_fixed']")
        if tool.get('type') != 'fixed' or tool.find('parent').get('link') != parent or tool.find('child').get('link') != 'right_tool0':
            raise ValueError('unexpected tool attachment')
        self.tool = np.fromstring(tool.find('origin').get('xyz'), sep=' ')

    def evaluate(self, angles):
        """Return TCP, seven self-weight torques and the base-frame [kg, Mx, My] regressor."""
        rot, pos = np.eye(3), np.zeros(3)
        origins, axes, rotations = [], [], []
        for angle, (offset, mount, _, _) in zip(angles, self.links, strict=True):
            pos = pos + rot @ offset
            rot = rot @ mount @ rotation_z(angle)
            origins.append(pos)
            axes.append(rot[:, 2])
            rotations.append(rot)
        tcp = pos + rot @ self.tool
        axes, origins = np.asarray(axes), np.asarray(origins)
        # First moments are fitted in link coordinates. Accumulate gravity about each joint.
        grav = np.zeros(7)
        for i, (_, _, moment, mass) in enumerate(self.links):
            about_joint = rotations[i] @ moment + mass * (origins[i] - origins[:i+1])
            grav[:i+1] += G * np.cross(axes[:i+1], about_joint)[:, 2]
        regressor = np.column_stack((G * np.cross(axes, tcp - origins)[:, 2], axes[:, :2]))
        return tcp, grav, regressor


@dataclass
class Placement:
    """One independent placement with one equally weighted vote, regardless of frame count."""
    identity: int
    pose: int
    label: int
    torque: np.ndarray
    jitter: np.ndarray
    design: np.ndarray

    @classmethod
    def from_record(cls, identity, record, geometry):
        """Replay the production stationary window and require valid feedback on the extra grip drive."""
        window = WeightWindow()
        corrected, designs = [], []
        frames = record['frames']
        for frame in frames:
            ready = window.push(frame)
            if (not (frame['valid_mask'] & frame['motion_feedback_mask'] & 128)
                    or frame['motor_fault_mask'] & 128 or frame['motor_link'][7] != 4):
                raise ValueError('夹爪驱动反馈无效')
            effort = np.array(frame['feedback_torque_nm'], dtype=float)
            q = np.array(frame['position'][:7])
            if effort.shape != (8,) or q.shape != (7,) or not np.isfinite(effort).all() or not np.isfinite(q).all():
                raise ValueError('关节角或驱动力矩无效')
            # d(q_grip_drive) = d(q_roll) + d(q_open). Transmission signs are already applied by H7.
            effort[6] += effort[7]
            _, gravity, design = geometry.evaluate(q)
            corrected.append(effort[:7] - gravity)
            designs.append(design)
        if not frames or not ready or len(window.frames) != len(frames):
            raise ValueError('未获得完整连续停稳窗')
        q = np.mean([frame['position'][:7] for frame in frames], axis=0)
        return cls(identity, nearest(q), record['label'], np.mean(corrected, axis=0),
                   np.std(corrected, axis=0), np.mean(designs, axis=0))


def calibrate(training):
    """Estimate the empty-grip bias and repeatability using independent 0 and 400 g placements."""
    groups = [[s for s in training if s.label == label] for label in (0, 400)]
    if min(map(len, groups)) < 2 or len({s.pose for s in training}) != 1 or any(s.label not in (0, 400) for s in training):
        raise ValueError('每姿态至少需要两次独立空夹和两次 400 g 标定')
    bias = np.median([s.torque for s in groups[0]], axis=0)
    # Remove known vertical load before characterizing scatter; varying moments are included in the noise.
    scatters = [np.std([s.torque - s.design[:, 0] * s.label / 1000 for s in group], axis=0, ddof=1) for group in groups]
    scale = np.maximum.reduce([*scatters, np.median([s.jitter for s in training], axis=0), np.full(7, .005)])
    return bias, scale


def solve(design, effort):
    """Project away both unknown horizontal moments before estimating the common mass."""
    force, moments = design[:, 0], design[:, 1:]
    free = force - moments @ np.linalg.lstsq(moments, force, rcond=1e-9)[0]
    info = float(free @ free)
    if info <= max(1e-18, 1e-16 * (force @ force)):
        return None
    mass = float(free @ effort / info)
    moment = np.linalg.lstsq(moments, effort - force * mass, rcond=1e-9)[0]
    return mass, moment, effort - force * mass - moments @ moment, 1 / np.sqrt(info)


def predict(sample, model):
    """Report mass, discrepancy, and sensitivity to omitting one joint. No known mass is used."""
    bias, scale = model
    design = sample.design / scale[:, None]
    effort = (sample.torque - bias) / scale
    fit = solve(design, effort)
    if fit is None:
        return {'grams': None, 'state': '重量不可辨识'}
    mass, moment, residual, noise = fit
    variants = [solve(np.delete(design, i, axis=0), np.delete(effort, i)) for i in range(7)]
    spread = max(abs(v[0]-mass) for v in variants if v is not None) if any(v is not None for v in variants) else None
    rms = float(np.sqrt(np.mean(residual**2)))
    axis = int(np.argmax(np.abs(residual)))
    reasons = []
    if rms > 3:
        reasons.append('力矩残差大')
    if noise > RESOLUTION_KG:
        reasons.append('重量分辨能力不足')
    if any(v is None for v in variants) or spread is None or spread > RESOLUTION_KG:
        reasons.append('重量依赖单轴')
    return dict(grams=mass*1000, state='低可信' if reasons else '候选通过', reasons=reasons,
                noise_g=noise*1000, omit_delta_g=None if spread is None else spread*1000,
                residual_rms=rms, axis=AXES[axis], axis_residual_nm=float(residual[axis]*scale[axis]),
                mx_nm=float(moment[0]), my_nm=float(moment[1]))
