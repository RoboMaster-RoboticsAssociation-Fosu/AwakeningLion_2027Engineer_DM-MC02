"""Measure the six-component TCP response to a fixed load. No ROS node or socket is created."""
import argparse
from collections import deque
from copy import copy
import itertools
import json

import numpy as np
from scipy.spatial.transform import Rotation

from cartesian_model import CartesianPlant
from live_controller import F, LiveController, Pose, Reference
from statics import Arm

DIRECTIONS = dict(zip(('x', 'y', 'z', 'rx', 'ry', 'rz'), np.eye(6)))
DIRECTIONS['mixed'] = np.array([1., -1., 1., -1., 1., 1.]) / np.sqrt(3.)


def measure(arm, pose, mass, axis, sign, delay_ms, standalone, friction_scale, inertia_scale, quantize):
    """Hold the starting pose throughout the pulse and release. Delay is round trip."""
    if pose > 3:
        # Initialize the same plant at a reserved posture without altering the shared presets.
        first, second = ((0, 1), (1, 2), (2, 0))[pose - 4]
        presets = np.array(arm.config['poses_rad'])
        home = .64 * presets[first] + .36 * presets[second]
        arm = copy(arm)
        arm.config = dict(arm.config, poses_rad=[home, *presets[1:]])
        plant = CartesianPlant(arm, 1, mass, mass)
    else:
        plant = CartesianPlant(arm, pose, mass, mass)
    home = plant.q.copy()
    origin, rotation = plant.position.copy(), Rotation.from_matrix(plant.rotation)
    profile = arm.config['combined_impedance']
    k = np.r_[profile['linear_stiffness'], profile['angular_stiffness']]
    d = np.r_[profile['linear_damping'], profile['angular_damping']]
    plant.k[:] = plant.k_target[:] = k
    plant.d[:] = plant.d_target[:] = d
    plant.set_reference(home, np.zeros(7))
    wrench = sign * DIRECTIONS[axis] * np.array([3., 3., 3., .2, .2, .2])
    reference = Reference(Pose((F*3)(*origin), (F*4)(*rotation.as_quat())),
                          (F*6)(), (F*6)(*k), (F*6)(*d), mass, 0., 1, 0, 1)
    if not standalone:
        drive = LiveController(plant)
        support = arm.gravity(home) + plant.jac[2] * mass * 9.80665
        drive.motor[:7] = drive.base_motor[:7] = support / drive.scale[:7]
        command = (support.copy(), np.zeros(7))

        class DelayedActuators:
            def step(self, plant, gravity):
                return drive.apply_effort(plant, *command)

        plant.local_controller = DelayedActuators()
        # Vary the physical model without exposing its coefficients to the controller.
        actual = copy(arm)

        def physical_friction(speed, previous, dt):
            friction, inertia = arm.motion_feedforward(speed, previous, dt)
            return friction_scale * friction, inertia

        actual.motion_feedforward = physical_friction
        plant.arm = actual
        plant.empty_inertia = inertia_scale * plant.empty_inertia

    feedback, packets = deque(), deque()
    next_control, last_stamp, observation = 0., -1., None
    during_load, after_release = [], []
    peak_speed = peak_motor = 0.
    for tick in range(round((7. if standalone else 11.) / plant.dt)):
        clock = tick * plant.dt
        plant.external[:] = wrench if 1. <= clock < 4. else 0.
        if not standalone:
            measured = drive.motor[:7] * drive.scale[:7]
            jaw = drive.motor[7] * drive.scale[7]
            measured[6] += jaw
            q, speed = plant.q.copy(), plant.dq.copy()
            if quantize:
                q = np.round(q * 5000) / 5000
                speed = np.round(speed * 1000) / 1000
                measured = np.round(measured * 100) / 100
            feedback.append((clock, q, speed, measured, jaw, drive.release_mask))
            half_delay = delay_ms / 2000.
            while len(feedback) > 1 and feedback[1][0] <= clock - half_delay:
                feedback.popleft()
            if clock + 1.e-9 >= next_control:
                next_control += .010
                stamp, q, speed, measured, jaw, mask = feedback[0]
                if stamp != last_stamp:
                    base = drive.law.calculate(q, speed, reference, np.zeros(7),
                                               stamp, .010, arm.gravity(q), home)
                    if observation is None or stamp - observation[0] / 1000. >= .019:
                        observation = (round(stamp * 1000), measured, q, speed, jaw, mask)
                    base, extra = drive.law.observed_efforts(q, speed, reference, base, observation)
                    packets.append((clock + half_delay, base.copy(), extra.copy()))
                    last_stamp = stamp
            while packets and packets[0][0] <= clock:
                _, base, extra = packets.popleft()
                command = (base, extra)
        plant.step()
        peak_speed = max(peak_speed, float(max(abs(plant.dq))))
        if not standalone:
            peak_motor = max(peak_motor, float(max(abs(drive.motor) / drive.cap)))
        residual = 1000. * np.r_[plant.position - origin,
                                  (Rotation.from_matrix(plant.rotation) * rotation.inv()).as_rotvec()]
        if 3.7 <= clock < 4.:
            during_load.append(residual)
        if clock >= 4.:
            after_release.append(residual)

    offset = np.mean(during_load, axis=0)
    release = np.asarray(after_release)
    outside = np.flatnonzero((np.linalg.norm(release[:, :3], axis=1) > 2.) |
                             (np.linalg.norm(release[:, 3:], axis=1) > 20.))
    settle = float((outside[-1]+1)*plant.dt) if len(outside) else 0.
    # Count crossings outside the reporting band. All six component offsets are retained.
    component = list(DIRECTIONS).index(axis) if axis != 'mixed' else int(np.argmax(abs(offset[:3])))
    along = release[:, component]
    sides = np.sign(along[abs(along) > (1. if component < 3 else 10.)])
    return dict(pose=pose, kg=mass, axis=axis, sign=sign, delay_ms=delay_ms,
                offset_mm_mrad=offset.tolist(), reversals=int(np.count_nonzero(np.diff(sides))),
                settled_s=settle if settle + .30 < len(release)*plant.dt else None,
                peak_joint_speed_rad_s=peak_speed, peak_motor_fraction=None if standalone else peak_motor,
                hold=False if standalone else drive.hold is not None)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--standalone', action='store_true')
    parser.add_argument('--delay-ms', type=int, choices=(20, 40, 80), default=80)
    parser.add_argument('--pose', type=int, choices=range(1, 7))
    parser.add_argument('--axis', choices=DIRECTIONS)
    parser.add_argument('--mass', type=float, choices=(0., .4))
    parser.add_argument('--sign', type=int, choices=(-1, 1))
    parser.add_argument('--friction-scale', type=float, default=1.)
    parser.add_argument('--inertia-scale', type=float, default=1.)
    parser.add_argument('--quantize', action='store_true')
    args = parser.parse_args()
    if not all(np.isfinite(v) and v > 0 for v in (args.friction_scale, args.inertia_scale)):
        parser.error('Positive finite plant scale required')
    if args.standalone and (args.quantize or args.friction_scale != 1. or args.inertia_scale != 1.):
        parser.error('The standalone reference uses its native sensing and plant')
    arm = Arm()
    for pose, mass, axis, sign in itertools.product(
            [args.pose] if args.pose else (1, 2, 3),
            [args.mass] if args.mass is not None else (0., .4),
            [args.axis] if args.axis else DIRECTIONS,
            [args.sign] if args.sign else (-1, 1)):
        row = measure(arm, pose, mass, axis, sign, 0 if args.standalone else args.delay_ms,
                      args.standalone, args.friction_scale, args.inertia_scale, args.quantize)
        print(json.dumps(row), flush=True)

