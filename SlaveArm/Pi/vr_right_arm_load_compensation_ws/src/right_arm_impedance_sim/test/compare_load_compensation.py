"""Measure fixed load rejection, release and motion with the same inner PD."""
import argparse
import json
from pathlib import Path

import numpy as np

from cartesian_model import CartesianPlant
from delayed_actuator import WiredTiming
from load_compensation import LoadCompensationDrive
from load_control import LoadControl
from statics import Arm


def run_case(arm, pose, mass, variant, task, sign, force):
    p = CartesianPlant(arm, pose, mass, mass)
    p.dt = .001
    gains = arm.config['load_compensation_preview']['gains']
    p.k_target = np.r_[gains['linear_stiffness'], gains['angular_stiffness']]
    p.d_target = np.r_[gains['linear_damping'], gains['angular_damping']]
    timing = WiredTiming(tuple(.001 * x for x in (7., 10., 7., 12., 7.)))
    p.local_controller = drive = LoadCompensationDrive(
        p, compensate=variant != 'position', optimize=variant == 'optimized', timing=timing)
    anchor = p.q.copy()
    p.set_reference(anchor, np.zeros(7))
    direction = np.zeros(6)
    direction[:3] = sign * np.array([0., -.91, -.41])
    if task == 'wrist':
        direction[:3] = 0.
        direction[3:] = sign * p.jac[3:, 5]
        force *= .08
    target = np.linalg.lstsq(p.jac, .025 * direction, rcond=.05)[0]
    push, release = .45, 3.95
    errors, projected, peak, saturation, capacity = [], [], [], [], []
    joint_motion, reference_drift, release_axis, peak_load = [], [], [], []
    for i in range(5500):
        t = i * p.dt
        if task == 'drag':
            duration = .33
            reversing = t >= push + duration
            u = np.clip((t - push) / duration - float(reversing), 0., 1.)
            smooth = u**3 * (10. - 15.*u + 6.*u**2)
            speed = 30. * (u*(1.-u))**2 / duration
            p.set_reference(anchor + (1.-smooth if reversing else smooth)*target,
                            (-speed if reversing else speed)*target)
        elif push <= t < release:
            p.external[:] = force * direction
        else:
            p.external.fill(0.)
        p.step()
        err = p.error()
        if push <= t:
            peak.append(np.max(np.abs(p.dq)))
        if task == 'drag' and push <= t < push + 2.*duration:
            errors.append(np.linalg.norm(np.r_[err[:3], .20*err[3:]]))
        if task != 'drag' and release-.30 <= t < release:
            errors.append(np.linalg.norm(err[:3]))
            projected.append(np.linalg.norm(err[3:]))
            joint_motion.append(np.linalg.norm(p.q - anchor))
            saturation.append(np.abs(drive.accepted_extra[5]))
            peak_load.append(np.max(np.abs(p.command) / drive.sustained))
            if drive.posture is not None:
                capacity.append((drive.posture.nominal_capacity, drive.posture.capacity))
                pos, _, _ = arm.fk(drive.reference)
                reference_drift.append(np.linalg.norm(pos-p.target_p))
        if t >= release:
            release_axis.append(float(-err @ direction))
    assert np.isfinite(p.q).all()
    end = p.error()
    # The signed displacement is positive in the direction of the push.
    overshoot = 0. if task == 'drag' else max(0., -min(release_axis))
    return dict(variant=variant, task=task, pose=pose, sign=sign, kg=mass,
                steady_or_drag_rms_mm=float(1000.*np.sqrt(np.mean(np.square(errors)))),
                steady_orientation_deg=float(np.rad2deg(np.median(projected))) if projected else None,
                final_mm=float(1000.*np.linalg.norm(end[:3])),
                final_speed_rad_s=float(np.max(np.abs(p.dq))),
                reverse_overshoot=overshoot, peak_speed_rad_s=float(max(peak)),
                pitch3_compensation_nm=float(np.median(saturation)) if saturation else None,
                peak_sustained_load_fraction=float(np.median(peak_load)) if peak_load else None,
                joint_shift_rad=float(np.median(joint_motion)) if joint_motion else None,
                reference_drift_mm=float(1000.*max(reference_drift)) if reference_drift else None,
                capacity_n_equivalent=np.median(capacity, axis=0).tolist() if capacity else None,
                hold=drive.fault or None)


def check_saturation_and_timeout(arm):
    """Exercise asymmetric motor bounds and loss of outer-loop feedback."""
    plant = CartesianPlant(arm, 2, 0., 0.)
    peak = np.linspace(.1, 1., 7)
    tuning = arm.config['load_compensation_preview']
    for sign in (-1., 1.):
        solver = LoadControl(arm, tuning, peak, peak)
        zero = np.zeros(7)
        target = np.clip(plant.q + sign * .04, arm.low, arm.high)
        effort = solver.step((0., plant.q, zero, zero, zero, None, zero, zero),
                             target, zero, np.full(6, 1000.), np.zeros(6))
        assert np.linalg.norm(effort) > .05
        np.testing.assert_array_less(np.abs(effort), peak + 1.e-8)

    plant.dt = .001
    plant.set_reference(plant.q, np.zeros(7))
    plant.local_controller = drive = LoadCompensationDrive(plant, optimize=False)
    plant.external[1] = -5.
    for i in range(1300):
        if i == 1000:
            assert np.linalg.norm(drive.accepted_extra) > .1
            drive.feedback_enabled = False
        plant.step()
    assert drive.hold is None
    np.testing.assert_array_equal(drive.accepted_extra, np.zeros(7))
    assert np.linalg.norm(plant.command) > 1.

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--quick', action='store_true')
    parser.add_argument('--pose', choices=(1, 2, 3), type=int)
    parser.add_argument('--variant', choices=('position', 'compensation', 'optimized'))
    parser.add_argument('--force', default=8., type=float)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    arm = Arm()
    check_saturation_and_timeout(arm)
    records = []
    variants = (args.variant,) if args.variant else ('position', 'compensation', 'optimized')
    poses = (args.pose,) if args.pose is not None else (1, 2, 3)
    trials = ([(2, 0., 'push', 1), (2, .4, 'wrist', 1), (2, .4, 'drag', 1)] if args.quick else
              [(pose, kg, task, sign) for pose in poses for kg in (0., .4)
               for task in ('push', 'wrist', 'drag') for sign in (-1, 1)])
    for pose, kg, task, sign in trials:
        for variant in variants:
            record = run_case(arm, pose, kg, variant, task, sign, args.force)
            records.append(record)
            if args.quick:
                print(json.dumps(record, allow_nan=False), flush=True)
    args.output.write_text(json.dumps(records, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
