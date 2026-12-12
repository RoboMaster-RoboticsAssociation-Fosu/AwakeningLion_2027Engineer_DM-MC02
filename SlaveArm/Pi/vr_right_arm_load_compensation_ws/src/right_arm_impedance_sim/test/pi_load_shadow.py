"""Run the Pi load controller on fresh bridge observations without sending commands."""
import argparse
import json
from pathlib import Path
import time
from urllib.request import urlopen

import numpy as np
from bench_pi_load_control import NativeArm, summary
from reference_load_control import LoadControl


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('share', type=Path)
    parser.add_argument('library', type=Path)
    parser.add_argument('--frames', type=int, default=300)
    args = parser.parse_args()
    arm = NativeArm(args.share, args.library)
    cfg = arm.config
    motors = cfg['motor_catalogue']
    ratios = np.abs(cfg['motor_signed_ratio'][:7])
    peak = ratios * motors['peak_Nm'][:7]
    continuous = ratios * motors['rated_Nm'][:7]
    peak[-1] -= motors['grip_coordinate_reserve_Nm']
    continuous[-1] -= motors['grip_coordinate_reserve_Nm']
    tuning = cfg['load_compensation_preview']
    controller = LoadControl(arm, tuning, peak, continuous)
    gains = tuning['gains']
    k = np.r_[gains['linear_stiffness'], gains['angular_stiffness']]
    d = np.r_[gains['linear_damping'], gains['angular_damping']]
    elapsed = []
    applied = np.zeros(7)
    anchor = None
    session = stamp = None
    deadline = time.monotonic() + max(12., args.frames * .06)
    while len(elapsed) < args.frames and time.monotonic() < deadline:
        with urlopen('http://127.0.0.1:8080/api/arm', timeout=1.) as reply:
            snapshot = json.load(reply)
        f = snapshot.get('feedback') or {}
        if (snapshot.get('usb_feedback_live') and f.get('valid_mask', 0) & 127 == 127 and
                f.get('motion_feedback_mask', 0) & 127 == 127):
            current = f['time_ms']
            generation = f['session']
            measured = np.asarray(f['position'][:7], dtype=float)
            velocity = np.asarray(f['velocity_rad_s'][:7], dtype=float)
            motor = np.asarray(f['feedback_torque_nm'][:7], dtype=float)
            if np.isfinite(np.r_[measured, velocity, motor]).all() and (generation != session or current != stamp):
                if generation != session or current < stamp or current - stamp > 150:
                    controller.reset()
                    anchor = measured.copy()
                session, stamp = generation, current
                # Disabled drives have no active positional target or applied
                # additive effort. Give the shadow computation a local anchor.
                ref = np.asarray(f['applied_target'][:7], dtype=float) if f['flags'] & 1 else anchor
                if not np.isfinite(ref).all():
                    ref = anchor
                begin = time.perf_counter_ns()
                gravity = arm.gravity(measured)
                candidate = controller.step(
                    (current * .001, measured, velocity, applied, applied, None, gravity, motor),
                    ref, np.zeros(7), k, d)
                elapsed.append((time.perf_counter_ns() - begin) * 1.e-6)
                if not np.isfinite(candidate).all():
                    raise RuntimeError('Non-finite proposed effort')
        time.sleep(.002)
    if len(elapsed) != args.frames:
        raise RuntimeError(f'Only {len(elapsed)} valid fresh frames were available')
    print(json.dumps({'session': session, 'last_device_ms': stamp, 'fresh_feedback_frames': len(elapsed),
                      'compute': summary(elapsed), 'h7_enabled_at_last_sample': bool(f['flags'] & 1)}, indent=2))


if __name__ == '__main__':
    main()
