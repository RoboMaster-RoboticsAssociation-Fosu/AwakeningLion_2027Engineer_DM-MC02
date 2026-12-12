"""Compare held-reference recovery from the measured state before the Pitch2 trip."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from cartesian_model import CartesianPlant
from check_wired_response import bench_timing, gains_for, tune_profile
from delayed_actuator import DelayedActuator
from pi_controller import WiredPiController
from statics import Arm


def target_from_log(arm, reference, seed):
    """The historical logger saved TCP reference, so infer one nearby joint solution."""
    position = np.asarray(reference[:3])
    rotation = Rotation.from_quat(reference[3:]).as_matrix()

    def residual(q):
        p, r, _ = arm.fk(q)
        angle = Rotation.from_matrix(rotation @ r.T).as_rotvec()
        return np.r_[p-position, .15*angle, .001*(q-seed)]

    q = least_squares(residual, seed, bounds=(arm.low,arm.high), max_nfev=120).x
    p, r, _ = arm.fk(q)
    return q, float(np.linalg.norm(p-position)), float(Rotation.from_matrix(rotation @ r.T).magnitude())


def compare(trace, timing_name, profile, prediction_ms, start_before_ms):
    rows = trace['samples']
    trip = trace['trip_ms']
    seed = min(rows, key=lambda item: abs(item['stamp']-(trip-start_before_ms)))
    clipped = min(rows, key=lambda item: abs(item['stamp']-(trip-80)))
    reference = seed['last_reference']['pose']
    arm = Arm()
    plant = CartesianPlant(arm, pose=2, payload_kg=0., estimated_kg=0.)
    plant.dt = .001
    plant.q[:] = seed['q'][:7]
    plant.dq[:] = seed['velocity'][:7]
    plant.position, plant.rotation, plant.jac = arm.fk(plant.q,plant.frames)
    plant.previous_linear_jac = plant.jac[:3].copy()
    target, position_m, angle_rad = target_from_log(arm,reference,plant.q)
    plant.set_reference(target,np.zeros(7))
    plant.k_target,plant.d_target = gains_for(arm,profile)
    plant.k,plant.d = plant.k_target.copy(),plant.d_target.copy()

    def make(p, horizon):
        model = WiredPiController(arm,p.empty_inertia,p.joint_damping,'blend',
                                  horizon if prediction_ms is None else .001*prediction_ms)
        tune_profile(model,profile)
        return model

    drive = DelayedActuator(plant,make,bench_timing(timing_name))
    # Seed from the most recent logged H7 command, which precedes the plant state.
    seed_command = np.asarray(seed['command_nm'][:7])
    drive.active_command = seed_command,np.zeros(7)
    drive.motor[:7] = drive.base_motor[:7] = seed_command/drive.scale[:7]
    plant.local_controller = drive
    speeds,errors = [],[]
    for _ in range(1200):
        plant.step()
        speeds.append(plant.dq[3])
        errors.append(np.linalg.norm(plant.position-np.asarray(reference[:3]))*1000)
    after_target = [row for row in rows if row['last_reference'] and
                    np.allclose(row['last_reference']['pose'],reference,atol=1e-7)]
    actual_peak = max(np.linalg.norm(np.asarray(row['actual'][:3])-reference[:3])*1000
                      for row in after_target if row['actual'] is not None)
    receipt = clipped['mode']
    stale_applied = clipped['command_nm'][3]
    requested, sent = (clipped['ros_effort'][name][3] for name in ('requested','sent'))
    return dict(session=trace['session'],epoch=trace['epoch'],seed_relative_ms=seed['stamp']-trip,
                inferred_reference_position_error_mm=position_m*1000,
                inferred_reference_orientation_error_rad=angle_rad,
                observed=dict(reported_peak_tcp_error_mm=actual_peak,trip_speed_rad_s=trace['trip_speed_rad_s'],
                              diagnostic_age_ms=clipped['stamp']-receipt['time_ms'],
                              diagnostic_pitch2_nm=stale_applied,requested_pitch2_nm=requested,
                              sent_pitch2_nm=sent,effective_slew_window_ms=(sent-stale_applied)/120.*1000),
                simulation=dict(profile=profile,timing=timing_name,
                                pitch2_min_rad_s=min(speeds),hold=drive.hold is not None,
                                peak_tcp_error_mm=max(errors),final_tcp_error_mm=errors[-1]))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace',type=Path)
    parser.add_argument('--profile',choices=['default','soft','balanced'],default='default')
    parser.add_argument('--timing',choices=['p50','p99','max','jitter'],default='jitter')
    parser.add_argument('--prediction-ms',type=float)
    parser.add_argument('--start-before-ms',type=int,default=285)
    parser.add_argument('--output',type=Path)
    args = parser.parse_args()
    with args.trace.open(encoding='utf-8') as source:
        result = compare(json.load(source),args.timing,args.profile,args.prediction_ms,args.start_before_ms)
    report = json.dumps(result,indent=2,allow_nan=False)+'\n'
    if args.output:
        args.output.write_text(report,encoding='utf-8')
    else:
        print(report,end='')
