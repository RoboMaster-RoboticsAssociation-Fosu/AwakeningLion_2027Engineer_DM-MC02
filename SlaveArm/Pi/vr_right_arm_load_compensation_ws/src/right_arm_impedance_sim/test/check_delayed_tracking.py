"""Replay the 2026-12-05 lift and signed lateral targets in an independent delayed plant. No ROS node or socket."""
import json
from collections import deque

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from cartesian_model import CartesianPlant
from live_controller import EFFORT_TTL_MS, F, LiveController, Pose, Reference
from statics import Arm

# First valid joint sample and final right_base_link marker from h7_compare_495.
START = np.array([-.0332, .0086, .0502, .006, .0746, .1238, -.0014])
GOAL = np.array([.0831999853, -.0062000002, .3761767149])
ROTATION = Rotation.from_quat([.475806296, .451722980, .531698167, .535585403])


# Joint snapshots and handle targets from h7_compare_14198 and the corrected panel image.
CASES = {
    'lift': (START, GOAL, ROTATION),
    # Measured pre-drag pose and final marker, epoch 1105135.
    'field_lift': (np.array([-.031,.0182,-.0188,.0182,-.0006,.0258,-.013]),
                   np.array([.085399978,-.015900001,.394041777]),
                   Rotation.from_quat([.503290772,.483530641,.499052703,.513656437])),
    'negative_y': (np.array([-.0332,.3168,.009,.4496,.0448,.078,-.014]),
                   np.array([.085600026,-.181884557,.412900001]),
                   Rotation.from_quat([.486383319,.475151539,.510817468,.526049256])),
    'positive_y': (np.array([-.030,.3272,-.0562,.5346,.0448,.0178,-.0146]),
                   np.array([.0905,.2493,.4103]),Rotation.from_euler('xyz',[1.3458,-.0800,1.5215]))
}


def reference_path(arm, initial, target, target_rotation):
    """Continuous bounded IK along the requested TCP path; the fixture models no obstacles."""
    start, mount, _ = arm.fk(initial)
    orientation = Rotation.from_matrix(mount)
    turn = (target_rotation * orientation.inv()).as_rotvec()
    path = [initial.copy()]
    for fraction in np.linspace(.01, 1., 100):
        goal = start + fraction * (target - start)
        rotation = Rotation.from_rotvec(fraction * turn) * orientation
        seed = path[-1]

        def error(q):
            position, matrix, _ = arm.fk(q)
            angle = (Rotation.from_matrix(matrix) * rotation.inv()).as_rotvec()
            return np.r_[position-goal, angle, .0005*(q-seed)]

        solution = least_squares(error, seed, bounds=(arm.low, arm.high),
                                 jac=lambda q: np.vstack((arm.fk(q)[2], .0005*np.eye(7))),
                                 max_nfev=50)
        assert np.linalg.norm(error(solution.x)[:6]) < .0001
        path.append(solution.x)
    return np.array(path)


def run_case(arm, path, target, target_rotation, delay_ms, mass, duration):
    """Run the real effort law with separate measurement, planner and drive clocks."""
    plant = CartesianPlant(arm, 2, mass, mass)
    plant.q = path[0].copy()
    plant.position, plant.rotation, plant.jac = arm.fk(plant.q)
    plant.previous_linear_jac = plant.jac[:3].copy()
    start = plant.position.copy()
    spacing = np.linalg.norm(target-start)/100
    drive = LiveController(plant)
    base = arm.gravity(path[0]) + plant.jac[2]*mass*9.80665
    drive.motor[:7] = drive.base_motor[:7] = base/drive.scale[:7]
    applied = (base, np.zeros(7))

    class DelayedDrive:
        def step(self, plant, gravity):
            return drive.apply_effort(plant, *applied)

    plant.local_controller = DelayedDrive()
    cfg = arm.config['combined_impedance']
    k = (F*6)(*cfg['linear_stiffness'], *cfg['angular_stiffness'])
    d = (F*6)(*cfg['linear_damping'], *cfg['angular_damping'])
    feedback, packets = deque(), deque()
    observation = None
    next_control = next_plan = progress = 0.
    plan_time = last_tick = last_observation = -1.
    sample_stamp = None
    ref_q = path[0].copy()
    peak = hold_speed = extra_peak = oldest = 0.
    last_outside = None
    axis = int(np.argmax(np.abs(target-start)))
    sign = np.sign(target[axis]-start[axis])
    t90 = distance_17s = None
    step_time = 2.
    for tick in range(round(duration/plant.dt)):
        t = tick * plant.dt
        if tick == 50:
            plant.dq[1] += .13  # Repeatable initial disturbance during fixed-target hold.
        measured = drive.motor[:7]*drive.scale[:7]
        measured[6] += drive.motor[7]*drive.scale[7]
        feedback.append((t, plant.q.copy(), plant.dq.copy(), measured,
                         drive.motor[7]*drive.scale[7], drive.release_mask))
        while len(feedback)>1 and feedback[1][0] <= t-delay_ms/2000:
            feedback.popleft()
        if t+1e-9 >= next_control:
            next_control += .010
            stamp, q, speed, measured, jaw, blocked = feedback[0]
            if stamp != last_tick:
                pos, _, _ = arm.fk(q)
                if t+1e-9 >= next_plan:
                    next_plan += .02
                    old_q = ref_q
                    # Emulate the planner's 20 mm local horizon at 50 Hz.
                    if t >= step_time:
                        trial = min(100., progress + .06*.02/spacing)
                        waypoint = start + (target-start)*trial/100
                        if np.linalg.norm(waypoint-pos)<=.020:
                            progress = trial
                    idx = min(int(progress), 99)
                    ref_q = path[idx]+(progress-idx)*(path[idx+1]-path[idx])
                    ref_speed = (ref_q-old_q)/.02
                    ref_p, ref_r, jac = arm.fk(ref_q)
                    ref = Reference(Pose((F*3)(*ref_p), (F*4)(*Rotation.from_matrix(ref_r).as_quat())),
                                    (F*6)(*(jac@ref_speed)), k, d, mass, 0., 0, 0, 0)
                    plan_time = t
                dt = .010 if last_tick<0 else stamp-last_tick
                base = drive.law.calculate(q, speed, ref, ref_speed, plan_time, dt, arm.gravity(q), ref_q)
                if stamp-last_observation >= .020:
                    observation = (round(stamp*1000), measured, q, speed, jaw, blocked)
                    last_observation = stamp
                base, extra = drive.law.observed_efforts(q, speed, ref, base, observation)
                extra_peak = max(extra_peak, max(abs(extra)))
                packets.append((t+delay_ms/2000, stamp, (base.copy(), extra.copy())))
                last_tick = stamp
        while packets and packets[0][0] <= t:
            _, sample_stamp, applied = packets.popleft()
        if sample_stamp is not None:
            oldest = max(oldest, (t-sample_stamp)*1000)
            assert oldest <= EFFORT_TTL_MS+1e-8
        plant.step()
        assert np.all(abs(drive.motor)<=drive.cap+1e-6)
        peak = max(peak, max(abs(plant.dq)))
        if 1 <= t < step_time:
            hold_speed = max(hold_speed, abs(plant.dq[1]))
        travel = sign*(plant.position[axis]-start[axis])
        if t>=step_time and t90 is None and travel>=.9*abs(target[axis]-start[axis]):
            t90=round(t-step_time,3)
        if tick==round((step_time+17.)/plant.dt):
            distance_17s=round(float(1000*travel),2)
        error = np.linalg.norm(plant.position-target)
        angle = (Rotation.from_matrix(plant.rotation)*target_rotation.inv()).magnitude()
        if t>=step_time and (error>.002 or angle>.020):
            last_outside = t
    settled=None
    if last_outside is None or t-last_outside>=.2:
        settled=0. if last_outside is None else round(last_outside-step_time+plant.dt,3)
    return dict(t90_s=t90,travel_17s_mm=distance_17s,delay_ms=delay_ms, mass_kg=mass, max_packet_age_ms=round(oldest,2),
                settled_s=settled, final_mm=round(error*1000,4),
                final_rad=round(angle,6), peak_rad_s=round(float(peak),4),
                hold_pitch1_rad_s=round(float(hold_speed),4), extra_peak_nm=round(float(extra_peak),4))


def release_checked_waypoint(arm, path, mass):
    """Remove a fixture while a lateral waypoint is still applied for the full wire TTL."""
    plant=CartesianPlant(arm,2,mass,mass)
    plant.q=path[0].copy()
    plant.position,plant.rotation,plant.jac=arm.fk(plant.q)
    plant.previous_linear_jac=plant.jac[:3].copy()
    home=plant.position.copy()
    cfg=arm.config['combined_impedance']
    plant.k_target=np.r_[cfg['linear_stiffness'],cfg['angular_stiffness']]
    plant.d_target=np.r_[cfg['linear_damping'],cfg['angular_damping']]
    drive=plant.local_controller=LiveController(plant)
    gravity=arm.gravity(plant.q)
    plant.set_reference(plant.q,np.zeros(7))
    for _ in range(round(.6/plant.dt)):
        drive.step(plant,gravity)
    # Use the same checked-path horizon as the tracing fixture.
    waypoint=next(q for q in path if np.linalg.norm(arm.fk(q)[0]-home)>=.018)
    plant.set_reference(waypoint,np.zeros(7))
    for _ in range(round(2./plant.dt)):
        drive.step(plant,gravity)
    base,extra=(v.copy() for v in drive.packet)
    plant.set_reference(path[0],np.zeros(7))
    step=drive.step
    drive.step=lambda plant,gravity:drive.apply_effort(plant,base,extra)
    peak=0.
    for tick in range(round(8./plant.dt)):
        if tick==round(EFFORT_TTL_MS*.001/plant.dt):
            drive.step=step
        plant.step()
        peak=max(peak,np.max(np.abs(plant.dq)))
        assert np.all(np.abs(drive.motor)<=drive.cap+1e-5)
    assert drive.hold is None and peak<1.4
    return dict(mass_kg=mass,peak_rad_s=float(peak),final_mm=float(np.linalg.norm(plant.position-home)*1000),
                final_rad=float(Rotation.from_matrix(plant.rotation@arm.fk(path[0])[1].T).magnitude()))


if __name__ == '__main__':
    arm = Arm()
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case',choices=CASES,default='lift')
    parser.add_argument('--release',action='store_true',help='Release a checked waypoint after contact preload')
    args=parser.parse_args()
    initial,target,rotation=CASES[args.case]
    path=reference_path(arm,initial,target,rotation)
    if args.release:
        print(json.dumps([release_checked_waypoint(arm,path,mass) for mass in (0.,.4)],indent=2))
        raise SystemExit(0)
    duration=42. if args.case=='lift' else 56.
    rows=[run_case(arm,path,target,rotation,delay,mass,duration) for mass in (0.,.4) for delay in (20,40,80)]
    print(json.dumps(rows,indent=2),flush=True)
    for row in rows:
        assert row['settled_s'] is not None and row['settled_s'] < (39 if args.case=='lift' else 48), row
        assert row['final_mm'] < 2 and row['final_rad'] < .020, row
        assert row['hold_pitch1_rad_s'] < .04 and row['peak_rad_s'] < .5, row
        assert row['extra_peak_nm'] == 0., row
