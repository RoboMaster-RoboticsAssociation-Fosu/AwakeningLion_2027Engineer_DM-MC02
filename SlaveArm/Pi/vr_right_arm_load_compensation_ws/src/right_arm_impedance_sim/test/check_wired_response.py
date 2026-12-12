"""Compare executable board kernels on the same plant and declared synthetic link delay."""
import argparse
import json
import time
from pathlib import Path

import numpy as np
from cartesian_model import CartesianPlant
from delayed_actuator import DelayedActuator, WiredTiming
from pi_controller import WiredPiController as PiController
from scipy.spatial.transform import Rotation
from pi_joint_impedance import Controller as Baseline
from statics import Arm


def bench_timing(name):
    # Aggregate static measurements. The order of jitter and the USB up-link split are scenarios.
    scenarios={'p50':(7,), 'p99':(10,), 'max':(12,), 'jitter':(7,10,7,7,12,7,10)}
    return WiredTiming(tuple(.001*x for x in scenarios[name]))


def tune_profile(kernel, profile):
    if isinstance(profile,dict):
        kernel.set_tuning(*profile['tuning'])
        if 'joint_velocity_damping_Nms_per_rad' in profile:
            kernel.set_joint_velocity_damping(np.asarray(profile['joint_velocity_damping_Nms_per_rad'], dtype=float))
        if 'tracking' in profile:
            kernel.set_tracking(*profile['tracking'])
    elif profile=='soft':
        kernel.set_tuning(.080,.10,.20,.00009,12.)
    elif profile=='balanced':
        kernel.set_tuning(.070,.14,.16,.00007,15.)


def gains_for(arm, profile, damping=1.):
    if isinstance(profile,dict):
        k=np.asarray(profile['k'])
        d=np.asarray(profile['d'])
    elif profile=='default':
        cfg=arm.config['combined_impedance']
        k=np.r_[cfg['linear_stiffness'],cfg['angular_stiffness']]
        d=np.r_[cfg['linear_damping'],cfg['angular_damping']]
    else:
        k=np.array([4940.,4600.,1780.,129.,104.,142.]) * (.45 if profile=='soft' else .65)
        d=np.array([352.3,40.,142.1,.72,1.64,4.])
    return k,damping*d


class Previous(Baseline):
    """Constructor and observation ABI of the archived native controller."""
    def __init__(self,p,delay):
        arm=p.arm
        ratio=abs(p.ratio)
        super().__init__(arm.chain,p.empty_inertia,p.joint_damping,arm.low,arm.high,
                         ratio*p.cap + np.r_[np.zeros(6),arm.config['motor_catalogue']['grip_coordinate_reserve_Nm']],
                         ratio*np.array([36.,160.,48.,120.,14.,14.,6.4]),delay,16.,.035)

    def step(self,t,q,v,rq,rv,rt,k,d,kg,obs):
        return super().step(t,q,v,rq,rv,rt,k,d,kg,*obs,obs[1])


def metrics(arm, variant, pose, axis, sign, delay, mass, mode, damping, *,
            timing=None, profile='default', prediction_ms=None, force_n=30., motion_s=.25):
    p=CartesianPlant(arm,pose,mass,mass)
    p.dt=.001 if timing else .0025
    p.k_target,p.d_target=gains_for(arm,profile,damping)
    p.k=p.k_target.copy(); p.d=p.d_target.copy()
    home=p.q.copy()
    p.set_reference(home,np.zeros(7))
    times=[]
    def make(plant,horizon):
        if prediction_ms is not None:
            horizon=prediction_ms*.001
        kernel=(Previous(plant,horizon) if variant=='old' else
                PiController(arm,p.empty_inertia,p.joint_damping,'blend',horizon))
        tune_profile(kernel,profile)
        class Timed:
            def step(self,*args):
                begin=time.perf_counter_ns()
                output=kernel.step(*args)
                times.append((time.perf_counter_ns()-begin)*1e-6)
                return output
            @property
            def horizon(self): return kernel.horizon
            @horizon.setter
            def horizon(self,value): kernel.horizon=value
            @property
            def can_age_ms(self): return kernel.can_age_ms
            @can_age_ms.setter
            def can_age_ms(self,value): kernel.can_age_ms=value
        return Timed()
    drive=DelayedActuator(p,make,timing)
    drive.sample_period=.005 if variant=='200' else .010
    drive.diagnostic_period=.020 if variant=='old' else drive.sample_period
    drive.latency=delay*.001
    p.local_controller=drive
    # A Cartesian tangent generates the same small, reachable joint reference in each variant.
    twist=np.zeros(6); twist[axis]=sign*(.025 if axis<3 else .10)
    delta=np.linalg.lstsq(p.jac,twist,rcond=.03)[0]
    target=np.clip(home+delta,arm.low,arm.high)
    ref_at=None; first=None; pushed=[]; released=[]; remaining=[]; opposition=[]
    peak_speed=np.zeros(7)
    beyond_target=[]
    hold_at=None
    release_error=[]
    command_changes=[]
    previous_command=None
    goal_position, goal_rotation, _ = arm.fk(target)
    origin=p.position.copy(); gravity=p.command.copy(); start_rotation=p.rotation.copy()
    for i in range(round(2./p.dt)):
        t=i*p.dt
        if mode=='contact':
            p.external[axis]=force_n*sign if .4<=t<.7 else 0.
        elif mode in ('follow','moving-contact','stop-flow') and t>=.4:
            u=np.clip((t-.4)/motion_s,0.,1.)
            # Quintic references have zero velocity and acceleration at each join.
            position=u**3*(10.-15.*u+6.*u*u)
            velocity=30.*u*u*(1.-u)**2/motion_s
            p.set_reference(home+position*(target-home),velocity*(target-home))
            if mode=='moving-contact':
                p.external[(axis+1)%3]=force_n*sign if .48<=t<.58 else 0.
        if mode=='stop-flow' and t>=.6:
            drive.feedback_enabled=False
        p.step()
        peak_speed=np.maximum(peak_speed,np.abs(p.dq))
        if drive.hold is not None and hold_at is None:
            hold_at=t
        if t<.4:
            origin=p.position.copy(); gravity=p.command.copy(); start_rotation=p.rotation.copy()
        elif mode=='contact':
            response=sign*1000*(p.position-origin)[axis]
            (pushed if t<.7 else released).append(response)
            if t>=.7:
                release_error.append(float(1000*np.linalg.norm(p.position-origin)))
            if t<.7:
                dist=sign*force_n*p.jac[axis]
                opposition.append(float(-np.dot(p.command-gravity,dist)/max(1e-10,dist@dist)))
                if first is None and opposition[-1]>=.1: first=round(1000*(t-.4),1)
        else:
            err = (np.linalg.norm(p.position-goal_position) if axis < 3 else
                   Rotation.from_matrix(goal_rotation @ p.rotation.T).magnitude())
            if ref_at is None:
                ref_at = (np.linalg.norm(origin-goal_position) if axis < 3 else
                          Rotation.from_matrix(goal_rotation @ start_rotation.T).magnitude())
            remaining.append(err)
            if axis < 3:
                beyond_target.append(1000 * sign * (p.position[axis] - goal_position[axis]))
            if first is None and err <= max(1e-6, .10*ref_at):
                first=round(1000*(t-.4),1)
            if previous_command is not None:
                command_changes.append(float(np.linalg.norm(p.command-previous_command)))
        previous_command=p.command.copy()
    settled = None
    if remaining and remaining[-1] <= max(1e-6, .10*ref_at):
        last_outside = max((i for i, e in enumerate(remaining) if e > max(1e-6, .10*ref_at)), default=-1)
        settled = round(1000*(last_outside+1)*p.dt, 1)
    release_settled=None
    if release_error:
        band = max(1., .1*max(pushed))
        last_outside = max((i for i,e in enumerate(release_error) if e>band),default=-1)
        if (len(release_error)-last_outside-1)*p.dt>=.1:
            release_settled=round(1000*(last_outside+1)*p.dt,1)
    if not np.isfinite(p.q).all():raise ValueError('nonfinite plant')
    return dict(variant=variant,mode=mode,pose=pose,axis=axis,sign=sign,kg=mass,
                first_ms=first,settled_ms=settled,deflect_mm=max(pushed,default=None),overshoot_mm=max(0.,-min(released)) if released else None,
                follow_overshoot_mm=max(0.,max(beyond_target)) if beyond_target else None,
                peak_speed_rad_s=peak_speed.tolist(),
                release_settled_ms=release_settled,
                command_change_p95_nm=None if not command_changes else float(np.percentile(command_changes,95)),
                hold_at_ms=None if hold_at is None else round(1000*hold_at,1),
                end_error=remaining[-1] if remaining else None,hold=drive.hold is not None,
                compute_p99_ms=round(float(np.percentile(times,99)),4))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--delay-ms',type=float,default=8.)
    parser.add_argument('--mode',choices=['contact','follow','moving-contact','stop-flow'],default='contact')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--variant',choices=['old','100','200'],required=True)
    parser.add_argument('--mass',type=float,default=0.)
    parser.add_argument('--damping',type=float,default=1.)
    parser.add_argument('--force-n',type=float,default=30.)
    parser.add_argument('--motion-s',type=float,default=.25)
    parser.add_argument('--prediction-ms',type=float)
    parser.add_argument('--profile',choices=['default','soft','balanced'],default='default')
    parser.add_argument('--profile-json',type=Path)
    parser.add_argument('--bench-timing',choices=['p50','p99','max','jitter'])
    parser.add_argument('--quick',action='store_true')
    args=parser.parse_args();arm=Arm()
    timing=None
    if args.bench_timing:
        timing=bench_timing(args.bench_timing)
    if timing is None and args.mode=='stop-flow':
        parser.error('stop-flow requires --bench-timing')
    if timing is not None and args.variant!='200':
        parser.error('the measured timing scenarios use the wired 200 Hz controller')
    if not np.isfinite(args.force_n) or args.force_n <= 0:
        parser.error('force must be finite and positive')
    if not np.isfinite(args.motion_s) or args.motion_s <= 0:
        parser.error('motion time must be finite and positive')
    profile=json.loads(args.profile_json.read_text()) if args.profile_json else args.profile
    axes=range(6 if args.mode=='follow' else 3)
    cases=([(2,2,-1),(2,2,1),(3,0,-1),(1,1,1)] if args.quick else
           [(p,a,s) for p in (1,2,3) for a in axes for s in (-1,1)])
    records=[metrics(arm,args.variant,p,a,s,args.delay_ms,args.mass,args.mode,args.damping,
                     timing=timing,profile=profile,prediction_ms=args.prediction_ms,force_n=args.force_n,
                     motion_s=args.motion_s)
             for p,a,s in cases]
    args.output.write_text(json.dumps(dict(delay_ms=args.delay_ms,bench_timing=args.bench_timing,
        profile=profile,damping=args.damping,force_n=args.force_n,motion_s=args.motion_s,records=records),
        allow_nan=False,indent=2)+'\n')
