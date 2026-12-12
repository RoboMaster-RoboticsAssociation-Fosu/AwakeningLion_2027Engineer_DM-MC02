"""Offline replay of grants and seven-axis closed-loop holds with asynchronous drive feedback."""
import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
from pathlib import Path

import numpy as np
from statics import Arm, JOINT_SPEED_LIMIT_RAD_S
from predicted_impedance import PredictiveImpedance


def setup(arm, lag):
    c = arm.config
    g = c['combined_impedance']
    model = PredictiveImpedance(arm, arm.empty_joint_inertia(), c['cartesian_simulation']['joint_damping_Nms_per_rad'], 'blend', lag)
    return model, np.r_[g['linear_stiffness'],g['angular_stiffness']], np.r_[g['linear_damping'],g['angular_damping']]


def wrist(values):
    if values is None or len(values)!=8 or not np.all(np.isfinite(np.asarray(values,dtype=float))):
        return None
    a = np.array(values[:7],dtype=float)
    a[6] += values[7]
    return a


def replay(path):
    rows = [json.loads(s) for s in Path(path).read_text().splitlines() if s.strip()]
    arm = Arm()
    for key in (r['key'] for r in rows if r.get('event')=='session_start'):
        ticks = [v for r in rows for v in r.get('effort_ticks',[]) if [v['session'],v['epoch']]==key]
        drives = [v for r in rows for v in r.get('drive_samples',[]) if [v['session'],v['epoch']]==key
                  and v['valid_mask']==255 and wrist(v['feedback_torque_nm']) is not None]
        if not ticks:continue
        model,k,d = setup(arm,.04)
        start = ticks[0]['stamp']
        prior = None
        index = 0
        stationary = True
        before,after,errors = [],[],[]
        for tick in ticks:
            stamp = tick['stamp']
            while index<len(drives) and drives[index]['host_received_s']<=tick['host_sent_s']:
                sample=drives[index]
                if (stamp-sample['sample_ms'])&0xffffffff<0x80000000:
                    prior=sample; index+=1
                else:break
            if prior is None:continue
            age=(stamp-prior['sample_ms'])&0xffffffff
            if age>100:continue
            elapsed=((stamp-start)&0xffffffff)*.001
            q,v,rq,rv=(np.asarray(tick[n][:7]) for n in ('q','dq','reference_q','reference_dq'))
            model.horizon=tick['prediction_ms']*.001
            obs=(elapsed-age*.001,wrist(prior['feedback_torque_nm']),np.asarray(prior['position'][:7]),np.asarray(prior['velocity_rad_s'][:7]))
            cmd=model.step(elapsed,q,v,rq,rv,tick['host_reference_s'],k,d,0.,obs,applied=wrist(prior.get('output_nm')))
            recorded=np.asarray(tick['sent'])
            errors.append(abs(cmd-recorded))
            stationary=stationary and np.allclose(rq,ticks[0]['reference_q'],atol=1e-8,rtol=0.) and not rv.any()
            if stationary:
                before.append(recorded); after.append(cmd)
        if before:
            print(json.dumps(dict(epoch=key[1],hold_frames=len(before),paired=len(errors),before_pp=np.ptp(before,axis=0).tolist(),
                after_pp=np.ptp(after,axis=0).tolist(),median_replay_error=np.median(errors,axis=0).tolist())),flush=True)


def simulate(case, field=None, guarded=False):
    pose,kg,scale,lag_ms,action=case
    arm=Arm(); model,k,d=setup(arm,.040)
    near=np.array([-.18,.0102,-.11,.027,-.093,.13,6.27])
    home=near if pose==0 else np.array(arm.config['poses_rad'][pose-1])
    if field:
        home=np.array(field[0]['q'][:7])
    q=home.copy();v=np.zeros(7);reference=home.copy();rv=np.zeros(7)
    _,_,j=arm.fk(home)
    # Low apparent inertia is a sensitivity bracket, not a physical identification.
    # Off-diagonal terms and the 400 g payload couple the seven free coordinates.
    m=scale*np.array([.07,.08,.018,.075,.003,.004,.004])
    coupling=np.sqrt(m)*np.array([.5,1.,-.8,.6,.7,-.8,.5])
    inertia=np.diag(m)+.18*np.outer(coupling,coupling)+kg*j[:3].T@j[:3]
    eye=np.eye(7)
    loss=np.array([3.,4.5,1.20,3.,.16,.20,.22])
    bias=np.array([-.12,-.8,.15,-.23,-.03,-.05,.05])
    base=arm.gravity(q)+kg*9.80665*j[2]+bias
    motor=base.copy();effort=motor.copy();target=motor.copy()
    noise_v=np.array([.002,.006,.003,.005,.008,.008,.025])
    drive_rise=np.array([72.,160.,48.,120.,14.,14.,12.8])
    reports=deque(); cmds=deque(); latest=None
    drive_bounds=arm.config["h7_joint_limits_rad"]
    hard_low=np.array([x if x is not None else -np.inf for x in drive_bounds["lower"]])
    hard_high=np.array([x if x is not None else np.inf for x in drive_bounds["upper"]])
    speed_limit=np.full(7, JOINT_SPEED_LIMIT_RAD_S)
    brake_band=.1*np.array([1.8]*6+[2.])
    overspeed_age=np.zeros(7)
    first_trip=None
    amplitude=[];delay=round(lag_ms/2); dt=.002
    direction=np.array([.025,.045,.04,.04,-.035,.035,.035])
    ref_start=1.;extent=1.0
    index=0
    samples=2500
    if field:
        times=[((entry['stamp']-field[0]['stamp'])&0xffffffff)*.001 for entry in field]
        samples=round((times[-1]+2.)/dt)
    for i in range(samples):
        t=i*dt;ms=round(t*1000)
        # Drive position and velocity use distinct quantizers. Sampling stagger
        # and nonzero velocity LSBs keep a stationary arm from being a trivial test.
        if i%5==0:
            sensed=np.round(q/.0002)*.0002
            speed=np.round(v/.006)*.006+noise_v*np.sin(.79*i+np.arange(7))
            diagnostic=None
            if i%10==0:
                diagnostic=(t,np.round(effort*100.)*.01,sensed.copy(),speed.copy())
            reports.append((ms+delay,t,sensed,speed,diagnostic,motor.copy()))
        while reports and reports[0][0]<=ms:
            _,stamp,mq,mv,obs,applied=reports.popleft()
            if obs is not None:latest=(obs,applied)
            if latest is None:continue
            x=np.clip((stamp-ref_start)/extent,0.,1.) if action=='move' else 0.
            reference=home+direction*x*x*(3.-2.*x)
            rv=direction*6.*x*(1.-x)/extent
            if field:
                while index+1<len(times) and times[index+1]<=stamp:
                    index+=1
                reference=np.array(field[index]['reference_q'][:7])
                rv=np.array(field[index]['reference_dq'][:7]) if stamp<=times[-1] else np.zeros(7)
            model.horizon=lag_ms*.001
            tau=model.step(stamp,mq,mv,reference,rv,stamp,k,d,kg,latest[0],applied=latest[1])
            cmds.append((ms+delay,tau))
        while cmds and cmds[0][0]<=ms:
            _,target=cmds.popleft()
        rise=drive_rise*dt
        goal=target
        if guarded:
            # Reproduce the source's seven joint speed/travel branches at the plant step.
            # This is a numerical drive model; it omits independent link/thermal faults.
            excess=np.maximum(0.,abs(v)-(speed_limit-brake_band))
            fraction=np.minimum(1.,excess/brake_band)
            sign=np.sign(v)
            goal=target-sign*(fraction*np.maximum(0.,sign*target)+2.*excess)
            above=abs(v)>speed_limit
            overspeed_age=np.where(above,overspeed_age+dt,0.)
            travel=((q<hard_low)&(v<-.02))|((q>hard_high)&(v>.02))
            offending=np.flatnonzero(travel|(overspeed_age>.100))
            if len(offending):
                joint=int(offending[0])
                first_trip=dict(joint=joint+1,time_s=t,kind='travel' if travel[joint] else 'speed')
                break
        unload=(abs(goal)<abs(motor)) | (goal*motor<=0)
        slew=np.where(unload,np.maximum(rise,np.minimum(abs(motor),4.*rise)),rise)
        motor+=np.clip(goal-motor,-slew,slew)
        effort+=(-np.expm1(-dt/.018))*(motor-effort)
        _,_,j=arm.fk(q)
        load=arm.gravity(q)+kg*9.80665*j[2]+bias
        friction=.25*arm.motion_feedforward(v,v,0.)[0]
        contact=np.zeros(7)
        if action in ('push','loaded') and 1.<=t<(1.35 if action=='push' else 3.):
            force=np.array([.6,-.4,.5]) if action=='push' else np.array([0.,0.,3.])
            contact=j[:3].T@force
        # Linearly implicit friction keeps numerical integration stable across inertia scales.
        fr_slope=.25*(arm.motion_feedforward(v+.0001,v,0.)[0]-arm.motion_feedforward(v-.0001,v,0.)[0])/.0002
        v+=dt*np.linalg.solve(inertia+dt*eye*(loss+np.maximum(0.,fr_slope)),effort+contact-load-loss*v-friction)
        q+=dt*v
        amplitude.append((q.copy(),v.copy()))
        if np.max(abs(v))>5.:break
    trajectory=np.array(amplitude)
    positions,speed=trajectory[:,0],trajectory[:,1]
    tail=trajectory[-min(len(trajectory),250):]
    # Check physical travel on every sampled position, including small excursions
    # below the firmware's outward-velocity threshold. Continuous joints have no stop.
    clearance=np.minimum(positions-hard_low,hard_high-positions).min(axis=0)
    closest=int(np.argmin(clearance))
    return dict(case=case,completed=len(trajectory)==samples,duration=len(trajectory)*dt,speed_max=abs(speed).max(),
        tail_speed=abs(tail[:,1]).max(),tail_error=abs(tail[:,0]-reference).max(),
        drive_guard=guarded,trip=first_trip,max_speed_ratio=float(np.max(np.abs(speed)/speed_limit)),
        min_hard_margin_rad=float(clearance[closest]),closest_axis=closest+1,
        pitch_margin=positions[:,1].min(),span=np.ptp(positions,axis=0).tolist())


def field_case(args):
    epoch, ticks, scale, delay, guarded = args
    row = simulate((0,0.,scale,delay,'field'), ticks, guarded)
    return dict(epoch=epoch, **row)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('logs',nargs='*')
    ap.add_argument('--coupled',action='store_true')
    ap.add_argument('--field',action='store_true')
    ap.add_argument('--guarded',action='store_true',help='Apply the local drive speed brake and record the first hard hold')
    ok=True
    args=ap.parse_args()
    for path in args.logs:replay(path)
    if args.field:
        cases=[]
        for path in args.logs:
            rows=[json.loads(line) for line in Path(path).read_text().splitlines()]
            ticks=[v for row in rows for v in row.get('effort_ticks',[])]
            for epoch in sorted({v['epoch'] for v in ticks}):
                selected=[v for v in ticks if v['epoch']==epoch]
                cases.extend((epoch,selected,s,d,args.guarded) for s,d in product((.6,1.5),(20,80)))
        with ProcessPoolExecutor(6) as pool:
            for row in pool.map(field_case,cases):
                print(json.dumps(row),flush=True)
                ok &= row["completed"] and row["tail_speed"]<.1 and row["tail_error"]<.05
                if args.guarded: ok &= row["min_hard_margin_rad"] >= 0.
    if args.coupled:
        cases=product((0,1,2,3),(0.,.4),(.6,1.5),(20,80),('hold','move','push','loaded'))
        with ProcessPoolExecutor(6) as pool:
            for row in pool.map(simulate,cases,[None]*128,[args.guarded]*128):
                print(json.dumps(row),flush=True)
                ok &= row["completed"] and row["tail_speed"]<.1 and row["tail_error"]<.05
                if args.guarded: ok &= row["min_hard_margin_rad"] >= 0.
    if not ok: raise SystemExit(1)
