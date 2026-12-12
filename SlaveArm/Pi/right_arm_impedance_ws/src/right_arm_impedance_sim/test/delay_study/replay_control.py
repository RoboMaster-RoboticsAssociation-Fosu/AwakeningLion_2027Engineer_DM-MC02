"""Run numerical plants with frozen native ROS references and timestamped feedback/effort packets."""
import argparse, hashlib, json, math, os
from collections import deque
from copy import copy
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from cartesian_model import CartesianPlant
from live_controller import F, LiveController, Pose, Reference
from statics import Arm
from predicted_impedance import PredictiveImpedance
from acceptance_clock import AcceptanceClock

DIRECTIONS=dict(zip(('x','y','z','rx','ry','rz'), np.eye(6)))
DIRECTIONS['mixed']=np.array([1,-1,1,-1,1,1])/np.sqrt(3.)

def start(arm,pose):
    base=np.array(arm.config['poses_rad'])
    if pose<=3:return base[pose-1]
    i,j=((0,1),(1,2),(2,0))[pose-4]
    return .64*base[i]+.36*base[j]

def run(arm,cfg):
    pose,axis,sign,kg=cfg['case']
    home=start(arm,pose)
    arm=copy(arm);arm.config=dict(arm.config,poses_rad=[home,*arm.config['poses_rad'][1:]])
    plant=CartesianPlant(arm,1,kg,kg)
    drive=LiveController(plant)
    g=arm.config['combined_impedance']
    k=np.r_[g['linear_stiffness'],g['angular_stiffness']]
    d=np.r_[g['linear_damping'],g['angular_damping']]
    plant.k[:]=plant.k_target[:]=k;plant.d[:]=plant.d_target[:]=d
    begin=1.
    pos,rot,j=arm.fk(home); goal=pos.copy();target=Rotation.from_matrix(rot)
    rq=home.copy();rv=np.zeros(7);ref_t=0.;idx=0
    path=[];pb=.002;rb=.020
    if cfg['mode']=='motion':
        src=Path(cfg['path'])
        raw=src.read_bytes();trace=json.loads(raw);path=trace['references']
        if not np.allclose(home,trace['home']) or not path:raise ValueError(src)
        goal=np.array(trace['goal']);target=Rotation.from_quat(trace['quaternion'])
        pb=trace['position_band'];rb=trace['orientation_band']
        # Compute planner-only timing from the exact reference stream used by both laws.
        xyz,rr,_=arm.fk(home)
        tref90=None
        for at,q,_ in path:
            xp,rm,_=arm.fk(q)
            if np.linalg.norm(xp-goal)<=pb and (Rotation.from_matrix(rm)*target.inv()).magnitude()<=rb:
                tref90=at;break
    else: raw=b'';tref90=None
    support=arm.gravity(home)+kg*9.80665*j[2]
    drive.motor[:7]=drive.base_motor[:7]=support/drive.scale[:7]
    applied=(support.copy(),np.zeros(7))
    class Receiver:
        def step(self,p,gravity):return drive.apply_effort(p,*applied)
    plant.local_controller=Receiver()
    control=cfg['control']
    horizon=cfg.get('horizon',cfg['rtt'])*.001
    learn_delay=cfg.get('estimate',False)
    clock_fit=AcceptanceClock()
    if learn_delay:horizon=.040
    if control not in ('existing','standalone'):
        law=PredictiveImpedance(arm,plant.empty_inertia,plant.joint_damping,control,horizon,cfg.get('w',16.),cfg.get('obs_s',.035))
    if control=='standalone':del plant.local_controller
    plant_arm=copy(arm)
    def friction(v,prev,dt):
        f,m=arm.motion_feedforward(v,prev,dt);return cfg.get('friction',1.)*f,m
    plant_arm.motion_feedforward=friction
    plant.arm=plant_arm;plant.empty_inertia*=cfg.get('inertia',1.)
    feed=deque(); packets=deque()
    # Board samples remain on the board timebase; the host sees only arrivals.
    fast_next=0.;diag_next=0.;latest=None;obs=None;command_stamp=None;send_stamp=None
    empty=np.zeros(7); external=sign*DIRECTIONS.get(axis,np.zeros(6))*np.array([3,3,3,.2,.2,.2])
    ref=None;inside=t90=None;off=[];swings=[];peak=0.;motorpeak=0.;expiries=0
    dt=plant.dt
    duration=13. if cfg['mode']=='motion' else 11.
    previous_twist=np.zeros(6)
    variation=np.zeros(2)
    peak_acceleration=np.zeros(2)
    peak_twist=np.zeros(2)
    overshoot=np.zeros(2)
    displacement=goal-pos
    rotation_vector=(target*Rotation.from_matrix(rot).inv()).as_rotvec()
    travel=[np.linalg.norm(displacement),np.linalg.norm(rotation_vector)]
    axes=[direction/max(length,1.e-10) for direction,length in zip((displacement,rotation_vector),travel)]
    sample_index=0
    jitter=cfg.get('sample_intervals') or [.010]
    jitter_start=cfg.get('sample_offset',0)
    while plant.steps*dt<duration:
        t=plant.steps*dt
        delay=cfg['rtt']*.001
        if cfg.get('vary'):
            delay=.05+.03*np.sin(2*np.pi*t/2.4)
        sensor=delay*cfg.get('sensor_fraction',.5)
        dispatch=delay-sensor
        if cfg['mode']=='force':plant.external[:]=external if begin<=t<4. else 0.
        changed=False
        while idx<len(path) and path[idx][0]<=t-begin+1.e-10:
            at,angles,vel=path[idx];rq=np.asarray(angles);rv=np.asarray(vel);ref_t=begin+at;changed=True;idx+=1
        if path and idx==len(path) and np.any(rv) and t>begin+path[-1][0]+.021:
            rv=np.zeros(7);ref_t=t;changed=True
        if changed or ref is None:
            rp,rr,rj=arm.fk(rq)
            ref=Reference(Pose((F*3)(*rp),(F*4)(*Rotation.from_matrix(rr).as_quat())),
                (F*6)(*(rj@rv)),(F*6)(*k),(F*6)(*d),kg,0.,1,0,1)
            plant.set_reference(rq,rv)
        if t+1e-10>=fast_next:
            fast_next+=jitter[(sample_index+jitter_start)%len(jitter)]
            sample_index+=1
            torque=drive.motor[:7]*drive.scale[:7];jaw=drive.motor[7]*drive.scale[7];torque[6]+=jaw
            q=plant.q.copy();v=plant.dq.copy()
            if cfg.get('quantized'):
                q=np.round(q*5000)/5000;v=np.round(v*1000)/1000;torque=np.round(torque*100)/100
            if t+1e-10>=diag_next:
                diag_next+=.020
                diag=(t,torque,q,v,jaw,drive.release_mask,command_stamp)
            else:diag=None
            feed.append((t+sensor,t,q,v,diag))
        fresh=False
        while feed and feed[0][0]<=t+1e-9:
            arrival,stamp,q,v,diag=feed.popleft();latest=(stamp,q,v);fresh=True
            if diag is not None:
                obs=diag[:6]
                origin=diag[6]
                if learn_delay and origin is not None and control not in ('existing','standalone'):
                    clock_fit.observe(round(1000*diag[0]),round(1000*origin),round(1000*origin),10.)
                    law.horizon=.001*clock_fit.estimate_ms
        if fresh and obs is not None and control!='standalone':
            stamp,q,v=latest;elapsed=.01 if send_stamp is None else stamp-send_stamp
            if control=='existing':
                base=drive.law.calculate(q,v,ref,rv,ref_t,elapsed,arm.gravity(q),rq)
                diag=(round(obs[0]*1000),*obs[1:])
                base,extra=drive.law.observed_efforts(q,v,ref,base,diag)
            else:
                base=law.step(stamp,q,v,rq,rv,ref_t,k,d,kg,obs[:4]);extra=empty
            packets.append((t+dispatch,stamp,(base.copy(),extra.copy())))
            send_stamp=stamp
        while packets and packets[0][0]<=t+1e-9:
            _,stamp,command=packets.popleft()
            if t-stamp<=.100+1e-9:command_stamp=stamp;applied=command
        if command_stamp is not None and t-command_stamp>.100+1e-9 and drive.hold is None:
            drive.hold=plant.q.copy();expiries+=1
        plant.step()
        twist=plant.jac@plant.dq
        peak_twist=np.maximum(peak_twist,[np.linalg.norm(twist[:3]),np.linalg.norm(twist[3:])])
        delta=twist-previous_twist
        step=np.array([np.linalg.norm(delta[:3]),np.linalg.norm(delta[3:])])
        variation+=step
        peak_acceleration=np.maximum(peak_acceleration,step/dt)
        previous_twist=twist
        peak=max(peak,np.max(abs(plant.dq)));motorpeak=max(motorpeak,np.max(abs(drive.motor)/drive.cap))
        error=plant.position-goal;angle=(Rotation.from_matrix(plant.rotation)*target.inv()).as_rotvec()
        if cfg['mode']=='motion' and t>=begin:
            projected=[a@e if distance>1.e-8 else 0. for a,e,distance in zip(axes,(error,angle),travel)]
            overshoot=np.maximum(overshoot,projected)
        if cfg['mode']=='force' and 3.7<=t<4.:off.append(np.r_[error,angle])
        if cfg['mode']=='force' and t>=4.:swings.append(np.r_[error,angle])
        since=begin if cfg['mode']=='motion' else 4.
        if t>=since:
            en=np.linalg.norm(error);an=np.linalg.norm(angle)
            if t90 is None and en<=pb and an<=rb:t90=t+dt-since
            if en<.002 and an<.020:
                if inside is None:inside=t+dt-since
            else:inside=None
        if cfg['mode']=='motion' and inside is not None and t+dt-begin-inside>=.45 and idx>=len(path):break
    if inside is not None and t+dt-since-inside<.45:inside=None
    offset=(1000*np.mean(off,axis=0)).tolist() if off else None
    rev=None
    if swings:
        v=np.array(swings)*1000
        def crossings(data,band):
            a=np.sign(data[abs(data)>band]);return int(np.count_nonzero(np.diff(a)))
        rev=[crossings(v[:,i],1 if i<3 else 10) for i in range(6)]
    return dict(case=cfg['case'],mode=cfg['mode'],rtt=cfg['rtt'],control=control,estimated_ms=clock_fit.estimate_ms if learn_delay else None,
        path_hash=hashlib.sha256(raw).hexdigest() if path else None,planner_t90=tref90,
        t90=t90,settled=inside,offset=offset,crossings=rev,peak_speed=peak,
        tcp_speed_variation=variation.tolist(),peak_tcp_acceleration=peak_acceleration.tolist(),
        peak_twist=peak_twist.tolist(),overshoot_mm_mrad=(1000*overshoot).tolist() if path else None,
        motor_fraction=motorpeak,hold=drive.hold is not None,expiries=expiries)

if __name__=='__main__':
    import sys
    print(json.dumps(run(Arm(),json.loads(sys.argv[1]))))
