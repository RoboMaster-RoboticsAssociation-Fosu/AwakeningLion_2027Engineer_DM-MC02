"""Replay a load at a fixed TCP, then remove it without replacing the operator target."""
import argparse
from collections import deque
import json

import numpy as np
from scipy.spatial.transform import Rotation

from cartesian_model import CartesianPlant
from live_controller import F, LiveController, Pose, Reference
from statics import Arm


def push_and_release(arm, pose, mass, delay_ms, axis, force):
    """Run independent feedback, controller and actuator clocks using joint-side efforts."""
    plant=CartesianPlant(arm,pose,mass,mass)
    goal=plant.q.copy()
    origin=plant.position.copy()
    profile=arm.config['combined_impedance']
    reference=Reference(Pose((F*3)(*origin),(F*4)(*Rotation.from_matrix(plant.rotation).as_quat())),
                        (F*6)(),(F*6)(*profile['linear_stiffness'],*profile['angular_stiffness']),
                        (F*6)(*profile['linear_damping'],*profile['angular_damping']),mass,0,1,0,1)
    drive=LiveController(plant)
    support=arm.gravity(goal)+plant.jac[2]*mass*9.80665
    drive.motor[:7]=drive.base_motor[:7]=support/drive.scale[:7]
    command=(support.copy(),np.zeros(7))
    class DelayedDrive:
        def step(self, plant, gravity):
            return drive.apply_effort(plant,*command)
    plant.local_controller=DelayedDrive()
    feedback,packets=deque(),deque()
    next_control=0.
    previous=-1.
    observation=None
    loaded,release=[],[]
    peak_speed=0.
    for tick in range(round(14./plant.dt)):
        t=tick*plant.dt
        plant.external[axis]=force if 1.<=t<4. else 0.
        measured=drive.motor[:7]*drive.scale[:7]
        jaw=drive.motor[7]*drive.scale[7]
        measured[6]+=jaw
        feedback.append((t,plant.q.copy(),plant.dq.copy(),measured,jaw,drive.release_mask))
        while len(feedback)>1 and feedback[1][0]<=t-delay_ms/2000:
            feedback.popleft()
        if t+1e-9>=next_control:
            next_control+=.010
            stamp,q,speed,measured,jaw,mask=feedback[0]
            if stamp!=previous:
                base=drive.law.calculate(q,speed,reference,np.zeros(7),stamp,.010,arm.gravity(q),goal)
                if observation is None or stamp-observation[0]/1000>=.019:
                    observation=(round(stamp*1000),measured,q,speed,jaw,mask)
                base,extra=drive.law.observed_efforts(q,speed,reference,base,observation)
                packets.append((t+delay_ms/2000,base.copy(),extra.copy()))
                previous=stamp
        while packets and packets[0][0]<=t:
            _,base,extra=packets.popleft()
            command=(base,extra)
        plant.step()
        assert np.all(np.abs(drive.motor)<=drive.cap+1.e-5)
        peak_speed=max(peak_speed,float(np.abs(plant.dq).max()))
        error=(plant.position-origin)*1000
        if 3.7<=t<4.:loaded.append(error[axis])
        if t>=4.:release.append(error)
    error=np.asarray(release)
    outside=np.flatnonzero(np.linalg.norm(error,axis=1)>2.)
    settled=((outside[-1]+1)*plant.dt if len(outside) else 0.)
    # Count resolvable crossings rather than noise around the original position.
    signs=np.sign(error[:,axis][np.abs(error[:,axis])>1.])
    return dict(pose=pose,kg=mass,round_trip_ms=delay_ms,axis='XYZ'[axis],applied_N=force,
                deflection_mm=float(np.mean(loaded)),return_to_2mm_s=settled if settled<9.8 else None,
                reversals_outside_1mm=int(np.count_nonzero(np.diff(signs))),
                final_mm=float(np.linalg.norm(error[-1])),peak_rad_s=peak_speed,hold=drive.hold is not None)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pose',type=int,choices=(1,2,3),default=2)
    parser.add_argument('--delay-ms',type=int,choices=(20,40,80),default=80)
    parser.add_argument('--kg',type=float,choices=(0.,.4),default=0.)
    parser.add_argument('--axis',choices='XYZ',default='Z')
    parser.add_argument('--force',type=float,default=3.)
    args=parser.parse_args()
    result=push_and_release(Arm(),args.pose,args.kg,args.delay_ms,'XYZ'.index(args.axis),args.force)
    print(json.dumps(result,indent=2))
    assert not result['hold'] and result['return_to_2mm_s'] is not None, result
