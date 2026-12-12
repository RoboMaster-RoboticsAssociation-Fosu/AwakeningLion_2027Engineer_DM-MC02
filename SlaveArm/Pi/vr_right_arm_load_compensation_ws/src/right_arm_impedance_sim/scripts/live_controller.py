"""Run the firmware Cartesian law on the simulated plant's independent feedback."""
import ctypes as ct
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from ament_index_python.packages import get_package_prefix
from statics import JOINT_SPEED_LIMIT_RAD_S, PACKAGE

from acceptance_clock import EFFORT_TTL_MS
F=ct.c_float
class Pose(ct.Structure):
    _fields_=[('p',F*3),('quat',F*4)]
class Reference(ct.Structure):
    _fields_=[('pose',Pose),('twist',F*6),('k',F*6),('d',F*6),('mass',F),('opening',F),
              ('epoch',ct.c_uint32),('stamp',ct.c_uint32),('revision',ct.c_uint32)]
class Controller(ct.Structure):
    _fields_=[('equilibrium',Pose),('twist',F*6),('posture',F*7),('k',F*6),('d',F*6),
              ('effort',F*7),('payload_support',F*7),('braking',ct.c_uint8),('lead',ct.c_bool),('static_error',F*6)]


class EffortLaw:
    """One controller instance per real or simulated arm, in generalized joint coordinates."""
    def __init__(self,arm):
        self.arm=arm
        self.lib=ct.CDLL(str(Path(get_package_prefix(PACKAGE))/'lib'/PACKAGE/'libmeasured_gravity.so'))
        ptr=ct.POINTER(F)
        self.lib.ArmTcp_CheckedJointEffort.argtypes=[ct.POINTER(Controller)]+[ptr]*8+[F,ptr,ptr,ptr,ct.POINTER(ct.c_uint8)]
        self.lib.ArmTcp_CheckedJointEffort.restype=None
        self.lib.ArmTcp_ImpulseLimit.argtypes=[ct.c_uint,F,F,F,F]
        self.lib.ArmTcp_ImpulseLimit.restype=F
        self.lib.ArmTcp_ResetHeld.argtypes=[ct.POINTER(Controller),ptr]
        self.lib.ArmTcp_ResetHeld.restype=None
        self.lib.ArmTcp_StepHeld.argtypes=[ct.POINTER(Controller),ct.POINTER(Reference)]+[ptr]*6+[F,F]
        self.lib.ArmTcp_StepHeld.restype=ct.c_bool
        self.scale=(F*8)(*arm.config['motor_signed_ratio'])
        self.cap=(F*8)(*arm.config['motor_catalogue']['peak_Nm'])
        self.lo=(F*7)(*arm.low)
        self.hi=(F*7)(*arm.high)
        self.speed=(F*7)(*([JOINT_SPEED_LIMIT_RAD_S] * 7))
        inertia=np.asarray(arm.config['commissioning_inertia_kg_m2'],dtype=np.float32)
        if inertia.shape!=(7,) or not np.isfinite(inertia).all() or np.any(inertia<=0):
            raise ValueError('试验惯量必须包含七个有限的正数')
        self.inertia=(F*7)(*inertia)
        self.budget=(F*7)()
        self.limited=(ct.c_uint8*7)()
        self.ctrl=None

    def reset(self,q):
        self.ctrl=Controller()
        self.lib.ArmTcp_ResetHeld(ct.byref(self.ctrl),(F*7)(*q))
        self.pitch_band=0.
        self.pitch_low=0.
        self.previous_speed=np.zeros(7)
        self.previous_reference_at=None
        self.feedforward=np.zeros(7)
        self.friction_reference=np.zeros(7)
        self.friction_credit=np.zeros(7)
        self.contact_stamp=None
        self.contact_anchor=None
        self.idle_residual=None
        self.bias_payload=None
        self.wrist_sample=None
        self.contact_age=np.zeros(7)
        self.contact_sign=np.zeros(7)
        self.extra=np.zeros(7)
        self.contact_demand=np.zeros(7)

    def contact_effort(self,q,dq,ref,base,observation):
        """Use independent motor observations to qualify additional spring preload.
        Only the drive-side releasable component uses the local reaction horizon.
        Legacy or missing telemetry always selects the ordinary free-motion command.
        """
        self.extra.fill(0.)
        self.contact_demand.fill(0.)
        if not observation:
            self.contact_stamp=None
            self.contact_anchor=None
            self.idle_residual=None
            self.contact_age.fill(0.)
            return self.extra
        stamp,measured,obs_q,obs_dq,jaw,blocked=observation
        q=np.asarray(q); dq=np.asarray(dq)[:7]
        measured=np.asarray(measured,dtype=float); obs_q=np.asarray(obs_q); obs_dq=np.asarray(obs_dq)
        if (measured.shape!=(7,) or not np.isfinite(np.r_[measured,obs_q,obs_dq,jaw]).all()):
            return self.contact_effort(q,dq,ref,base,None)
        pos,rotation,jac=self.arm.fk(q)
        error=np.r_[np.asarray(ref.pose.p)-pos,
                    (Rotation.from_quat(ref.pose.quat)*Rotation.from_matrix(rotation).inv()).as_rotvec()]
        spring=jac.T @ (np.asarray(self.ctrl.k)*error)
        self.contact_demand[:]=spring
        support=self.arm.gravity(q)+np.asarray(self.ctrl.payload_support)
        free=np.asarray(base)-support
        direction=np.sign(spring)
        # Direction-specific remaining drive headroom after gravity, load and differential jaw.
        mc=np.abs(np.asarray(self.scale)[:7])*np.asarray(self.cap)[:7]
        drive=np.array(base,copy=True); drive[6]-=jaw
        room=np.maximum(0.,mc-direction*drive)
        budget=np.asarray(self.budget)
        quiet=(np.abs(dq)<.04)&(np.abs(obs_dq)<.04)&(np.abs(obs_q-q)<.004)
        need=self.ctrl.lead & (direction*free>0.) & (np.abs(spring)>budget) & ((np.asarray(self.limited)&3)==0)
        delta=0 if self.contact_stamp is None else (stamp-self.contact_stamp)&0xffffffff
        # Anchor measured static friction/model offset during a quiet, unloaded reference.
        if self.bias_payload!=ref.mass:
            self.idle_residual=None
            self.bias_payload=ref.mass
            self.wrist_sample=None
            self.contact_age.fill(0.)
        # Learn the idle bias only with the operator reference actually at the TCP.
        # A moving governor may remain below its lead limit while already loading a fixture.
        at_reference=np.linalg.norm(error[:3])<.001 and np.linalg.norm(error[3:])<.005
        if at_reference and np.all(quiet) and not np.any(self.contact_age):
            self.idle_residual=measured-support
        if self.idle_residual is None:return self.extra
        observed=measured-support-self.idle_residual
        aligned=(direction*observed>np.maximum(.015,.45*budget))
        quiet &= np.array([not (blocked & (1<<i)) for i in range(7)])
        valid=quiet & need & aligned
        # A lightly loaded slow wrist can look blocked while the shoulder is
        # still advancing. Qualify stationary preload against the displacement
        # of the observed arm over the entire existing 120 ms window.
        # Two counts of the 1/5000 rad joint-position field allow quantization.
        if (delta>100 or self.contact_anchor is None or
                np.max(np.abs(obs_q-self.contact_anchor)) > 2/5000 + 1e-12):
            self.contact_anchor=obs_q.copy()
            self.contact_age.fill(0.)
            delta=0
        self.contact_age[~valid | (direction!=self.contact_sign)]=0.
        if stamp!=self.contact_stamp:
            self.contact_age[valid]+=min(delta,100)*.001 if delta<=100 else 0.
            self.contact_stamp=stamp
            self.contact_sign=direction
        # 8 ms maximum CAN feedback age, plus a model allowance for sending and
        # actuator response. The latter and the minimum inertia need bench identification.
        impulse_room=np.maximum(0.,np.asarray(self.inertia)*(.40-np.abs(dq))/.012-np.abs(free))
        amount=np.minimum.reduce([room,impulse_room,np.maximum(0.,np.abs(spring)-direction*free)])
        self.extra[:]=np.where(valid & (self.contact_age>=.12),direction*amount,0.)
        return self.extra

    def observed_efforts(self,q,dq,ref,base,observation):
        """Allocate the requested ROS spring and damping using observed load on Roll2.

        A load opposing the wrist can consume most of its free-motion allowance.
        A filtered motor balance admits some of the outstanding restoring request.
        Static preload retains its separate existing drive release rule.
        """
        self.wrist_credit=0.
        preload=self.contact_effort(q,dq,ref,base,observation)
        if observation is None or self.idle_residual is None:
            self.wrist_sample=None
            return base,preload
        stamp,measured,angles,speeds,_,_=observation
        axis=4  # Roll2 is independent of the differential jaw drive.
        speed=speeds[axis]
        if self.wrist_sample is None:
            self.wrist_sample=(stamp,speed,0.)
            return base,preload
        last,old_speed,load=self.wrist_sample
        seconds=((stamp-last)&0xffffffff)*.001
        horizon=EFFORT_TTL_MS*.001
        if seconds>horizon:
            self.wrist_sample=None
            return base,preload
        if seconds>0.:
            friction,_=self.arm.motion_feedforward(speeds,speeds,0.)
            gravity=self.arm.gravity(angles)[axis]+self.ctrl.payload_support[axis]
            residual=(measured[axis]-self.idle_residual[axis]-gravity-friction[axis]
                      -self.inertia[axis]*(speed-old_speed)/seconds)
            load+=(residual-load)*seconds/(.060+seconds)
            self.wrist_sample=(stamp,speed,load)
        # Only the settled planner target receives this allowance. The full
        # spring/damping request, motor peak and one-packet impulse bound all apply.
        if (any(abs(v)>1.e-6 for v in ref.twist) or (self.limited[axis]&7)!=4 or preload[axis]!=0.):
            return base,preload
        sign=np.sign(self.contact_demand[axis])
        clearance=(self.hi[axis]-q[axis]) if sign>0. else (q[axis]-self.lo[axis])
        free=base[axis]-self.arm.gravity(q)[axis]-self.ctrl.payload_support[axis]
        if clearance<.03 or sign*free<=0.:
            return base,preload
        request=min(abs(self.contact_demand[axis]),sign*self.ctrl.effort[axis])-sign*free
        velocity_room=max(0.,self.speed[axis]-max(.40,sign*dq[axis]))
        # The old packet may continue after contact disappears. Charge both the
        # ordinary dynamic command and the extra against one shared impulse limit.
        combined=self.lib.ArmTcp_ImpulseLimit(axis,self.scale[axis],self.inertia[axis],
                                             self.speed[axis]-sign*dq[axis],horizon)
        impulse_room=min(.80*self.inertia[axis]*velocity_room/horizon,combined-sign*free)
        motor_room=abs(self.scale[axis])*self.cap[axis]-sign*base[axis]
        credit=max(0.,min(.70*sign*load,request,impulse_room,motor_room))
        if credit==0.:
            return base,preload
        command=base.copy()
        self.wrist_credit=sign*credit
        command[axis]+=self.wrist_credit
        return command,preload

    def calculate(self,q,dq,ref,reference_speed,reference_at,dt,gravity,reference_q=None):
        if self.ctrl is None:
            self.reset(q)
        qa,va=(F*7)(*q),(F*7)(*dq)
        # A dropped sample does not advance the reference governor by a long open-loop step.
        if not self.lib.ArmTcp_StepHeld(ct.byref(self.ctrl),ct.byref(ref),qa,va,self.lo,self.hi,
                                    self.speed,self.inertia,EFFORT_TTL_MS*.001,min(dt,.010)):
            raise ValueError('实测状态或阻抗参考无效')
        # Acceleration is the difference between planner samples on the planner clock.
        # Several faster feedback ticks may share the same reference.
        if reference_at!=self.previous_reference_at:
            delta=0. if self.previous_reference_at is None else reference_at-self.previous_reference_at
            friction_speed=np.asarray(reference_speed)
            # Near a held waypoint the planner speed can be zero while the arm
            # still needs breakaway torque. Use the checked waypoint only when
            # all Cartesian axes have a restoring spring. This term can request
            # at most the fitted friction, inside the ordinary motion budget.
            if reference_q is not None and all(gain>0 for gain in ref.k):
                error=np.asarray(reference_q)-q
                error[6]=np.arctan2(np.sin(error[6]),np.cos(error[6]))
                # Redundant joint solutions can differ at the same TCP. Fade only
                # the position-based breakaway term as the checked TCP is reached;
                # the planner velocity still supplies normal moving friction.
                position,rotation,_=self.arm.fk(q)
                turn=(Rotation.from_quat(ref.pose.quat)*Rotation.from_matrix(rotation).inv()).magnitude()
                extent=max(np.linalg.norm(np.asarray(ref.pose.p)-position)/.012,turn/.08)
                friction_speed=friction_speed+min(1.,extent)**2*error/.30
            friction,inertia=self.arm.motion_feedforward(reference_speed,self.previous_speed,delta,
                                                        friction_speed=friction_speed)
            self.friction_reference=friction
            self.feedforward=friction+inertia
            self.previous_speed=np.array(reference_speed,copy=True)
            self.previous_reference_at=reference_at
        self.ctrl.effort[:]=np.asarray(self.ctrl.effort)+self.feedforward
        # Bench trace 22651 shows a 12–13 Hz Pitch1 torque oscillation. Reject it
        # before motor/travel protection; DC restoring effort and gravity pass.
        # Tustin integrators follow the measured interval and reset with the session.
        if dt>0.:
            a=np.tan(np.pi*12.4*min(dt,.020))
            raw=self.ctrl.effort[1]
            band=(self.pitch_band+a*(raw-self.pitch_low))/(1.+1.2*a+a*a)
            low=self.pitch_low+a*band
            self.pitch_band,self.pitch_low=2.*band-self.pitch_band,2.*low-self.pitch_low
            self.ctrl.effort[1]=raw-1.2*band
        checked=(F*7)(*reference_q) if reference_q is not None and all(k>0 for k in ref.k) else None
        total=(F*7)()
        self.lib.ArmTcp_CheckedJointEffort(ct.byref(self.ctrl),(F*8)(*gravity,0),qa,va,self.lo,self.hi,
                                    self.scale,self.cap,self.inertia,EFFORT_TTL_MS*.001,checked,total,self.budget,self.limited)
        values=np.array(total)
        self.friction_credit.fill(0.)
        if checked is not None:
            # Only observed sliding towards a collision-checked waypoint qualifies.
            # At rest, reversal, braking or a nearby endpoint all motor effort
            # again uses the ordinary free-motion allowance.
            speed=np.asarray(dq)[:7]
            gap=np.asarray(reference_q)-q
            gap[6]=np.arctan2(np.sin(gap[6]),np.cos(gap[6]))
            sliding,_=self.arm.motion_feedforward(speed,speed,0.)
            request=np.asarray(self.ctrl.effort)
            direction=np.sign(request)
            budget=np.asarray(self.budget)
            horizon=EFFORT_TTL_MS*.001
            clearance=np.where(direction>0.,np.asarray(self.hi)-q,q-np.asarray(self.lo))
            eligible=((gap*speed>0.) & (np.abs(gap)>np.abs(speed)*horizon+.002) &
                      (direction*sliding>0.) & (direction*self.friction_reference>0.) &
                      (clearance>.01+np.abs(speed)*horizon) & ((np.asarray(self.limited)&7)==4))
            braking=np.array([bool(self.ctrl.braking & (1<<i)) for i in range(7)])
            amount=np.minimum.reduce([.70*np.abs(sliding),np.abs(self.friction_reference),2.*budget,
                                      np.maximum(0.,np.abs(request)-budget)])
            self.friction_credit[:]=np.where(eligible & ~braking,direction*amount,0.)
            values+=self.friction_credit
        if not np.isfinite(values).all():
            raise ValueError('关节力矩无效')
        return values


class LiveController:
    """Simulation has its own state. No measured angles are fed back after admission."""
    def __init__(self,p):
        self.law=EffortLaw(p.arm)
        self.cap=np.array(p.arm.config['motor_catalogue']['peak_Nm'])
        self.scale=np.array(p.arm.config['motor_signed_ratio'])
        self.reset(p)

    def reset(self,p):
        self.law.reset(p.q)
        self.ctrl=self.law.ctrl
        self.motor=np.r_[p.arm.gravity(p.q),0.]/self.scale
        self.hold=None
        self.base_motor=self.motor.copy()
        self.release_mask=0
        self.sim_clock=0.
        self.speed_limits=np.asarray(self.law.speed,dtype=float)
        self.speed_band=np.array([1.8]*6+[2.])*0.100
        self.over_speed_s=np.zeros(7)
        self.observation=None
        self.grip=0.

    def step(self,p,gravity):
        ref=Reference(Pose((F*3)(*p.target_p),(F*4)(*Rotation.from_matrix(p.target_r).as_quat())),
            (F*6)(*p.reference_twist),(F*6)(*p.k_target),(F*6)(*p.d_target),p.estimate,0.,1,0,1)
        try:
            joint=self.law.calculate(p.q,p.dq,ref,p.posture_speed,p.reference_time,p.dt,gravity,p.posture)
        except ValueError:
            if self.hold is None:
                self.hold=p.q.copy()
        if self.hold is not None:
            joint=gravity+12*(self.hold-p.q)-2*p.dq
        # Simulated motor feedback belongs to this plant; the host cannot see fixture contact.
        measured=self.motor[:7]*self.scale[:7]
        measured[6]+=self.motor[7]*self.scale[7]
        self.sim_clock+=p.dt
        stamp=int(self.sim_clock*1000)
        # Sample observations on a 20 ms diagnostics clock, retaining a single coherent frame.
        if self.observation is None or stamp-self.observation[0]>=20:
            self.observation=(stamp,measured,p.q.copy(),p.dq.copy(),self.motor[7]*self.scale[7],self.release_mask)
        joint,extra=self.law.observed_efforts(p.q,p.dq,ref,joint,self.observation if self.hold is None else None)
        self.packet=(joint.copy(),extra.copy())
        return self.apply_effort(p,joint,extra)

    def guard_effort(self,p,joint,extra):
        """Apply the drive policy for the existing hardware-comparison simulator."""
        # Model the local drive response separately from the ROS spring target.
        over=np.abs(p.dq)>self.speed_limits
        self.over_speed_s=np.where(over,self.over_speed_s+p.dt,0.)
        if self.hold is None and np.any(self.over_speed_s>=.100+p.dt-1.e-9):
            self.hold=p.q.copy()
        if self.hold is not None:
            joint=p.arm.gravity(p.q)+12*(self.hold-p.q)-2*p.dq
            extra=np.zeros(7)
        else:
            excess=np.maximum(0.,np.abs(p.dq)-(self.speed_limits-self.speed_band))
            direction=np.sign(p.dq)
            joint=joint-direction*(np.minimum(1.,excess/self.speed_band)*
                                  np.maximum(0.,direction*joint)+2.*excess)
        return joint,extra

    def apply_effort(self,p,joint,extra):
        """Drive tick, also used to replay a packet in flight after external release."""
        rise=np.array([36,160,48,120,14,14,6.4,6.4])*p.dt
        joint,extra=self.guard_effort(p,joint,extra)
        # Allocate the achievable jaw first, as on the board.
        target=np.clip(np.r_[joint,self.grip]/self.scale,-self.cap,self.cap)
        def slewed(goal,current,step):
            unloading=(np.abs(goal)<np.abs(current))|(goal*current<=0.)
            step=np.where(unloading,np.maximum(step,np.minimum(np.abs(current),4*step)),step)
            return current+np.clip(goal-current,-step,step)
        self.base_motor[7]=slewed(target[7],self.base_motor[7],rise[7])
        target[6]=np.clip((joint[6]-self.base_motor[7]*self.scale[7])/self.scale[6],-self.cap[6],self.cap[6])
        self.base_motor[:7]=slewed(target[:7],self.base_motor[:7],rise[:7])
        for i in range(7):
            if extra[i]==0.:self.release_mask &= ~(1<<i)
            elif abs(p.dq[i])>=.04:self.release_mask |= 1<<i
        guarded=np.array([bool(self.release_mask&(1<<i)) for i in range(7)])
        requested=np.clip(self.base_motor[:7]+extra/self.scale[:7],-self.cap[:7],self.cap[:7])
        self.motor[:7]=np.where((extra==0.)|guarded,self.base_motor[:7],
                                self.motor[:7]+np.clip(requested-self.motor[:7],-rise[:7],rise[:7]))
        self.motor[7]=self.base_motor[7]
        generalized=self.motor[:7]*self.scale[:7]
        generalized[6]+=self.motor[7]*self.scale[7]
        return generalized
