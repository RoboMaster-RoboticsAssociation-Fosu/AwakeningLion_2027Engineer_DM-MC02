"""Use native joint-space impedance with the installed measured model and joint limits."""
import numpy as np
from pi_joint_impedance import Controller
from pi_wired_impedance import Controller as WiredKernel


class PiController(Controller):
    def __init__(self, arm, inertia, damping, variant, horizon, bandwidth=16., observer_s=.035):
        if variant != 'blend':
            raise ValueError('Unsupported impedance model')
        ratio=np.abs(arm.config['motor_signed_ratio'][:7])
        rates=ratio*np.array([36.,160.,48.,120.,14.,14.,6.4])
        super().__init__(arm.chain,inertia,damping,arm.low,arm.high,
                         ratio*arm.config['motor_catalogue']['peak_Nm'][:7],rates,
                         horizon,bandwidth,observer_s)

    def step(self,t,q,v,ref_q,ref_v,ref_at,k,d,mass,obs,*,applied=None):
        return super().step(t,q,v,ref_q,ref_v,ref_at,k,d,mass,*obs[:4],obs[1] if applied is None else applied)


class WiredPiController(WiredKernel):
    """Bind the wired kernel to a model and the selected impedance tuning."""
    def __init__(self, arm, inertia, damping, variant, horizon, bandwidth=16., observer_s=.035, *, tuning=None):
        if variant != 'blend':
            raise ValueError('Unsupported impedance model')
        ratio=np.abs(arm.config['motor_signed_ratio'][:7])
        rates=ratio*np.array([36.,160.,48.,120.,14.,14.,6.4])
        catalogue=arm.config['motor_catalogue']
        peak=ratio*np.array(catalogue['peak_Nm'][:7])
        continuous=ratio*np.array(catalogue['rated_Nm'][:7])
        for limit in (peak,continuous):
            limit[-1]-=catalogue['grip_coordinate_reserve_Nm']
        self.can_age_ms=None
        super().__init__(arm.chain,inertia,damping,arm.low,arm.high,peak,continuous,rates,horizon)
        if tuning is None:
            tuning = arm.config['wired_tuning']
        self.set_tuning(tuning['observer_time_s'],tuning['residual_weight'],tuning['feedback_weight'],
                        tuning['mpc_velocity_weight_s2'],tuning['mpc_torque_change_weight'])
        joint_velocity_damping = tuning.get('joint_velocity_damping_Nms_per_rad')
        if joint_velocity_damping is not None:
            self.set_joint_velocity_damping(np.asarray(joint_velocity_damping, dtype=float))
        tracking=tuning.get('tracking')
        if tracking is not None:
            self.set_tracking(tracking['stiffness_scale'],tracking['damping_scale'],
                              tracking['feedback_weight'],tracking['release_s'])

    def step(self,t,q,v,ref_q,ref_v,ref_at,k,d,mass,obs,*,applied=None):
        stamp, measured, oq, ov = obs
        source_times=np.full(7,stamp,dtype=float)
        if self.can_age_ms is not None:
            ages=np.asarray(self.can_age_ms,dtype=float)
            source_times=t-.001*ages[:7]
            source_times[6]=t-.001*max(ages[6],ages[7])
        return super().step(t,q,v,ref_q,ref_v,ref_at,k,d,mass,stamp,measured,oq,ov,
                            measured if applied is None else applied,source_times)
