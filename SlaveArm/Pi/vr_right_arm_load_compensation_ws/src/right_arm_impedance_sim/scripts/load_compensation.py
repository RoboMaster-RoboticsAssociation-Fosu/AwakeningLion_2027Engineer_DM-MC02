"""Cartesian load compensation layered over a joint-position drive."""
from collections import deque

import numpy as np

from acceptance_clock import EFFORT_TTL_MS
from delayed_actuator import WiredTiming
from live_controller import LiveController
from load_control import LoadControl, RedundantPosture
from statics import G


class LoadCompensationDrive(LiveController):
    """Local PD and feedforward with a separately timed Cartesian correction."""

    def __init__(self, plant, *, compensate=True, optimize=True, timing=None):
        self.compensate = compensate
        self.optimize = optimize and compensate
        self.timing = timing if timing is not None else WiredTiming()
        cfg = plant.arm.config
        self.cfg = cfg['load_compensation_preview']
        ratio = np.asarray(cfg['motor_signed_ratio'][:7])
        # MIT gains are motor-side in ArmTask. The joint-side gain scales
        # by the transmission ratio twice, once for angle and once for torque.
        self.kp = ratio**2 * np.asarray(self.cfg['motor_kp'])
        self.kd = ratio**2 * np.asarray(self.cfg['motor_kd'])
        catalogue = cfg['motor_catalogue']
        self.peak = abs(ratio) * catalogue['peak_Nm'][:7]
        self.sustained = abs(ratio) * catalogue['rated_Nm'][:7]
        for limit in (self.peak, self.sustained):
            limit[-1] -= catalogue['grip_coordinate_reserve_Nm']
        self.period = .001 * np.asarray(cfg['motor_update_ms'])
        self.period[6:] = max(self.period[6:])
        super().__init__(plant)

    def reset(self, plant):
        super().reset(plant)
        self.accepted_extra = np.zeros(7)
        self.requested_extra = np.zeros(7)
        self.feedback_queue = deque()
        self.command_queue = deque()
        self.feedback_enabled = True
        self.sample_count = 0
        self.outer_active = False
        self.last_source = None
        self.approved_request = np.zeros(7)
        self.next_sample = 0.
        self.elapsed = 0.
        self.fault = ''
        self.stopped = True
        self.reference = plant.q.copy()
        self.reference_speed = np.zeros(7)
        self.adapted = None
        self.previous_nominal_v = np.zeros(7)
        self.reference_stamp = None
        self.friction = self.inertia = np.zeros(7)
        self.last_base = np.zeros(7)
        self.load_wrench = np.zeros(6)
        self.host = LoadControl(plant.arm, self.cfg, self.peak, self.sustained) if self.compensate else None
        self.posture = RedundantPosture(plant.arm, self.sustained, self.cfg) if self.optimize else None
        support = plant.arm.gravity(plant.q) + plant.estimate * G * plant.jac[2]
        self.motor[:7] = self.base_motor[:7] = support / self.scale[:7]
        self.can_output = self.motor.copy()
        self.next_can = np.zeros(8)

    def local_terms(self, q, velocity, nominal_v, previous_v, reference_dt, gravity, payload, com_tool, arm):
        """Match the ordinary joint-position, measured gravity and trajectory feedforward paths."""
        _, rotation, jac = arm.fk(q)
        linear = jac[:3] + np.cross(jac[3:].T, rotation @ com_tool).T
        support = gravity + payload * G * linear[2]
        if reference_dt is not None:
            self.friction, self.inertia = arm.motion_feedforward(nominal_v, previous_v, reference_dt)
        joint_error = self.reference - q
        base = support + self.friction + self.inertia + self.kp * joint_error + self.kd * (
            self.reference_speed - velocity)
        return support, base

    def host_step(self, plant, sample):
        """Compute bounded position correction, an integrator state and a redundant reference."""
        t = sample[0]
        dt = .005 if self.host.last_stamp is None else t - self.host.last_stamp
        nominal = plant.posture if plant.posture is not None else plant.q
        self.requested_extra = self.host.step(sample, nominal, plant.posture_speed, plant.k_target, plant.d_target)
        self.load_wrench = self.host.wrench.copy()
        if self.posture is None:
            reference, rate_offset = nominal, np.zeros(7)
        else:
            reference, rate_offset = self.posture.update(
                t, dt, nominal, self.host.bias, payload=plant.estimate,
                com_tool=plant.com_tool, fingers=plant.fingers, contacts=plant.self_contacts)
        adapted = nominal.copy(), reference - nominal, rate_offset
        return adapted, self.requested_extra.copy()

    def step(self, plant, gravity):
        """Run immediate local PD and consume only arrived outer-loop commands."""
        now = self.elapsed
        outer_active = self.compensate and plant.posture_allowed and self.hold is None
        if outer_active != self.outer_active:
            self.outer_active = outer_active
            self.next_sample = now
            if not outer_active:
                # Explicit joint moves and home use the ordinary position law.
                # Discard commands still in flight before the next owner starts.
                self.feedback_queue.clear()
                self.command_queue.clear()
                self.last_source = None
                self.adapted = None
                self.host.reset()
                self.load_wrench.fill(0.)
                self.requested_extra.fill(0.)
                self.approved_request.fill(0.)
                self.accepted_extra.fill(0.)
                if self.posture is not None:
                    self.posture.reset()
        nominal = plant.posture if plant.posture is not None else plant.q
        self.reference = nominal.copy()
        self.reference_speed = plant.posture_speed.copy()
        if self.adapted is not None:
            original, offset, rate_offset = self.adapted
            # Do not replay an offset the planner has already incorporated
            # into its new nominal hold pose while this packet was in flight.
            rebased = np.clip(((nominal - original) @ offset) / max(1.e-12, offset @ offset), 0., 1.)
            self.reference += (1. - rebased) * offset
            self.reference_speed += (1. - rebased) * rate_offset
        reference_dt = None
        previous_v = self.previous_nominal_v
        if self.reference_stamp != plant.reference_time:
            reference_dt = 0. if self.reference_stamp is None else plant.reference_time - self.reference_stamp
            self.reference_stamp = plant.reference_time
            self.previous_nominal_v = plant.posture_speed.copy()
        support, base = self.local_terms(plant.q, plant.dq, plant.posture_speed, previous_v,
                                        reference_dt, gravity, plant.estimate, plant.com_tool, plant.arm)
        self.last_base = base
        if self.outer_active:
            if now + 1.e-9 >= self.next_sample:
                self.next_sample += .005
                if self.feedback_enabled:
                    sample = (now, plant.q.copy(), plant.dq.copy(), self.accepted_extra.copy(),
                              self.approved_request.copy(), self.last_source, support.copy(), base.copy())
                    self.feedback_queue.append((now + self.timing.feedback_to_pi, self.sample_count, sample))
                    self.sample_count += 1
            while self.feedback_queue and self.feedback_queue[0][0] <= now + 1.e-9:
                _, frame, sample = self.feedback_queue.popleft()
                stamp = sample[0]
                if now - stamp <= EFFORT_TTL_MS * .001:
                    adapted, effort = self.host_step(plant, sample)
                    delay = self.timing.sample_to_can[frame % len(self.timing.sample_to_can)]
                    self.command_queue.append((max(now, stamp + delay - .001), stamp, adapted, effort))
            waiting = deque()
            arrived_extra = self.accepted_extra
            for due, stamp, adapted, effort in self.command_queue:
                if due > now + 1.e-9:
                    waiting.append((due, stamp, adapted, effort))
                elif ((self.last_source is None or stamp > self.last_source)
                      and now - stamp <= EFFORT_TTL_MS * .001):
                    self.last_source = stamp
                    self.adapted, self.approved_request = adapted, effort
            self.command_queue = waiting
            if self.last_source is not None:
                if now - self.last_source > EFFORT_TTL_MS * .001:
                    self.host.reset()
                    self.load_wrench.fill(0.)
                    self.requested_extra.fill(0.)
                    self.adapted = None
                    arrived_extra = np.zeros(7)
                else:
                    arrived_extra = self.approved_request
            self.accepted_extra = np.clip(arrived_extra, np.minimum(0., -self.peak-base),
                                          np.maximum(0., self.peak-base))
        plant.saturated[:] = (np.abs(base + self.accepted_extra) > self.peak)
        had_hold = self.hold is not None
        self.apply_effort(plant, base + self.accepted_extra, np.zeros(7))
        if self.hold is not None:
            self.accepted_extra.fill(0.)
            if not had_hold:
                axis = int(np.argmax(self.over_speed_s))
                self.fault = f'驱动超速（轴 {axis + 1}，{plant.dq[axis]:.2f} rad/s）'
        due = now + 1.e-9 >= self.next_can
        self.can_output[due] = self.motor[due]
        self.next_can[due] += self.period[due]
        torque = self.can_output * self.scale
        torque[6] += torque[7]
        self.stopped = np.max(np.abs(plant.dq)) < .04
        self.elapsed += plant.dt
        return torque[:7]

    def recovery_ready(self):
        """Allow the existing simulator to re-arm from stationary feedback."""
        return self.hold is not None and self.stopped and self.feedback_enabled

    def recover(self, plant):
        """Discard obsolete compensation and references on re-arm."""
        self.reset(plant)
