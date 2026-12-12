"""Torque execution, sampled joint sensing, and two separate delay queues for ROS preview."""
import os
from collections import deque
from dataclasses import dataclass

import numpy as np

from acceptance_clock import AcceptanceClock, EFFORT_TTL_MS
from live_controller import LiveController
from predicted_impedance import PredictiveImpedance
from statics import AXES


if os.getenv('ARM_IMPEDANCE_GRANT') and os.getenv('ARM_IMPEDANCE_IPC_PORT'):
    from pi_controller import WiredPiController as PredictiveImpedance
elif os.getenv('ARM_IMPEDANCE_GRANT'):
    from pi_controller import PiController as PredictiveImpedance


@dataclass(frozen=True)
class WiredTiming:
    """Offline H7-clock delays in seconds; USB up-link subdivision is a sensitivity input."""
    sample_to_can: tuple[float, ...] = (.007,)
    feedback_to_pi: float = .002
    drive_sample_ages: tuple[float, ...] = (.002,.002,.001,.001,.001,.001,.001)


class DelayedActuator(LiveController):
    """The planner sees measured joints. Only signals delivered by a queue reach the controller."""

    def __init__(self, plant, estimator_factory=None, timing=None):
        self.estimator_factory = estimator_factory
        self.timing = timing
        super().__init__(plant)

    def reset(self, plant):
        super().reset(plant)
        self.elapsed = 0.
        self.next_sample = 0.
        self.next_diagnostic = 0.
        self.accepted_source = None
        self.observation = None
        self.feedback_queue = deque()
        self.effort_queue = deque()
        self.active_command = None
        self.feedback_history = deque()
        self.frame_count = 0
        self.feedback_enabled = True
        self.can_output = None
        self.fault = ''
        self.stopped = False
        wired = bool(os.getenv('ARM_IMPEDANCE_IPC_PORT'))
        self.sample_period = .005 if wired else .010
        self.diagnostic_period = self.sample_period if wired else .020
        # The board shadow uses a provisional wired delay until a bench trace is available.
        self.latency = .001 * float(os.environ.get("ARM_BENCH_RTT_MS", "8" if wired else "80"))
        self.clock_fit = AcceptanceClock()
        if self.timing is not None:
            if (not self.timing.sample_to_can or len(self.timing.drive_sample_ages)!=7 or
                    min(self.timing.drive_sample_ages)<0 or self.timing.feedback_to_pi<0 or
                    min(self.timing.sample_to_can)<self.timing.feedback_to_pi or plant.dt>.001):
                raise ValueError('Invalid wired timing or plant integration interval')
            self.sample_period = .005
            initial_prediction = float(np.median(self.timing.sample_to_can))
        else:
            initial_prediction = .001 * self.clock_fit.estimate_ms
        if self.estimator_factory is not None:
            self.estimator = self.estimator_factory(plant, initial_prediction)
            return
        self.estimator = PredictiveImpedance(
            plant.arm, plant.empty_inertia, plant.joint_damping, "blend",
            initial_prediction, bandwidth=16.,
        )

    def step(self, plant, gravity):
        now = self.elapsed
        if self.active_command is None:
            support = gravity + plant.estimate * 9.80665 * plant.jac[2]
            self.active_command = support.copy(), np.zeros(7)
            self.motor[:7] = self.base_motor[:7] = support / self.scale[:7]

        if self.timing is not None:
            return self.step_wired(plant)

        if now + 1e-9 >= self.next_sample:
            self.next_sample += self.sample_period
            q, velocity = plant.q.copy(), plant.dq.copy()
            observation = None
            if now + 1e-9 >= self.next_diagnostic:
                self.next_diagnostic += self.diagnostic_period
                torque = self.motor[:7] * self.scale[:7]
                torque[6] += self.motor[7] * self.scale[7]
                observation = now, torque, q, velocity, self.accepted_source
            self.feedback_queue.append((now + self.latency/2, now, q, velocity, observation))

        latest = None
        while self.feedback_queue and self.feedback_queue[0][0] <= now + 1e-9:
            _, stamp, q, velocity, observation = self.feedback_queue.popleft()
            latest = stamp, q, velocity
            if observation is not None:
                self.observation = observation[:4]
                if observation[4] is not None:
                    source_ms = round(1000 * observation[4])
                    self.clock_fit.observe(round(1000 * stamp), source_ms, source_ms, self.sample_period*1000.)
                    self.estimator.horizon = .001 * self.clock_fit.estimate_ms

        if latest is not None and self.observation is not None:
            stamp, q, velocity = latest
            equilibrium = plant.posture if plant.posture is not None else q
            torque = self.estimator.step(
                stamp, q, velocity, equilibrium, plant.posture_speed, plant.reference_time,
                plant.k_target, plant.d_target, plant.estimate, self.observation,
            )
            self.effort_queue.append((now + self.latency/2, stamp, torque))

        while self.effort_queue and self.effort_queue[0][0] <= now + 1e-9:
            _, stamp, torque = self.effort_queue.popleft()
            if now - stamp <= EFFORT_TTL_MS * .001 + 1e-9:
                self.accepted_source = stamp
                self.active_command = torque, np.zeros(7)
        if self.accepted_source is not None and now - self.accepted_source > EFFORT_TTL_MS * .001 + 1e-9 and self.hold is None:
            self.hold = plant.q.copy()

        self.elapsed += plant.dt
        self.packet = self.active_command
        return self.apply_effort(plant, *self.active_command)

    def step_wired(self, plant):
        """Deliver age-aligned feedback, then hold the newest effort until its CAN update."""
        now, timing = self.elapsed, self.timing
        if self.can_output is None:
            self.can_output = self.motor.copy()
            self.can_due = np.zeros(8)
            self.can_period = .001 * np.asarray(plant.arm.config['motor_update_ms'])
            self.can_period[6:8] = max(self.can_period[6:8])
        measured = self.can_output * self.scale
        measured[6] += measured[7]
        self.feedback_history.append((now, plant.q.copy(), plant.dq.copy(), measured[:7]))
        cutoff = now - max(timing.drive_sample_ages) - plant.dt
        while len(self.feedback_history) > 1 and self.feedback_history[1][0] <= cutoff:
            self.feedback_history.popleft()

        if now + 1e-9 >= self.next_sample:
            self.next_sample += self.sample_period
            if self.feedback_enabled:
                rows = [next((row for row in reversed(self.feedback_history) if row[0] <= now-age+1e-9),
                             self.feedback_history[0]) for age in timing.drive_sample_ages]
                observed = tuple(np.array([row[col][axis] for axis, row in enumerate(rows)])
                                 for col in (1, 2, 3))
                ages = [1000*(now-row[0]) for row in rows]
                self.feedback_queue.append((now + timing.feedback_to_pi, now, observed, ages, self.frame_count))
                self.frame_count += 1

        latest = None
        while self.feedback_queue and self.feedback_queue[0][0] <= now + 1e-9:
            latest = self.feedback_queue.popleft()
        if latest is not None and self.hold is None:
            _, stamp, (q, velocity, torque), ages, frame = latest
            self.estimator.can_age_ms = [*ages, ages[-1]]
            observation = stamp - .001*max(ages), torque, q, velocity
            equilibrium = plant.posture if plant.posture is not None else q
            command = self.estimator.step(stamp, q, velocity, equilibrium, plant.posture_speed,
                                          plant.reference_time, plant.k_target, plant.d_target,
                                          plant.estimate, observation)
            # The event is when the effort becomes eligible for the next CAN slot.
            # Subtract the modeled half-slot residence from the end-to-end scenario.
            delay = timing.sample_to_can[frame % len(timing.sample_to_can)]
            due = max(now, stamp + delay - .001)
            self.effort_queue.append((due, stamp, command))

        waiting = deque()
        for due, stamp, command in self.effort_queue:
            if due > now + 1e-9:
                waiting.append((due, stamp, command))
            elif ((self.accepted_source is None or stamp > self.accepted_source) and
                  now - stamp <= .001*EFFORT_TTL_MS):
                self.accepted_source = stamp
                self.active_command = command, np.zeros(7)
        self.effort_queue = waiting
        if self.hold is None and self.accepted_source is not None and now-self.accepted_source > .001*EFFORT_TTL_MS:
            self.hold = plant.q.copy()
            self.fault = '源反馈超时'
        self.packet = self.active_command
        self.apply_effort(plant, *self.active_command)
        if self.hold is not None and not self.fault:
            axis=int(np.argmax(self.over_speed_s))
            self.fault = f'{AXES[axis]} 超速（{plant.dq[axis]:.2f} rad/s）'
        self.stopped = bool(np.max(np.abs(plant.dq))<.04)
        due = now + 1e-9 >= self.can_due
        self.can_output[due] = self.motor[due]
        self.can_due[due] += self.can_period[due]
        self.elapsed += plant.dt
        output = self.can_output * self.scale
        output[6] += output[7]
        return output[:7]

    def recovery_ready(self):
        return self.hold is not None and self.stopped and self.feedback_enabled

    def recover(self, plant):
        self.reset(plant)
