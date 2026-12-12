"""Host-side Cartesian load compensation independent of ROS and the motor driver."""
import numpy as np
import osqp
from scipy import sparse
from scipy.spatial.transform import Rotation

from statics import G

WRENCH_SCALE = np.array([1., 1., 1., .20, .20, .20])


def pose_error(goal_p, goal_r, actual_p, actual_r):
    """Return TCP translation and shortest rotation error in base axes."""
    return np.r_[goal_p - actual_p, Rotation.from_matrix(goal_r @ actual_r.T).as_rotvec()]


class WrenchAllocator:
    """Project the Cartesian request onto the available joint torque envelope."""

    def __init__(self):
        # Work in newtons and torque divided by a 0.20 m characteristic length.
        self.scale = WRENCH_SCALE
        self.qp_solves = 0
        self.solver = osqp.OSQP()
        self.solver.setup(P=sparse.eye(6, format='csc'), q=np.zeros(6),
                          A=sparse.csc_matrix(np.ones((7, 6))), l=-np.ones(7), u=np.ones(7),
                          verbose=False, eps_abs=1.e-5, eps_rel=1.e-5, max_iter=160)

    def solve(self, jac, requested, lower, upper):
        """Return a feasible, direction-aware correction in Newtons and N m."""
        mapping = jac.T * self.scale
        desired = requested / self.scale
        # The common unlimited case needs no solver or matrix update.
        demand = mapping @ desired
        if np.all(demand >= lower) and np.all(demand <= upper):
            return requested.copy()
        self.qp_solves += 1
        self.solver.update(q=-desired, Ax=mapping.ravel(order='F'), l=lower, u=upper)
        result = self.solver.solve(raise_error=False)
        if result.info.status_val not in (1, 2) or not np.isfinite(result.x).all():
            # Zero is feasible. Keep the requested direction when the solver
            # stops before convergence instead of using an unchecked iterate.
            fraction = 1.
            for torque, lo, hi in zip(demand, lower, upper, strict=True):
                if torque > hi:
                    fraction = min(fraction, hi / torque)
                elif torque < lo:
                    fraction = min(fraction, lo / torque)
            return requested * fraction
        allocated = result.x * self.scale
        # OSQP uses finite numerical tolerances. Contract toward feasible zero.
        fraction = 1.
        for torque, lo, hi in zip(jac.T @ allocated, lower, upper, strict=True):
            if torque > hi:
                fraction = min(fraction, hi / torque)
            elif torque < lo:
                fraction = min(fraction, lo / torque)
        return allocated * fraction


class RedundantPosture:
    """Move the joint reference along the seven-axis self-motion manifold."""

    def __init__(self, arm, sustained, config):
        self.arm = arm
        self.sustained = sustained
        self.config = config
        self.offset = np.zeros(7)
        self.reference_seed = None
        self.target_seed = None
        self.next_search = 0.
        self.capacity = 0.
        self.nominal_capacity = 0.

    def exact_pose(self, q, position, rotation):
        """Project a nearby joint candidate back to the required six-dimensional pose."""
        for _ in range(5):
            p, r, jac = self.arm.fk(q)
            error = pose_error(position, rotation, p, r)
            if np.linalg.norm(error) < getattr(self.arm, 'kinematics_tolerance', 1.e-8):
                return (q, jac) if np.all(q >= self.arm.low) and np.all(q <= self.arm.high) else None
            q = q + np.linalg.lstsq(jac, error, rcond=1.e-5)[0]
        return None

    def capacity_at(self, q, jac, direction, payload_com, payload):
        """Return directional headroom and peak sustained motor utilization."""
        _, rotation, _ = self.arm.fk(q)
        linear = jac[:3] + np.cross(jac[3:].T, rotation @ payload_com).T
        support = self.arm.gravity(q) + payload * G * linear[2]
        torque = jac.T @ direction
        room = np.where(torque >= 0., self.sustained - support, self.sustained + support)
        multiplier = max(0., float(np.min(np.divide(room, np.abs(torque),
                                                    out=np.full(7, np.inf), where=np.abs(torque) > 1.e-9))))
        return multiplier, float(np.max(np.abs(support + torque) / self.sustained))

    def update(self, t, dt, reference, direction, *, payload, com_tool, fingers, contacts=None):
        """Update the posture reference, then verify the short interpolated segment."""
        p, r, nominal_jac = self.arm.fk(reference)
        # Work with an absolute configuration. The planner can rebase its
        # nominal joint target at clutch release without moving the TCP.
        seed = reference if self.reference_seed is None else self.reference_seed
        nearby = self.exact_pose(seed, p, r)
        current, jac = nearby if nearby is not None else (reference, nominal_jac)
        self.offset = current - reference
        mode = self.config
        demand = np.linalg.norm(direction / WRENCH_SCALE)
        if t >= self.next_search:
            self.next_search = t + mode['posture_search_period_s']
            # This normalized score balances leverage against needless joint
            # travel, and fades continuously as the correction disappears.
            weight = demand / (1. + demand)
            tangent = np.linalg.svd(jac, full_matrices=True)[2][-1]
            best = current
            best_score = -np.inf
            for option in (current, reference, current - tangent * mode['posture_search_step_rad'],
                           current + tangent * mode['posture_search_step_rad']):
                candidate = self.exact_pose(option, p, r)
                if candidate is None:
                    continue
                q, candidate_jac = candidate
                if contacts is not None and contacts.clear_fraction(
                        np.r_[current, fingers], np.r_[q, fingers]) < 1.:
                    continue
                capacity, load = self.capacity_at(q, candidate_jac, direction, com_tool, payload)
                # Only a persistent demand should move the elbow. A nearby
                # pose with lower maximum utilization and more directional
                # headroom wins without chasing force transients on release.
                margin_cost = 0. if np.isinf(capacity) else 1. / (1. + capacity)**2
                motion_cost = mode['posture_distance_cost'] * np.sum((q-current)**2)
                score = -weight * (load**2 + margin_cost) - motion_cost
                if score > best_score:
                    best_score, best = score, q
            self.target_seed = best
        target = self.exact_pose(self.target_seed, p, r) if self.target_seed is not None else None
        target_q = target[0] if target is not None else current
        change = -np.expm1(-dt / mode['posture_smoothing_s']) * (target_q - current)
        # Fade secondary motion as the held Cartesian reaction approaches zero.
        # Demand is the scaled wrench norm in newton-equivalent units.
        speed = mode['posture_speed_rad_s'] * demand / (mode['posture_speed_scale_N'] + demand)
        change *= min(1., dt * speed / max(1.e-12, np.linalg.norm(change)))
        candidate = self.exact_pose(current + change, p, r)
        if candidate is not None and (contacts is None or
                contacts.clear_fraction(np.r_[current, fingers],
                                                   np.r_[candidate[0], fingers]) == 1.):
            q, jac = candidate
        else:
            q = current
        change = q - current
        self.reference_seed = q.copy()
        self.offset = q - reference
        capacity, _ = self.capacity_at(q, jac, direction, com_tool, payload)
        nominal_capacity, _ = self.capacity_at(reference, nominal_jac, direction, com_tool, payload)
        self.capacity = capacity * demand if np.isfinite(capacity) else 0.
        self.nominal_capacity = nominal_capacity * demand if np.isfinite(nominal_capacity) else 0.
        return q.copy(), change / dt


class LoadControl:
    """Consume measured joint feedback and produce a bounded additive effort."""

    def __init__(self, arm, config, peak, sustained):
        self.arm = arm
        self.config = config
        self.peak = peak
        self.sustained = sustained
        self.allocator = WrenchAllocator()
        self.rate = np.asarray(config['bias_rate'])
        self.reset()

    def reset(self):
        """Rebase the integral state when ownership or feedback continuity is lost."""
        self.bias = np.zeros(6)
        self.wrench = np.zeros(6)
        self.last_stamp = None
        self.last_receipt = None

    def step(self, sample, reference, reference_velocity, k, d):
        """Compute the TCP wrench and joint-side addition for one feedback sample."""
        t, q, velocity, accepted, sent, receipt, support, base = sample
        dt = .005 if self.last_stamp is None else t - self.last_stamp
        self.last_stamp = t
        p, r, jac = self.arm.fk(q)
        goal_p, goal_r, goal_jac = self.arm.fk(reference)
        error = pose_error(goal_p, goal_r, p, r)
        twist_error = goal_jac @ reference_velocity - jac @ velocity
        fast = k * error + d * twist_error
        # Damping acts along the stored resistance direction when the arm
        # moves back toward the target. It does not change static compliance.
        held = self.bias / WRENCH_SCALE
        strength = np.linalg.norm(held)
        direction = held / max(1.e-9, strength)
        return_speed = min(0., (twist_error * WRENCH_SCALE) @ direction)
        return_damping = self.config['bias_direction_damping_Ns_m'] * strength / (1. + strength)
        fast += return_damping * return_speed * direction * WRENCH_SCALE
        if receipt is not None and receipt != self.last_receipt:
            self.bias += .25 * np.linalg.lstsq(jac.T, accepted - sent, rcond=.03)[0]
            self.last_receipt = receipt
        bias_try = self.bias + dt * self.rate * error
        requested = bias_try + fast
        lower = np.minimum(0., np.maximum(-self.peak - base, -self.sustained - support))
        upper = np.maximum(0., np.minimum(self.peak - base, self.sustained - support))
        self.wrench = self.allocator.solve(jac, requested, lower, upper)
        self.bias = bias_try + (self.wrench - requested)
        return jac.T @ self.wrench
