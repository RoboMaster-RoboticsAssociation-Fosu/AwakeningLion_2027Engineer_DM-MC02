"""Base-frame Cartesian torque impedance and seven-axis approximate forward dynamics."""
import numpy as np
from scipy.spatial.transform import Rotation

from statics import AXES, G


class CartesianPlant:
    """Simulate a fixed grip with a point payload at the calibrated TCP."""
    def __init__(self, arm, pose=2, payload_kg=0.4, estimated_kg=0.4):
        if pose not in (1, 2, 3):
            raise ValueError('pose must be 1, 2 or 3')
        if not np.isfinite([payload_kg, estimated_kg]).all() or min(payload_kg, estimated_kg) < 0:
            raise ValueError('payload masses must be finite and nonnegative')
        self.arm = arm
        cfg = arm.config
        sim = cfg['cartesian_simulation']
        self.dt = sim['step_s']
        self.k = np.r_[cfg['translation_stiffness_N_per_m'], cfg['rotation_stiffness_Nm_per_rad']]
        self.d = np.r_[sim['translation_damping_Ns_per_m'], sim['rotation_damping_Nms_per_rad']]
        self.k_target, self.d_target = self.k.copy(), self.d.copy()
        self.gain_blend = -np.expm1(-self.dt / 0.12)
        self.joint_damping = np.array(sim['joint_damping_Nms_per_rad'])
        self.empty_inertia = arm.empty_joint_inertia()
        self.payload = payload_kg
        self.estimate = estimated_kg
        self.ratio = np.array(cfg['motor_signed_ratio'][:7])
        catalogue = cfg['motor_catalogue']
        self.cap = np.array(catalogue['peak_Nm'][:7], dtype=float)
        # Reserve either sign of the gripping torque in the coupled wrist drive.
        self.cap[6] -= catalogue['grip_coordinate_reserve_Nm'] / abs(self.ratio[6])
        self.q = np.array(cfg['poses_rad'][pose - 1])
        self.dq = np.zeros(7)
        self.frames = {}
        self.mouse = None
        self.position, self.rotation, self.jac = arm.fk(self.q, self.frames)
        self.home_p, self.home_r = self.position.copy(), self.rotation.copy()
        self.target_p, self.target_r = self.home_p.copy(), self.home_r.copy()
        self.reference_twist = np.zeros(6)
        self.posture_allowed = True
        self.posture = None
        self.posture_speed = np.zeros(7)
        self.fingers = np.zeros(2)
        self.self_contacts = None
        self.clear_fingers = self.fingers.copy()
        self.com_tool = np.zeros(3)
        self.unit_axis_tool = None
        self.support_z = None
        self.support_force = 0.
        self.previous_linear_jac = self.jac[:3].copy()
        self.external = np.zeros(6)
        self.plane_enabled = False
        self.plane_z = self.home_p[2] - sim['plane_below_home_m']
        self.plane_k = sim['plane_stiffness_N_per_m']
        self.plane_d = sim['plane_damping_Ns_per_m']
        self.normal_force = 0.0
        self.command = np.zeros(7)
        self.saturated = np.zeros(7, dtype=bool)
        self.at_limit = np.zeros(7, dtype=bool)
        self.steps = 0
        self.reference_time = 0.

    def use_self_contacts(self, scene):
        """Start from a checked arm and jaw pose in the interactive desktop simulator."""
        opening_pose = np.r_[self.q, self.fingers]
        if scene.clear_fraction(opening_pose, opening_pose) != 1.:
            raise ValueError('独立仿真起始姿态未通过自碰撞检查。')
        self.self_contacts = scene
        self.clear_fingers[:] = self.fingers

    def error(self):
        """Position and shortest rotation from actual TCP to target, both in base axes."""
        return np.r_[self.target_p - self.position,
                     Rotation.from_matrix(self.target_r @ self.rotation.T).as_rotvec()]

    def set_reference(self, q, velocity):
        """Use the planner's moving equilibrium and resolve the redundant elbow posture."""
        self.reference_time = self.steps * self.dt
        self.posture, self.posture_speed = q.copy(), velocity.copy()
        self.target_p, self.target_r, jac = self.arm.fk(q)
        self.reference_twist = jac @ velocity

    def step(self):
        """Advance one semi-implicit step. External contact enters the plant only."""
        j = self.jac
        self.k += self.gain_blend * (self.k_target - self.k)
        self.d += self.gain_blend * (self.d_target - self.d)
        wrench = self.k * self.error() + self.d * (self.reference_twist - j @ self.dq)
        # Offset point-mass Jacobian includes the moment arm when the unit is grasped off-centre.
        linear = j[:3] + np.cross(j[3:].T, self.rotation @ self.com_tool).T
        joint_assist = np.zeros(7)
        if self.posture is not None:
            posture_error = 4. * (self.posture - self.q) + 1.4 * (self.posture_speed - self.dq)
            joint_assist = posture_error - np.linalg.pinv(j, rcond=1.e-5) @ (j @ posture_error)
        gravity = self.arm.gravity(self.q)
        friction, _ = self.arm.motion_feedforward(self.dq, self.dq, self.dt)
        request = gravity + friction + j.T @ wrench + linear[2] * (self.estimate * G) + joint_assist
        # Limit the requested joint torque at the motor output, including the wrist reserve.
        motor = request / self.ratio
        self.saturated = np.abs(motor) > self.cap
        self.command = np.clip(motor, -self.cap, self.cap) * self.ratio
        if hasattr(self, 'local_controller'):
            self.command = self.local_controller.step(self, gravity)

        # For a point load, a_tcp = J_v qdd + Jdot_v qd. Use the previous step's J
        # for its directional time derivative, at rest zero on the first step.
        inertia = self.empty_inertia + self.payload * (linear.T @ linear)
        bias = self.payload * (linear.T @ (((linear - self.previous_linear_jac) / self.dt) @ self.dq))
        # A unilateral surface pushes upward only while the TCP penetrates it.
        depth = self.plane_z - self.position[2]
        self.normal_force = 0.0
        if self.plane_enabled and depth > 0:
            self.normal_force = max(0.0, self.plane_k * depth - self.plane_d * (j[2] @ self.dq))
        self.support_force = 0.
        support_torque = np.zeros(7)
        if self.unit_axis_tool is not None and self.support_z is not None:
            # Lowest point of the 95 x 150 mm unit. At a flat end use the cap centre.
            axis = self.rotation @ self.unit_axis_tool
            vertical = np.array([0., 0., 1.])
            radial = vertical - axis * axis[2]
            radius_norm = np.linalg.norm(radial)
            lowest = self.rotation @ self.com_tool - .075 * np.sign(axis[2]) * axis
            if radius_norm > 1.e-6:
                lowest -= .0475 * radial / radius_norm
            penetration = self.support_z - self.position[2] - lowest[2]
            if penetration > 0:
                normal_jac = j[2] + np.cross(j[3:].T, lowest)[:,2]
                self.support_force = max(0., self.plane_k * penetration - self.plane_d * (normal_jac @ self.dq))
                support_torque = normal_jac * self.support_force
        net = (self.command + support_torque - gravity - friction - self.joint_damping * self.dq
               + j.T @ self.external + j[2] * self.normal_force - linear[2] * self.payload * G - bias)
        if self.mouse is not None and self.mouse.link:
            net += self.mouse.generalized_force(self)
        self.dq += self.dt * np.linalg.solve(inertia, net)
        candidate = self.q + self.dt * self.dq
        self.at_limit = (candidate < self.arm.low) | (candidate > self.arm.high)
        self.dq[self.at_limit] = 0.0
        candidate = np.clip(candidate, self.arm.low, self.arm.high)
        if self.self_contacts is not None:
            # The force-driven plant can overshoot a collision-free planner reference.
            # Discard the blocked part of this integration step and retry next tick.
            fraction = self.self_contacts.clear_fraction(np.r_[self.q, self.clear_fingers],
                                                         np.r_[candidate, self.fingers])
            if fraction < 1.:
                candidate = self.q + fraction * (candidate - self.q)
                self.fingers[:] = self.clear_fingers + fraction * (self.fingers - self.clear_fingers)
                self.dq.fill(0.)
            self.clear_fingers[:] = self.fingers
        self.q = candidate
        self.previous_linear_jac = linear
        self.position, self.rotation, self.jac = self.arm.fk(self.q, self.frames, self.fingers)
        self.steps += 1
