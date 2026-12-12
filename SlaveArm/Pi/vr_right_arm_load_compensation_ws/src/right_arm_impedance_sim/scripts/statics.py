"""Measured gravity and nonlinear static equilibrium, in the right arm base frame."""
import ctypes
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

PACKAGE = 'right_arm_impedance_sim'
AXES = ('Yaw', 'Pitch1', 'Roll1', 'Pitch2', 'Roll2', 'Pitch3', 'Roll3')
NAMES = [f'right_link_{i:03d}_joint' for i in range(2, 9)]
# Joint-side speed envelope mirrored from the H7 ArmTask motion_limit table.
JOINT_SPEED_LIMIT_RAD_S = 2.0
G = 9.80665


class Arm:
    """Load geometry and call the original firmware function for each measured-angle gravity query."""
    def __init__(self, share=None, library=None):
        if share is None or library is None:
            from ament_index_python.packages import get_package_prefix, get_package_share_directory
            if share is None:
                share = get_package_share_directory(PACKAGE)
            if library is None:
                library = Path(get_package_prefix(PACKAGE))/'lib'/PACKAGE/'libmeasured_gravity.so'
        self.share = Path(share)
        self.config = yaml.safe_load((self.share/'config/impedance.yaml').read_text())
        xml = ET.parse(self.share/'model/right.urdf')
        if xml.findall('link/inertial'):
            raise ValueError('Geometry-only model required')
        limits = self.config['h7_joint_limits_rad']
        self.low = np.array([v if v is not None else -np.inf for v in limits['lower']])
        self.high = np.array([v if v is not None else np.inf for v in limits['upper']])
        self.chain = []
        parent = 'right_base_link'
        for i, name in enumerate(NAMES + ['right_tool0_fixed']):
            joint = xml.find(f"joint[@name='{name}']")
            if joint.find('parent').get('link') != parent:
                raise ValueError(f'Disconnected joint {name}')
            parent = joint.find('child').get('link')
            orig = joint.find('origin')
            xyz, rpy = [np.fromstring(orig.get(k), sep=' ') for k in ('xyz', 'rpy')]
            self.chain.append((xyz, Rotation.from_euler('xyz', rpy).as_matrix()))
            if i < 7:
                if joint.find('axis').get('xyz').split() != ['0','0','1']:
                    raise ValueError(f'Unexpected axis at {name}')
                if joint.get('type') == 'revolute':
                    limit = joint.find('limit')
                    self.low[i] = max(self.low[i], float(limit.get('lower')))
                    self.high[i] = min(self.high[i], float(limit.get('upper')))
        self.fingers = {}
        for joint in xml.findall('joint'):
            name = joint.find('child').get('link')
            if name.startswith('right_link_009_'):
                origin = joint.find('origin')
                self.fingers[name] = (np.fromstring(origin.get('xyz'), sep=' '),
                                      Rotation.from_euler('xyz', np.fromstring(origin.get('rpy'), sep=' ')).as_matrix())
        self._firmware = ctypes.CDLL(str(Path(library).resolve()))
        self.gravity_fn = self._firmware.ArmGravityCompensation_CalculateFitted
        vec = np.ctypeslib.ndpointer(np.float32, 1, (7,), flags='C_CONTIGUOUS')
        self.gravity_fn.argtypes = [vec, vec]
        self.gravity_fn.restype = ctypes.c_bool

        self._firmware.ArmDynamics_Friction.argtypes = [vec, vec]
        self._firmware.ArmDynamics_Inertia.argtypes = [vec, vec, ctypes.c_float, vec]
        self._firmware.ArmDynamics_Friction.restype = None
        self._firmware.ArmDynamics_Inertia.restype = None

    def empty_joint_inertia(self):
        """Return the identified and configured empty-arm inertia in joint coordinates."""
        # Probe the slope below all three firmware acceleration caps, in N m / (rad/s²).
        _, local = self.motion_feedforward(np.full(7, 0.001), np.zeros(7), 0.01)
        diagonal = local / 0.1
        for name, value in self.config['cartesian_simulation']['assumed_inertia_kg_m2'].items():
            diagonal[AXES.index(name)] = value
        if not np.all(np.isfinite(diagonal) & (diagonal > 0)):
            raise ValueError('Every axis needs a positive effective inertia')
        return np.diag(diagonal)

    def motion_feedforward(self, speed, previous, dt, *, friction_speed=None):
        """Evaluate timed trajectory feedforward at two accepted reference velocities."""
        speed, previous = (np.ascontiguousarray(x, dtype=np.float32) for x in (speed, previous))
        intent = speed if friction_speed is None else np.ascontiguousarray(friction_speed, dtype=np.float32)
        if any(x.shape != (7,) or not np.all(np.isfinite(x)) for x in (speed,previous,intent)) or not np.isfinite(dt) or dt < 0:
            raise ValueError('Invalid reference velocity or elapsed time')
        friction, inertia = np.empty(7,np.float32), np.empty(7,np.float32)
        self._firmware.ArmDynamics_Friction(intent,friction)
        self._firmware.ArmDynamics_Inertia(speed,previous,dt,inertia)
        return friction.astype(float), inertia.astype(float)

    def gravity(self, q):
        """Return positive joint holding torque from the packaged H7 gravity fit."""
        out = np.empty(7, np.float32)
        if not self.gravity_fn(np.ascontiguousarray(q, np.float32), out):
            raise ValueError('Invalid joint angles')
        return out.astype(float)

    def fk(self, q, frames=None, finger_angles=(0., 0.)):
        """Compute TCP position, orientation and base-frame geometric Jacobian."""
        pos, rot = np.zeros(3), np.eye(3)
        axes, pivots = [], []
        for name, angle, (offset, mount) in zip(NAMES, q, self.chain[:7], strict=True):
            pos = pos + rot @ offset
            rot = rot @ mount
            axes.append(rot[:, 2])
            pivots.append(pos)
            c, s = np.cos(angle), np.sin(angle)
            rot = rot @ np.array([[c,-s,0],[s,c,0],[0,0,1]])
            if frames is not None:
                frames[name.removesuffix('_joint')] = (pos, rot)
        if frames is not None:
            frames['right_base_link'] = (np.zeros(3), np.eye(3))
            for name, (offset, mount) in self.fingers.items():
                angle = finger_angles[int(name[-1])-1]
                c, s = np.cos(angle), np.sin(angle)
                frames[name] = (pos + rot @ offset, rot @ mount @ np.array([[c,-s,0],[s,c,0],[0,0,1]]))
        offset, mount = self.chain[-1]
        pos = pos + rot @ offset
        jac = np.vstack((np.cross(axes, pos-pivots).T, np.array(axes).T))
        return pos, rot @ mount, jac

    @staticmethod
    def support(mass, com, rotation):
        """Upward force and moment required to hold a load at its tool-frame COM."""
        f = np.array([0., 0., mass*G])
        return np.r_[f, np.cross(rotation @ com, f)]

    def equilibrium(self, q0, mass, estimated, wrench, k, com=(0,0,0), estimated_com=(0,0,0)):
        """Solve local six-axis spring equilibrium. Redundancy uses minimum-norm kinematic steps."""
        q, k, wrench = np.array(q0, dtype=float), np.asarray(k), np.asarray(wrench,dtype=float)
        if (q.shape!=(7,) or k.shape!=(6,) or wrench.shape!=(6,) or np.any(k<=0)
                or min(mass,estimated)<0 or not np.isfinite(np.r_[q,k,wrench,mass,estimated,com,estimated_com]).all()
                or np.any(q<self.low) or np.any(q>self.high)):
            raise ValueError('Invalid static scenario or joint reference')
        p0,r0,_ = self.fk(q)
        def evaluate(q):
            p,r,j = self.fk(q)
            support = self.support(mass,com,r)
            feed = self.support(estimated,estimated_com,r)
            error = np.r_[p-p0,Rotation.from_matrix(r@r0.T).as_rotvec()]
            delta = (wrench+feed-support)/k - error
            return delta, error, j, support, feed
        for _ in range(70):
            delta,err,j,support,feed = evaluate(q)
            norm = np.linalg.norm(delta)
            if norm < 2e-8:
                break
            step = np.linalg.lstsq(j,delta,rcond=1e-7)[0]
            step *= min(1., 0.12 / max(np.max(np.abs(step)),1e-12))
            for gain in (1.,.5,.25,.125,.0625):
                candidate = np.clip(q + gain*step,self.low,self.high)
                if np.linalg.norm(evaluate(candidate)[0]) < norm:
                    q = candidate
                    break
            else:
                break
        delta,err,j,support,feed = evaluate(q)
        gravity = self.gravity(q)
        command = gravity+j.T@(feed-k*err)
        balance = command+j.T@wrench-gravity-j.T@support
        # Closed grip: tau_roll + tau_grip = net wrist torque, after signed transmission conversion.
        ratio = np.asarray(self.config['motor_signed_ratio'])
        cap = np.asarray(self.config['motor_protocol_cap_Nm'])
        fractions = []
        for grip in (-1.,0.,1.):
            motor = np.r_[command[:6], command[6]-grip, grip]/ratio
            fractions.append(max(np.abs(motor)/cap))
        return dict(q=q, error=err, torque=command, gravity=gravity, balance=np.max(abs(balance)),
                    converged=bool(np.linalg.norm(delta)<2e-8), protocol_fraction=max(fractions))
