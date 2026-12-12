"""Pick visible URDF triangles and apply a spring at the clicked material point."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from statics import NAMES

LINKS = [n.removesuffix('_joint') for n in NAMES]
RING_RADIUS = 0.065
OPERATOR_FORCE_LIMIT_N = 30.0


def bounded_push(request, constant):
    """Keep the mouse direction and enforce the user-applied resultant at the arm."""
    magnitude = np.linalg.norm(request)
    if magnitude == 0.:
        return request
    direction = request / magnitude
    # Intersect the mouse ray with the 30 N force sphere about the TCP bias.
    along = float(constant @ direction)
    tangent_sq = max(0., float(constant @ constant) - along * along)
    room = max(0., np.sqrt(max(0., OPERATOR_FORCE_LIMIT_N**2 - tangent_sq)) - along)
    return direction * min(magnitude, OPERATOR_FORCE_LIMIT_N, room)


class Surface:
    """Cache visual mesh triangles in link coordinates; ray tests run only on press."""
    def __init__(self, share, visual):
        mesh = visual.find('geometry/mesh')
        self.resource = mesh.get('filename')
        path = share / self.resource.split('/', 3)[-1]
        data = Path(path).read_bytes()
        count = int.from_bytes(data[80:84], 'little')
        record = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
        tri = np.frombuffer(data, dtype=record, offset=84, count=count)['vertices'].astype(float)
        self.scale = np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
        self.offset, self.mount = np.zeros(3), np.eye(3)
        tri *= self.scale
        origin = visual.find('origin')
        if origin is not None:
            rot = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy', '0 0 0'), sep=' '))
            self.mount = rot.as_matrix()
            self.offset = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
            tri = rot.apply(tri.reshape(-1, 3)).reshape(tri.shape) + self.offset
        self.a, self.ab, self.ac = tri[:, 0], tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]
        self.low, self.high = tri.min(axis=(0, 1)), tri.max(axis=(0, 1))

    def distance(self, origin, direction):
        """Nearest positive two-sided ray/triangle intersection, excluding empty bounds."""
        parallel = np.abs(direction) < 1e-12
        if np.any(parallel & ((origin < self.low) | (origin > self.high))):
            return np.inf
        use = ~parallel
        a, b = (self.low[use]-origin[use])/direction[use], (self.high[use]-origin[use])/direction[use]
        if np.minimum(a, b).max() > np.maximum(a, b).min() or np.maximum(a, b).min() < 0:
            return np.inf
        h = np.cross(direction, self.ac)
        det = np.einsum('ij,ij->i', self.ab, h)
        inv = np.divide(1., det, out=np.zeros_like(det), where=np.abs(det) > 1e-14)
        s = origin - self.a
        u = np.einsum('ij,ij->i', s, h) * inv
        q = np.cross(s, self.ab)
        v = (q @ direction) * inv
        t = np.einsum('ij,ij->i', self.ac, q) * inv
        return np.min(t[(u >= 0) & (v >= 0) & (u + v <= 1) & (t > 0)], initial=np.inf)


def plane_hit(origin, direction, center, normal):
    """Intersect a forward camera ray with a plane, including edge-on rejection."""
    dot = direction @ normal
    if abs(dot) < 1e-5:
        return None
    depth = ((center - origin) @ normal) / dot
    return origin + depth * direction if depth > 0 else None


class MouseContact:
    """Maintain one local point or one TCP rotation-ring drag per simulated arm."""
    def __init__(self, arm):
        xml = ET.parse(arm.share/'model/right.urdf')
        self.surfaces = {link.get('name'): Surface(arm.share, link.find('visual'))
                         for link in xml.findall('link') if link.find('visual/geometry/mesh') is not None}
        self._scene = None
        self.mode, self.axis = 'push', -1
        self.link = ''
        self.force, self.moment = np.zeros(3), np.zeros(3)
        self.point = np.zeros(3)

    def release(self):
        """Remove this disturbance without changing the pose target or other loads."""
        self.link = ''
        self.force.fill(0.)
        self.moment.fill(0.)

    def press(self, p, origin, direction):
        self.release()
        self.twist = self.mode == 'twist'
        if self.twist:
            hits = []
            for i, axis in enumerate(np.eye(3)):
                hit = plane_hit(origin, direction, p.position, axis)
                if hit is not None:
                    error = abs(np.linalg.norm(hit - p.position) - RING_RADIUS)
                    if error < 0.008:
                        hits.append((error, i, hit))
            if not hits:
                return
            _, i, hit = min(hits, key=lambda x: x[0])
            self.lock = np.eye(3)[i]
            self.link, self.start = 'right_tool0', p.position.copy()
            self.radial, self.start_r = hit-self.start, p.rotation.copy()
            self.angle = 0.
        else:
            best = np.inf
            for name, surface in self.surfaces.items():
                pos, rot = p.frames[name]
                distance = surface.distance(rot.T @ (origin-pos), rot.T @ direction)
                if distance < best:
                    best, self.link = distance, name
            if not self.link or self.link == 'right_base_link':
                self.release()
                return
            self.start = origin + best*direction
            pos, rot = p.frames[self.link]
            self.local = rot.T @ (self.start - pos)
            self.lock = np.eye(3)[self.axis] if self.axis >= 0 else None
            self.upstream = LINKS.index(self.link)+1 if self.link in LINKS else 7
            self.goal = self.start.copy()
        self.view = direction.copy()
        self.depth = np.linalg.norm(self.start-origin)

    def move(self, origin, direction, screen_up):
        if not self.link:
            return
        if self.twist:
            hit = plane_hit(origin, direction, self.start, self.lock)
            if hit is not None:
                v = hit-self.start
                self.angle = np.arctan2(self.lock @ np.cross(self.radial, v), self.radial @ v)
            return
        hit = plane_hit(origin, direction, self.start, self.view)
        if hit is None:
            return
        if self.lock is None:
            self.goal = hit
            return
        proj = self.lock - self.view * (self.view @ self.lock)
        norm2 = proj @ proj
        along = ((hit-self.start) @ proj / norm2 if norm2 > 0.04
                 else screen_up * self.depth * np.sign(-self.view @ self.lock))
        self.goal = self.start + along * self.lock

    def generalized_force(self, plant):
        """Use the geometric point Jacobian on ancestors only, including locked fingers."""
        if self.twist:
            self.point = plant.position
            angle = self.lock @ Rotation.from_matrix(plant.rotation @ self.start_r.T).as_rotvec()
            self.moment = self.lock * np.clip(1.5*(self.angle-angle), -0.8, 0.8)
            return plant.jac[3:].T @ self.moment
        pos, rot = plant.frames[self.link]
        self.point = pos + rot @ self.local
        delta = self.goal - self.point
        if self.lock is not None:
            delta = self.lock * (self.lock @ delta)
        self.force = bounded_push(80.0 * delta, plant.external[:3])
        n = self.upstream
        pivots = np.array([plant.frames[name][0] for name in LINKS[:n]])
        point_jac = np.cross(plant.jac[3:, :n].T, self.point - pivots)
        torque = np.zeros(7)
        torque[:n] = point_jac @ self.force
        return torque

    def markers(self, plant, header):
        """Reuse immutable mesh descriptors and ring vertices for every visual frame."""
        from geometry_msgs.msg import Point
        from visualization_msgs.msg import Marker, MarkerArray

        if self._scene is None:
            items = []
            for i, surface in enumerate(self.surfaces.values()):
                mesh = Marker(ns='arm_surface', id=i, type=Marker.MESH_RESOURCE)
                mesh.mesh_resource = surface.resource
                mesh.scale.x, mesh.scale.y, mesh.scale.z = surface.scale.tolist()
                mesh.color.a = 1.0
                items.append(mesh)
            for i, kind in enumerate((Marker.SPHERE, Marker.ARROW, *([Marker.LINE_STRIP]*3))):
                m = Marker(ns='mouse_contact', id=i+1, type=kind)
                m.pose.orientation.w = 1.0
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.42, 0.08, 1.0
                if kind == Marker.SPHERE:
                    m.scale.x = m.scale.y = m.scale.z = 0.012
                elif kind == Marker.ARROW:
                    m.scale.x, m.scale.y, m.scale.z = 0.004, 0.010, 0.014
                    m.points = [Point(), Point()]
                else:
                    axis = i-2
                    m.scale.x = 0.004
                    m.color.r, m.color.g, m.color.b = np.eye(3)[axis].tolist()
                    angles = np.linspace(0, 2*np.pi, 65)
                    a, b = np.eye(3)[(axis+1)%3], np.eye(3)[(axis+2)%3]
                    circle = RING_RADIUS*(np.cos(angles)[:,None]*a + np.sin(angles)[:,None]*b)
                    m.points = [Point(x=x, y=y, z=z) for x, y, z in circle.tolist()]
                items.append(m)
            self._scene = MarkerArray(markers=items)

        items = self._scene.markers
        for m in items:
            m.header = header
        for mesh, (name, surface) in zip(items, self.surfaces.items()):
            origin, rotation = plant.frames[name]
            pt = mesh.pose.position
            pt.x, pt.y, pt.z = (origin + rotation @ surface.offset).tolist()
            quat = mesh.pose.orientation
            quat.x, quat.y, quat.z, quat.w = Rotation.from_matrix(rotation @ surface.mount).as_quat().tolist()
            rgb = (1.0, 0.42, 0.08) if name == self.link else (0.75, 0.79, 0.86)
            mesh.color.r, mesh.color.g, mesh.color.b = rgb
        dot, arrow, *rings = items[len(self.surfaces):]
        dot.action = Marker.ADD if self.link else Marker.DELETE
        dot.pose.position.x, dot.pose.position.y, dot.pose.position.z = self.point.tolist()
        show_force = self.link in self.surfaces and np.linalg.norm(self.force) > 1e-4
        arrow.action = Marker.ADD if show_force else Marker.DELETE
        arrow.points[0].x, arrow.points[0].y, arrow.points[0].z = self.point.tolist()
        arrow.points[1].x, arrow.points[1].y, arrow.points[1].z = (self.point+self.force*0.020).tolist()
        for ring in rings:
            ring.action = Marker.ADD if self.mode == 'twist' else Marker.DELETE
            ring.pose.position.x, ring.pose.position.y, ring.pose.position.z = plant.position.tolist()
        return self._scene
