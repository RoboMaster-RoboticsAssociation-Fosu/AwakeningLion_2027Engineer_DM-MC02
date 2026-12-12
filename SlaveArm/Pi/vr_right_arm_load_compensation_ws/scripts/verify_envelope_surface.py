#!/usr/bin/env python3
"""Verify full triangle coverage of the single-arm STL collision surfaces by the exported URDF solids."""
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


WORKSPACE = Path(__file__).resolve().parents[1]
STL_RECORD = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
MARGIN_MM = 1e-8


def transform(element):
    """Read the geometry frame in millimetres and radians."""
    origin = element.find("origin")
    fields = origin.attrib if origin is not None else {}
    position = np.fromstring(fields.get("xyz", "0 0 0"), sep=" ") * 1000
    angles = np.fromstring(fields.get("rpy", "0 0 0"), sep=" ")
    return position, Rotation.from_euler("xyz", angles).as_matrix()


class Solid:
    """Use convexity for whole triangles and conservative half-spaces for triangles spanning solids."""

    def __init__(self, collision):
        self.center, self.rotation = transform(collision)
        shape = collision.find("geometry")[0]
        self.kind = shape.tag
        if self.kind == "box":
            self.half_size = np.fromstring(shape.get("size"), sep=" ") * 500
            self.normals = np.vstack([self.rotation.T, -self.rotation.T])
            offsets = np.tile(self.half_size, 2)
            extent = abs(self.rotation) @ self.half_size
        elif self.kind == "cylinder":
            self.radius = float(shape.get("radius")) * 1000
            self.half_length = float(shape.get("length")) * 500
            # An inscribed regular polygon only certifies points inside the circular cylinder.
            sides = 2048
            angle = (2 * np.pi / sides) * np.arange(sides)
            radial = np.outer(np.cos(angle), self.rotation[:, 0]) + np.outer(np.sin(angle), self.rotation[:, 1])
            axis = self.rotation[:, 2]
            self.normals = np.vstack([radial, axis, -axis])
            offsets = np.r_[np.full(sides, self.radius * np.cos(np.pi / sides)), self.half_length, self.half_length]
            extent = self.radius * np.hypot(self.rotation[:, 0], self.rotation[:, 1]) + self.half_length * abs(axis)
        else:
            raise ValueError(f"Unsupported envelope solid {shape.tag}")
        self.levels = self.normals @ self.center + offsets - MARGIN_MM
        self.low = self.center - extent
        self.high = self.center + extent

    def contains_triangles(self, triangles):
        """If all three vertices lie inside one convex solid, every point of the triangle does."""
        local = (triangles - self.center) @ self.rotation
        if self.kind == "box":
            return (abs(local) <= self.half_size - MARGIN_MM).all(axis=(1, 2))
        radial = local[:, :, 0]**2 + local[:, :, 1]**2
        return ((radial <= (self.radius - MARGIN_MM)**2) &
                (abs(local[:, :, 2]) <= self.half_length - MARGIN_MM)).all(axis=1)

    def subtract(self, polygon):
        """Return all convex pieces that still require coverage from another solid."""
        if (polygon.min(axis=0) > self.high).any() or (polygon.max(axis=0) < self.low).any():
            return [polygon]
        distances = polygon @ self.normals.T - self.levels
        if (distances.min(axis=0) > 0).any():
            return [polygon]
        maxima = distances.max(axis=0)
        planes = np.flatnonzero(maxima > 0)
        remaining = []
        for plane in planes[np.argsort(-maxima[planes])]:
            polygon, outside = split_polygon(polygon, self.normals[plane], self.levels[plane])
            if outside is not None:
                remaining.append(outside)
            if polygon is None:
                break
        return remaining


def split_polygon(polygon, normal, level):
    """Split on a plane, retaining intersection vertices on both fragments."""
    distances = polygon @ normal - level
    if distances.max() <= 0:
        return polygon, None
    if distances.min() >= 0:
        return None, polygon
    inside, outside = [], []
    for i, vertex in enumerate(polygon):
        j = (i + 1) % len(polygon)
        first, second = distances[i], distances[j]
        if first <= 0:
            inside.append(vertex)
        if first >= 0:
            outside.append(vertex)
        if first * second < 0:
            cut = vertex + (first / (first - second)) * (polygon[j] - vertex)
            inside.append(cut)
            outside.append(cut)
    return np.asarray(inside), np.asarray(outside)


def check_link(triangles, solids):
    """Check every face, including faces whose vertices belong to different solids."""
    unresolved = np.arange(len(triangles))
    for solid in solids:
        unresolved = unresolved[~solid.contains_triangles(triangles[unresolved])]
    for index in unresolved:
        pieces = [triangles[index]]
        for solid in solids:
            pieces = [fragment for piece in pieces for fragment in solid.subtract(piece)]
            if not pieces:
                break
        if pieces:
            raise ValueError(f"Could not certify STL triangle {index}")
    return len(unresolved)


def main():
    """Read both model files and recheck the delivered geometry independently of the fitter."""
    description = WORKSPACE / "src/arm_v2_cat_description"
    display = ET.parse(description / "urdf/right_arm.urdf.xacro")
    envelope = ET.parse(WORKSPACE / "planner/model/right.urdf")
    total = 0
    for link in display.findall("link"):
        name = link.get("name")
        target = envelope.find(f"link[@name='{name}']")
        solids = [Solid(collision) for collision in target.findall("collision")]
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            # Use the full-resolution display surfaces in their visual link frames.
            uri = mesh.get("filename").replace("$(arg visual_mesh_dir)", "visual_merged")
            relative = uri.removeprefix("package://arm_v2_cat_description/")
            position, rotation = transform(visual)
            scale = np.fromstring(mesh.get("scale", "1 1 1"), sep=" ")
            records = np.fromfile(description / relative, dtype=STL_RECORD, offset=84)
            triangles = (records["vertices"].astype(float) * scale * 1000) @ rotation.T + position
            try:
                split = check_link(triangles, solids)
            except ValueError as error:
                raise ValueError(f"{name}: {error}") from error
            print(f"{name}: {len(triangles)} covered, {split} checked across solids")
            total += len(triangles)
    print(f"Covered all {total} STL triangles")


if __name__ == "__main__":
    main()
