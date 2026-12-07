#!/usr/bin/env python3
"""
Generate the mecanum chassis meshes in ros2_ws/src/rover/meshes.

Only needed if you change the shapes; the generated STLs are committed.

    pip install numpy trimesh shapely mapbox_earcut
    python3 tools/generate_meshes.py

Wheel meshes: axle along y. Two mirror-image versions:
  a = front-left / rear-right, b = front-right / rear-left.
"""

from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union

OUT = Path(__file__).resolve().parent.parent / "ros2_ws/src/rover/meshes"

# Wheel (m)
R = 0.0485  # wheel radius
N = 9  # rollers
R_MID = 0.0095  # roller radius in the middle
RC = R - R_MID  # wheel axle -> roller axis
HALF = 0.026  # roller half length
FLANGE_Y = 0.0205


def extrude(shape, height):
    """Extrude a 2D shape, centred on z = 0."""
    mesh = trimesh.creation.extrude_polygon(shape, height)
    mesh.apply_translation([0, 0, -height / 2])
    return mesh


def along_y(mesh, y=0.0):
    """Turn a z-axis extrusion into a y-axis one. 2D (u, v) -> (x=v, z=u)."""
    m = np.array([[0, 1, 0, 0], [0, 0, 1, y], [1, 0, 0, 0], [0, 0, 0, 1]], float)
    mesh = mesh.copy()
    mesh.apply_transform(m)
    return mesh


def polar(radius, angle):
    """2D point; angle is measured from the wheel's +z towards +x."""
    return radius * np.cos(angle), radius * np.sin(angle)


def roller_frames(s):
    """Yield a transform per roller: z axis -> roller axis, at its position."""
    for i in range(N):
        phi = 2 * np.pi * i / N
        radial = np.array([np.sin(phi), 0, np.cos(phi)])
        axis = np.array([np.cos(phi), s, -np.sin(phi)]) / np.sqrt(2)
        t = np.eye(4)
        t[:3, 0] = radial
        t[:3, 1] = np.cross(axis, radial)
        t[:3, 2] = axis
        t[:3, 3] = RC * radial
        yield t


def copies(part, s):
    """Place one copy of a part on every roller."""
    return trimesh.util.concatenate([part.copy().apply_transform(t) for t in roller_frames(s)])


def rollers(s):
    """Barrel rollers whose outer surfaces together form a circle of radius R."""
    z = np.linspace(-HALF, HALF, 13)
    r = R - np.sqrt(RC**2 + z**2 / 2)
    profile = [(0, -HALF), *zip(r, z), (0, HALF)]
    return copies(trimesh.creation.revolve(profile, sections=18), s)


def caps(s):
    """White bushings at the roller ends."""
    parts = []
    for end in (-1, 1):
        c = trimesh.creation.cylinder(radius=0.0048, height=0.0025, sections=16)
        parts.append(c.apply_translation([0, 0, end * (HALF + 0.00125)]))
    return copies(trimesh.util.concatenate(parts), s)


def frame(s):
    """Two star-shaped flanges, lobes at the roller ends, plus a barrel."""
    offset = np.arctan2(HALF / np.sqrt(2), RC)
    ang = np.linspace(0, 2 * np.pi, 361)[:-1]
    parts = []
    for side in (-1, 1):
        a0 = side * s * offset
        radius = 0.0415 + 0.004 * np.cos(N * (ang - a0))
        star = Polygon([polar(r, a) for r, a in zip(radius, ang)])
        star = star.difference(Point(0, 0).buffer(0.0245, 48))
        parts.append(along_y(extrude(star, 0.003), side * FLANGE_Y))
    tube = Point(0, 0).buffer(0.0275, 48).difference(Point(0, 0).buffer(0.0245, 48))
    parts.append(along_y(extrude(tube, 2 * FLANGE_Y)))
    return trimesh.util.concatenate(parts)


def hub():
    """Rim ring, five split spokes and a centre boss on both faces."""
    rim = Point(0, 0).buffer(0.025, 48).difference(Point(0, 0).buffer(0.0215, 48))
    pieces = [rim, Point(0, 0).buffer(0.006, 32)]
    for i in range(5):
        a = 2 * np.pi * i / 5
        for d in (-0.28, 0.28):
            path = LineString([polar(0.004, a), polar(0.011, a + d * 0.5), polar(0.023, a + d)])
            pieces.append(path.buffer(0.0014))
    face = unary_union(pieces).difference(Point(0, 0).buffer(0.003, 24))
    parts = [along_y(extrude(face, 0.004), y) for y in (-0.0205, 0.0205)]
    boss = trimesh.creation.cylinder(radius=0.007, height=0.04, sections=24)
    parts.append(along_y(boss))
    return trimesh.util.concatenate(parts)


def plate():
    """The slotted cross-shaped chassis plate, 3 mm thick."""

    def slot(p, q, width=0.004):
        return LineString([p, q]).buffer(width / 2)

    outline = unary_union([box(-0.175, -0.0825, 0.175, 0.0825), box(-0.08, -0.125, 0.08, 0.125)])
    outline = outline.buffer(-0.005).buffer(0.005)  # round the outer corners
    cut = [Point(0, 0).buffer(0.021, 48)]
    cut += [Point(x, 0).buffer(0.013, 32) for x in (-0.101, 0.101)]
    # Nested squares around the centre hole
    for d, half in ((0.035, 0.0225), (0.045, 0.033), (0.055, 0.043), (0.065, 0.054)):
        for k in (-d, d):
            cut += [slot((k, -half), (k, half)), slot((-half, k), (half, k))]
    for side in (-1, 1):
        for x in (-0.064, -0.032, 0, 0.032, 0.064):
            cut.append(slot((x, side * 0.078), (x, side * 0.117)))
        for x in (0.130, 0.150):
            cut.append(slot((side * x, -0.021), (side * x, 0.021)))
        # Spare motor-bracket holes
        for y in (-1, 1):
            for dx in (0.112, 0.124, 0.152, 0.164):
                for dy in (0.036, 0.048, 0.060):
                    cut.append(Point(side * dx, y * dy).buffer(0.0017, 8))
    return extrude(outline.difference(unary_union(cut)), 0.003)


def main():
    """Write all meshes."""
    OUT.mkdir(parents=True, exist_ok=True)
    meshes = {"chassis_plate": plate(), "wheel_hub": hub()}
    for name, s in (("a", 1), ("b", -1)):
        meshes[f"wheel_rollers_{name}"] = rollers(s)
        meshes[f"wheel_caps_{name}"] = caps(s)
        meshes[f"wheel_frame_{name}"] = frame(s)
    for name, mesh in meshes.items():
        mesh.export(OUT / f"{name}.stl")
        print(f"{name}: {len(mesh.faces)} faces, {mesh.extents.round(4)}")


if __name__ == "__main__":
    main()
