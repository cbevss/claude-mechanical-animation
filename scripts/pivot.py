#!/usr/bin/env python3
"""Recover pivots and axes from geometry. Needs numpy (Blender's Python includes it).

    python pivot.py circle rim_points.json          # centre and axis of a wheel, boss or hinge knuckle
    python pivot.py hinge poses.json                # hinge or slide from one part in two positions
    python pivot.py hinge --closed lid_closed.obj --open lid_open.obj

circle input: {"points": [[x, y, z], ...]} with 3 or more points on one circular edge.
hinge input:  {"closed": [[...]], "open": [[...]]} with the same points in the same order.
Two OBJ exports of the same mesh also work, because vertex order is preserved. OBJ files are normally
Y-up (Blender's exporter default), so their coordinates are converted to Blender's Z-up; pass
--obj-up z for files written Z-up. JSON points are used as given.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path


class PivotError(ValueError):
    """The points do not determine a pivot."""


def _numpy():
    try:
        import numpy
    except ImportError as missing:
        raise PivotError("numpy is required: python -m pip install numpy") from missing
    return numpy


def _points(data, minimum: int):
    np = _numpy()
    array = np.asarray(data, dtype=float)
    if array.ndim != 2 or array.shape[1] != 3 or len(array) < minimum or not np.isfinite(array).all():
        raise PivotError(f"need at least {minimum} finite [x, y, z] points")
    return array


def fit_circle(points) -> dict:
    """Least-squares circle in 3D: plane by SVD, then geometric (not just algebraic) circle fit."""
    np = _numpy()
    p = _points(points, 3)
    mean = p.mean(axis=0)
    q = p - mean
    _, singular, axes = np.linalg.svd(q, full_matrices=False)
    if singular[1] <= 1e-9 * max(singular[0], 1e-30):
        raise PivotError("the points are collinear; pick points spread around the edge")
    u, v, normal = axes[0], axes[1], np.cross(axes[0], axes[1])
    x, y = q @ u, q @ v
    a = np.column_stack([2 * x, 2 * y, np.ones_like(x)])
    cx, cy, c = np.linalg.lstsq(a, x * x + y * y, rcond=None)[0]
    radius = math.sqrt(max(c + cx * cx + cy * cy, 0.0))
    for _ in range(30):  # Gauss-Newton on the radial distance
        dx, dy = x - cx, y - cy
        dist = np.hypot(dx, dy)
        jac = np.column_stack([-dx / dist, -dy / dist, -np.ones_like(dx)])
        step = np.linalg.lstsq(jac, -(dist - radius), rcond=None)[0]
        cx, cy, radius = cx + step[0], cy + step[1], radius + step[2]
        if np.linalg.norm(step) < 1e-12 * max(radius, 1.0):
            break
    centre = mean + cx * u + cy * v
    if normal[np.argmax(np.abs(normal))] < 0:
        normal = -normal
    radial = np.hypot(x - cx, y - cy) - radius
    height = q @ normal
    residual = float(np.sqrt(np.mean(radial ** 2 + height ** 2)))
    angles = np.sort(np.arctan2(y - cy, x - cx))
    gap = np.max(np.diff(np.concatenate([angles, [angles[0] + 2 * math.pi]])))
    coverage = math.degrees(2 * math.pi - gap)
    warnings = []
    if coverage < 90:
        warnings.append(f"the points cover only {coverage:.0f} deg of arc; the centre is poorly determined")
    if residual > 0.01 * radius:
        warnings.append(f"rms residual {residual:.4g} is over 1% of the radius; the points are not one circle")
    return {"centre": centre.tolist(), "axis": normal.tolist(), "radius": float(radius),
            "rms_residual": residual, "arc_coverage_deg": coverage, "warnings": warnings}


def rigid_fit(before, after):
    """Rotation R and translation t with after = R @ before + t (Kabsch)."""
    np = _numpy()
    a, b = _points(before, 3), _points(after, 3)
    if len(a) != len(b):
        raise PivotError(f"the two poses have {len(a)} and {len(b)} points; they must correspond one to one")
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    qa = a - ca
    if np.linalg.matrix_rank(qa, tol=1e-9 * max(np.abs(qa).max(), 1e-30)) < 2:
        raise PivotError("the points are collinear or coincident; the rotation about that line is unknown")
    u, _, vt = np.linalg.svd(qa.T @ (b - cb))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    rotation = vt.T @ np.diag([1.0, 1.0, d]) @ u.T
    translation = cb - rotation @ ca
    rms = float(np.sqrt(np.mean(np.sum((a @ rotation.T + translation - b) ** 2, axis=1))))
    size = float(np.linalg.norm(qa, axis=1).max())
    return rotation, translation, rms, size, ca


def screw_axis(before, after, angle_tolerance_deg: float = 0.1) -> dict:
    """Describe the motion between two poses as a hinge, a slide or a screw (Chasles' theorem)."""
    np = _numpy()
    rotation, translation, rms, size, centroid = rigid_fit(before, after)
    cos_angle = max(-1.0, min(1.0, (float(np.trace(rotation)) - 1) / 2))
    skew = np.array([rotation[2, 1] - rotation[1, 2], rotation[0, 2] - rotation[2, 0],
                     rotation[1, 0] - rotation[0, 1]])
    angle = math.atan2(float(np.linalg.norm(skew)) / 2, cos_angle)
    warnings = []
    if rms > 0.005 * size:
        warnings.append(f"rigid fit rms {rms:.4g} over part size {size:.4g}: the part deformed, was scaled, "
                        f"or the points do not correspond")
    if math.degrees(angle) < angle_tolerance_deg:
        distance = float(np.linalg.norm(translation + (rotation - np.eye(3)) @ centroid))
        move = (rotation @ centroid + translation) - centroid
        direction = move / distance if distance > 1e-12 else np.zeros(3)
        return {"type": "slide" if distance > 1e-9 else "none", "angle_deg": 0.0,
                "direction": direction.tolist(), "distance": distance, "rms_residual": rms, "warnings": warnings}
    if math.pi - angle < 1e-3:
        values, vectors = np.linalg.eigh((rotation + rotation.T) / 2)
        axis = vectors[:, int(np.argmax(values))]
        warnings.append("rotation is 180 deg: the axis direction sign is arbitrary, capture a smaller step")
    else:
        axis = skew / np.linalg.norm(skew)
    along = float(translation @ axis)
    point = np.linalg.lstsq(np.eye(3) - rotation, translation - along * axis, rcond=None)[0]
    point = point + axis * float((centroid - point) @ axis)  # the point on the axis nearest the part
    kind = "hinge" if abs(along) <= 0.002 * size else "screw"
    return {"type": kind, "angle_deg": math.degrees(angle), "axis": axis.tolist(), "point": point.tolist(),
            "slide_along_axis": along, "rms_residual": rms, "warnings": warnings}


def read_obj(path: Path, up: str = "y") -> list:
    """Vertices in Blender's Z-up frame. A Y-up file stores Blender's (x, y, z) as (x, z, -y)."""
    points = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if line.startswith("v "):
            x, y, z = (float(v) for v in line.split()[1:4])
            points.append([x, -z, y] if up == "y" else [x, y, z])
    return points


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    one = sub.add_parser("circle", help="centre, axis and radius from points on a circular edge")
    one.add_argument("points")
    two = sub.add_parser("hinge", help="pivot from two poses of one part")
    two.add_argument("poses", nargs="?")
    two.add_argument("--closed", help="OBJ of the part in its first position")
    two.add_argument("--open", dest="opened", help="OBJ of the part in its second position")
    two.add_argument("--obj-up", choices=("y", "z"), default="y", help="up axis of the OBJ files (default y)")
    args = parser.parse_args(argv)
    try:
        if args.command == "circle":
            result = fit_circle(json.loads(Path(args.points).read_text(encoding="utf-8"))["points"])
        elif args.closed and args.opened:
            result = screw_axis(read_obj(Path(args.closed), args.obj_up), read_obj(Path(args.opened), args.obj_up))
        elif args.poses:
            data = json.loads(Path(args.poses).read_text(encoding="utf-8"))
            result = screw_axis(data["closed"], data["open"])
        else:
            parser.error("hinge needs a poses file, or both --closed and --open")
    except (PivotError, OSError, ValueError, KeyError) as problem:
        print(f"error: {problem}", file=sys.stderr)
        return 2
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
