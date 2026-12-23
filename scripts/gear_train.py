#!/usr/bin/env python3
"""Solve spur gear trains and planetary sets for animation.

Gives every gear its centre, signed speed ratio, resting rotation (so teeth sit in gaps),
a Blender driver expression, the 2D tooth outline, and a list of design warnings.
The `check` command rotates the train and measures tooth overlap.

    python gear_train.py solve train.json --out solved.json
    python gear_train.py check train.json --steps 24

Spec (all lengths in one unit of your choice; angles in degrees):

    {"module": 0.1, "pressure_angle_deg": 20, "backlash": 0.04, "fps": 24,
     "input": {"gear": "drive", "rpm": 10},
     "gears": [{"name": "drive", "teeth": 24, "position": [0, 0]},
               {"name": "idler", "teeth": 18, "mesh": "drive", "angle_deg": 0},
               {"name": "hub", "teeth": 36, "coaxial": "idler", "layer": 1},
               {"name": "out", "teeth": 18, "mesh": "hub", "angle_deg": -60, "layer": 1}]}

`backlash` is circumferential play at the pitch circle as a fraction of the module.
A gear with `"internal": true` is a ring gear. A planetary set uses `"planetary"` instead of
`"gears"`; see templates/planetary.json. Rotations are counter-clockwise about +Z, tooth 0 on +X.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from fractions import Fraction
from pathlib import Path

TAU = 2.0 * math.pi


class SpecError(ValueError):
    """The specification describes a train that cannot be built or cannot turn."""


# ---------------------------------------------------------------- basic geometry

def involute(alpha: float) -> float:
    return math.tan(alpha) - alpha


def min_teeth_without_undercut(pressure_angle_deg: float) -> float:
    return 2.0 / math.sin(math.radians(pressure_angle_deg)) ** 2


def radii(teeth: int, module: float, pressure_angle_deg: float, internal: bool = False) -> dict:
    """Standard (unshifted) radii. For a ring gear the tip is inside the pitch circle."""
    pitch = module * teeth / 2.0
    base = pitch * math.cos(math.radians(pressure_angle_deg))
    if internal:
        return {"pitch": pitch, "base": base, "tip": pitch - module, "root": pitch + 1.25 * module}
    return {"pitch": pitch, "base": base, "tip": pitch + module, "root": pitch - 1.25 * module}


def contact_ratio(z1: int, z2: int, module: float, pressure_angle_deg: float, internal: bool = False) -> float:
    """Transverse contact ratio. With internal=True, z1 is the pinion and z2 the ring."""
    a_ = math.radians(pressure_angle_deg)
    r1, r2 = radii(z1, module, pressure_angle_deg), radii(z2, module, pressure_angle_deg, internal)
    g1 = math.sqrt(max(r1["tip"] ** 2 - r1["base"] ** 2, 0.0))
    g2 = math.sqrt(max(r2["tip"] ** 2 - r2["base"] ** 2, 0.0))
    if internal:
        length = g1 - g2 + (r2["pitch"] - r1["pitch"]) * math.sin(a_)
    else:
        length = g1 + g2 - (r1["pitch"] + r2["pitch"]) * math.sin(a_)
    return length / (math.pi * module * math.cos(a_))


def profile(teeth: int, module: float, pressure_angle_deg: float = 20.0, backlash: float = 0.04,
            internal: bool = False, flank_points: int = 8, arc_points: int = 3) -> list[tuple[float, float]]:
    """Closed counter-clockwise tooth outline, tooth 0 centred on +X.

    External gears: the outline of the solid. Ring gears: the inner outline (the solid is outside it).
    Below the base circle the flank is radial, so there is no trochoidal root fillet.
    """
    r = radii(teeth, module, pressure_angle_deg, internal)
    alpha = math.radians(pressure_angle_deg)
    thin = backlash * module / 2.0
    pitch_angle = TAU / teeth

    def angle_at(radius: float, arc_width: float) -> float:
        """Half angle of an involute-bounded tooth (or space) of pitch-circle width arc_width."""
        alpha_r = math.acos(min(1.0, r["base"] / max(radius, r["base"])))
        return arc_width / (2.0 * r["pitch"]) + involute(alpha) - involute(alpha_r)

    if internal:
        space = math.pi * module / 2.0 + thin
        low, high = r["tip"], r["root"]

        def half(radius: float) -> float:
            return pitch_angle / 2.0 - angle_at(radius, space)
    else:
        width = math.pi * module / 2.0 - thin
        low, high = r["root"], r["tip"]

        def half(radius: float) -> float:
            return angle_at(radius, width)

    start = max(low, r["base"]) if low < r["base"] else low
    steps = [start + (high - start) * i / flank_points for i in range(flank_points + 1)]
    if start > low:
        steps = [low] + steps
    if internal:
        # Ring tooth: narrow at the tip (small radius), wide at the root (large radius).
        root_half, tip_half = half(high), half(low)
    else:
        root_half, tip_half = half(low), half(high)
    if tip_half <= 0:
        raise SpecError(f"{teeth}-tooth gear: tooth comes to a point before the tip circle")
    if root_half >= pitch_angle / 2.0:
        raise SpecError(f"{teeth}-tooth gear: neighbouring teeth merge at the root")

    points: list[tuple[float, float]] = []

    def put(radius: float, angle: float) -> None:
        points.append((radius * math.cos(angle), radius * math.sin(angle)))

    for k in range(teeth):
        centre = k * pitch_angle
        if internal:
            for radius in reversed(steps):              # root (outer) down to tip (inner)
                put(radius, centre - half(radius))
            for i in range(1, arc_points):              # inner tip arc
                put(low, centre - tip_half + 2 * tip_half * i / arc_points)
            for radius in steps:                        # tip back out to root
                put(radius, centre + half(radius))
            gap_from, gap_to = centre + root_half, centre + pitch_angle - root_half
            for i in range(1, arc_points):              # outer gap arc
                put(high, gap_from + (gap_to - gap_from) * i / arc_points)
        else:
            for radius in steps:                        # root up to tip
                put(radius, centre - half(radius))
            for i in range(1, arc_points):
                put(high, centre - tip_half + 2 * tip_half * i / arc_points)
            for radius in reversed(steps):              # tip down to root
                put(radius, centre + half(radius))
            gap_from, gap_to = centre + root_half, centre + pitch_angle - root_half
            for i in range(1, arc_points):
                put(low, gap_from + (gap_to - gap_from) * i / arc_points)
    return points


# ---------------------------------------------------------------- phase

def _frac(x: float) -> float:
    return x - math.floor(x)


def mesh_rotation_external(beta: float, theta1: float, z1: int, z2: int) -> float:
    """Resting rotation of gear 2 so that it meshes with gear 1. beta: direction 1 -> 2 (radians)."""
    u1 = _frac((beta - theta1) * z1 / TAU)
    u2 = _frac(0.5 - u1)
    return (beta + math.pi - u2 * TAU / z2) % (TAU / z2)


def mesh_rotation_internal(gamma: float, theta_known: float, z_known: int, z_other: int) -> float:
    """Resting rotation for a pinion/ring pair. gamma: direction from ring centre to pinion centre.

    Works both ways (pinion known or ring known) because the two offsets differ by half a pitch.
    """
    u = _frac((gamma - theta_known) * z_known / TAU)
    return (gamma - _frac(u + 0.5) * TAU / z_other) % (TAU / z_other)


def phase_error(beta: float, theta1: float, z1: int, theta2: float, z2: int, internal: bool = False) -> float:
    """Distance from correct meshing as a fraction of a tooth pitch (0 is perfect, 0.5 is tooth on tooth)."""
    if internal:
        value = _frac((beta - theta1) * z1 / TAU - (beta - theta2) * z2 / TAU - 0.5)
    else:
        value = _frac((beta - theta1) * z1 / TAU + (beta + math.pi - theta2) * z2 / TAU - 0.5)
    return min(value, 1.0 - value)


# ---------------------------------------------------------------- solver

def _check_teeth(name: str, z) -> int:
    if not isinstance(z, int) or isinstance(z, bool) or z < 6:
        raise SpecError(f"{name}: teeth must be an integer of 6 or more, got {z!r}")
    return z


def _expression(phase: float, ratio: Fraction) -> str:
    if ratio == 0:
        return f"{phase:.9f}"
    factor = str(ratio.numerator) if ratio.denominator == 1 else f"{ratio.numerator}/{ratio.denominator}"
    return f"{phase:.9f}+t*({factor})"


def _finish(gears: list[dict], spec: dict, rpm_input: float, fps: float, warnings: list[str]) -> None:
    alpha = spec["pressure_angle_deg"]
    for g in gears:
        ratio: Fraction = g.pop("_ratio")
        g["ratio"] = f"{ratio.numerator}/{ratio.denominator}"
        g["ratio_value"] = float(ratio)
        g["rpm"] = float(ratio) * rpm_input
        g["rotation_rad"] = g.pop("_theta")
        g["driver_expression"] = _expression(g["rotation_rad"], ratio)
        g["radii"] = radii(g["teeth"], g["module"], alpha, g["internal"])
        g["teeth_per_frame"] = abs(g["rpm"]) * g["teeth"] / 60.0 / fps
        if g["teeth_per_frame"] >= 0.5:
            warnings.append(
                f"{g['name']}: {g['teeth_per_frame']:.2f} tooth pitches per frame at {fps:g} fps; it will appear "
                f"to stall or run backwards. Keep input below {0.5 / g['teeth_per_frame'] * abs(rpm_input):.3g} rpm")
        elif g["teeth_per_frame"] > 0.25:
            warnings.append(f"{g['name']}: {g['teeth_per_frame']:.2f} tooth pitches per frame reads as flicker; "
                            f"0.25 or less reads cleanly")
        limit = min_teeth_without_undercut(alpha)
        if not g["internal"] and g["teeth"] < math.floor(limit):
            warnings.append(f"{g['name']}: {g['teeth']} teeth is below the undercut limit of about {limit:.1f}; "
                            f"a real gear needs profile shift, and this model may show tip overlap")
        if g["internal"] and g["radii"]["tip"] < g["radii"]["base"]:
            warnings.append(f"{g['name']}: ring tip circle lies inside the base circle "
                            f"(fewer than 34 teeth at 20 degrees); expect involute interference")


def _pair_warnings(a: dict, b: dict, alpha: float, warnings: list[str]) -> dict:
    internal = a["internal"] or b["internal"]
    pinion, other = (b, a) if a["internal"] else (a, b)
    ratio = contact_ratio(pinion["teeth"], other["teeth"], a["module"], alpha, internal)
    if ratio < 1.2:
        warnings.append(f"{a['name']}+{b['name']}: contact ratio {ratio:.2f} is low (1.2 or more is comfortable)")
    if internal and other["teeth"] - pinion["teeth"] < 10:
        warnings.append(f"{a['name']}+{b['name']}: tooth difference {other['teeth'] - pinion['teeth']} is under 10; "
                        f"expect trochoid interference at the tips")
    return {"a": a["name"], "b": b["name"], "internal": internal, "contact_ratio": ratio}


def solve(spec: dict) -> dict:
    """Return the solved train. Raises SpecError for impossible or locked designs."""
    spec = dict(spec)
    spec.setdefault("pressure_angle_deg", 20.0)
    spec.setdefault("backlash", 0.04)
    spec.setdefault("fps", 24)
    if not 10.0 <= spec["pressure_angle_deg"] <= 35.0:
        raise SpecError("pressure_angle_deg must be between 10 and 35")
    if spec["backlash"] < 0:
        raise SpecError("backlash cannot be negative")
    if "planetary" in spec:
        return _solve_planetary(spec)
    entries = spec.get("gears") or []
    if not entries:
        raise SpecError("no gears given")
    warnings: list[str] = []
    done: dict[str, dict] = {}
    meshes: list[dict] = []
    alpha = spec["pressure_angle_deg"]

    for index, entry in enumerate(entries):
        name = entry.get("name")
        if not name or name in done:
            raise SpecError(f"gear {index}: needs a unique name")
        z = _check_teeth(name, entry.get("teeth"))
        links = [k for k in ("mesh", "coaxial") if k in entry]
        if len(links) > 1 or (index and not links):
            raise SpecError(f"{name}: give exactly one of 'mesh' or 'coaxial'")
        parent = None
        if links:
            parent = done.get(entry[links[0]])
            if parent is None:
                raise SpecError(f"{name}: '{entry[links[0]]}' must be listed before it")
        module = float(entry.get("module", parent["module"] if parent else spec.get("module", 0)))
        if module <= 0:
            raise SpecError(f"{name}: module must be positive")
        gear = {"name": name, "teeth": z, "module": module, "internal": bool(entry.get("internal", False)),
                "layer": int(entry.get("layer", parent["layer"] if parent else 0))}
        given = math.radians(entry.get("rotation_deg", 0.0))
        if parent is None:
            gear["centre"] = [float(v) for v in entry.get("position", [0.0, 0.0])]
            gear["_ratio"], gear["_theta"] = Fraction(1), given
        elif links[0] == "coaxial":
            gear["centre"] = list(parent["centre"])
            gear["_ratio"], gear["_theta"] = parent["_ratio"], given
            gear["layer"] = int(entry.get("layer", parent["layer"] + 1))
            gear["coaxial"] = parent["name"]
        else:
            if not math.isclose(module, parent["module"], rel_tol=1e-9):
                raise SpecError(f"{name}: module {module:g} cannot mesh with {parent['name']} module {parent['module']:g}")
            if gear["internal"] and parent["internal"]:
                raise SpecError(f"{name}: two ring gears cannot mesh")
            beta = math.radians(entry.get("angle_deg", 0.0))
            internal = gear["internal"] or parent["internal"]
            if internal:
                ring_z, pinion_z = (z, parent["teeth"]) if gear["internal"] else (parent["teeth"], z)
                if ring_z <= pinion_z:
                    raise SpecError(f"{name}: a ring needs more teeth than its pinion")
                distance = module * (ring_z - pinion_z) / 2.0
                gamma = beta + math.pi if gear["internal"] else beta
                gear["_theta"] = mesh_rotation_internal(gamma, parent["_theta"], parent["teeth"], z)
                gear["_ratio"] = parent["_ratio"] * Fraction(parent["teeth"], z)
            else:
                distance = module * (z + parent["teeth"]) / 2.0
                gear["_theta"] = mesh_rotation_external(beta, parent["_theta"], parent["teeth"], z)
                gear["_ratio"] = -parent["_ratio"] * Fraction(parent["teeth"], z)
            gear["centre"] = [parent["centre"][0] + distance * math.cos(beta),
                              parent["centre"][1] + distance * math.sin(beta)]
            gear["mesh"] = parent["name"]
            meshes.append(_pair_warnings(parent, gear, alpha, warnings))
        done[name] = gear

    # Extra meshes close loops: verify distance, speed and tooth phase, or the train is jammed.
    for entry in entries:
        for other_name in entry.get("also_mesh", []):
            a, b = done[entry["name"]], done.get(other_name)
            if b is None:
                raise SpecError(f"{entry['name']}: also_mesh names unknown gear '{other_name}'")
            internal = a["internal"] or b["internal"]
            dx, dy = b["centre"][0] - a["centre"][0], b["centre"][1] - a["centre"][1]
            want = a["module"] * (abs(a["teeth"] - b["teeth"]) if internal else a["teeth"] + b["teeth"]) / 2.0
            if not math.isclose(a["module"], b["module"]) or abs(math.hypot(dx, dy) - want) > 1e-3 * a["module"]:
                raise SpecError(f"{a['name']}+{b['name']}: centre distance {math.hypot(dx, dy):g} must be {want:g}")
            expected = a["_ratio"] * Fraction(a["teeth"], b["teeth"]) * (1 if internal else -1)
            if expected != b["_ratio"]:
                raise SpecError(f"{a['name']}+{b['name']}: locked train; the loop demands two different speeds")
            # phase_error wants the direction from ring centre to pinion centre for an internal pair.
            beta = math.atan2(-dy, -dx) if b["internal"] else math.atan2(dy, dx)
            error = phase_error(beta, a["_theta"], a["teeth"], b["_theta"], b["teeth"], internal)
            if error > 0.02:
                raise SpecError(f"{a['name']}+{b['name']}: teeth collide at rest ({error:.2f} pitch out of phase); "
                                f"change a tooth count or a centre angle")
            meshes.append(_pair_warnings(a, b, alpha, warnings))

    source = spec.get("input") or {}
    input_name = source.get("gear", entries[0]["name"])
    if input_name not in done:
        raise SpecError(f"input gear '{input_name}' does not exist")
    scale = done[input_name]["_ratio"]
    offset = done[input_name]["_theta"]
    for g in done.values():
        g["_ratio"] = g["_ratio"] / scale
    rpm = float(source.get("rpm", 10.0))
    gears = list(done.values())
    _finish(gears, spec, rpm, float(spec["fps"]), warnings)
    return {"kind": "train", "input": input_name, "input_rpm": rpm, "input_rest_rad": offset,
            "fps": spec["fps"], "pressure_angle_deg": alpha, "backlash": spec["backlash"],
            "gears": gears, "meshes": meshes, "warnings": warnings}


def planetary_speeds(z_sun: int, z_ring: int, fixed: str, driven: str) -> dict:
    """Speeds of sun, ring and carrier per unit speed of the driven member (Willis equation).

    w_sun*z_sun + w_ring*z_ring = w_carrier*(z_sun+z_ring)
    """
    members = {"sun", "ring", "carrier"}
    if fixed not in members or driven not in members or fixed == driven:
        raise SpecError("planetary: 'fixed' and 'input' must be two different members of sun, ring, carrier")
    free = (members - {fixed, driven}).pop()
    coefficient = {"sun": Fraction(z_sun), "ring": Fraction(z_ring), "carrier": Fraction(-(z_sun + z_ring))}
    speed = {fixed: Fraction(0), driven: Fraction(1)}
    speed[free] = -coefficient[driven] / coefficient[free]
    return speed


def _solve_planetary(spec: dict) -> dict:
    p = spec["planetary"]
    module = float(p.get("module", spec.get("module", 0)))
    if module <= 0:
        raise SpecError("planetary: module must be positive")
    zs, zp = _check_teeth("sun", p.get("sun")), _check_teeth("planet", p.get("planet"))
    zr = p.get("ring", zs + 2 * zp)
    if zr != zs + 2 * zp:
        raise SpecError(f"planetary: ring must have sun + 2*planet = {zs + 2 * zp} teeth, got {zr}")
    count = int(p.get("planets", 3))
    if count < 1:
        raise SpecError("planetary: needs at least one planet")
    if (zs + zr) % count:
        raise SpecError(f"planetary: (sun+ring) = {zs + zr} is not divisible by {count} planets, "
                        f"so they cannot be equally spaced")
    if count > 1 and zp + 2 >= (zs + zp) * math.sin(math.pi / count):
        raise SpecError(f"planetary: {count} planets of {zp} teeth collide with each other")
    speed = planetary_speeds(zs, zr, p.get("fixed", "ring"), p.get("input", "sun"))
    spin = speed["carrier"] - Fraction(zs, zp) * (speed["sun"] - speed["carrier"])
    arm = module * (zs + zp) / 2.0
    alpha = spec["pressure_angle_deg"]
    warnings: list[str] = []

    def member(name, z, centre, ratio, theta, internal=False):
        return {"name": name, "teeth": z, "module": module, "internal": internal, "layer": 0,
                "centre": centre, "_ratio": ratio, "_theta": theta}

    gears = [member("sun", zs, [0.0, 0.0], speed["sun"], 0.0)]
    for k in range(count):
        psi = TAU * k / count
        theta = mesh_rotation_external(psi, 0.0, zs, zp)
        planet = member(f"planet{k + 1}", zp, [arm * math.cos(psi), arm * math.sin(psi)], spin, theta)
        planet["carrier_angle_rad"] = psi
        gears.append(planet)
    ring_theta = mesh_rotation_internal(0.0, gears[1]["_theta"], zp, zr)
    gears.append(member("ring", zr, [0.0, 0.0], speed["ring"], ring_theta, internal=True))
    for planet in gears[1:-1]:
        error = phase_error(planet["carrier_angle_rad"], planet["_theta"], zp, ring_theta, zr, internal=True)
        if error > 1e-6:
            raise SpecError(f"planetary: {planet['name']} cannot mesh with the ring")
    meshes = [_pair_warnings(gears[0], gears[1], alpha, warnings),
              _pair_warnings(gears[1], gears[-1], alpha, warnings)]
    rpm = float(p.get("rpm", 10.0))
    # Aliasing is judged on what the eye sees: absolute speeds.
    _finish(gears, spec, rpm, float(spec["fps"]), warnings)
    carrier = speed["carrier"]
    return {"kind": "planetary", "input": p.get("input", "sun"), "fixed": p.get("fixed", "ring"),
            "input_rpm": rpm, "input_rest_rad": 0.0, "fps": spec["fps"], "pressure_angle_deg": alpha,
            "backlash": spec["backlash"], "gears": gears, "meshes": meshes, "warnings": warnings,
            "planets": count, "arm_radius": arm,
            "carrier": {"ratio": f"{carrier.numerator}/{carrier.denominator}", "ratio_value": float(carrier),
                        "rpm": float(carrier) * rpm, "driver_expression": _expression(0.0, carrier)}}


def with_backlash(input_angles, play: float, start: float | None = None) -> list[float]:
    """Driven-side angles when the drive has `play` radians of total slack (same ratio already applied).

    The output stays put until the input has taken up the slack, so it lags on every reversal.
    """
    if play < 0:
        raise SpecError("play cannot be negative")
    output, current = [], input_angles[0] if start is None and input_angles else (start or 0.0)
    for angle in input_angles:
        current = min(max(current, angle - play / 2.0), angle + play / 2.0)
        output.append(current)
    return output


# ---------------------------------------------------------------- interference measurement

def _inside(point, polygon) -> bool:
    x, y = point
    hit = False
    x1, y1 = polygon[-1]
    for x2, y2 in polygon:
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            hit = not hit
        x1, y1 = x2, y2
    return hit


def _distance_to_outline(point, polygon) -> float:
    x, y = point
    best = float("inf")
    x1, y1 = polygon[-1]
    for x2, y2 in polygon:
        dx, dy = x2 - x1, y2 - y1
        length = dx * dx + dy * dy
        t = 0.0 if length == 0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / length))
        best = min(best, math.hypot(x - x1 - t * dx, y - y1 - t * dy))
        x1, y1 = x2, y2
    return best


def place(outline, centre, rotation: float) -> list[tuple[float, float]]:
    c, s = math.cos(rotation), math.sin(rotation)
    return [(centre[0] + c * x - s * y, centre[1] + s * x + c * y) for x, y in outline]


def penetration(outline_a, a: dict, rot_a: float, centre_a, outline_b, b: dict, rot_b: float, centre_b) -> float:
    """Deepest overlap of two meshing gears, in length units. 0 means clear."""
    pa, pb = place(outline_a, centre_a, rot_a), place(outline_b, centre_b, rot_b)
    worst = 0.0

    def scan(points, other_polygon, other, other_centre, near):
        nonlocal worst
        for q in points:
            if not near(q):
                continue
            inside = _inside(q, other_polygon)
            # A ring's solid lies outside its inner outline.
            if inside != other["internal"]:
                worst = max(worst, _distance_to_outline(q, other_polygon))

    def near_for(other, other_centre):
        tip = other["radii"]["tip"]
        if other["internal"]:
            return lambda q: math.hypot(q[0] - other_centre[0], q[1] - other_centre[1]) >= tip * 0.999
        return lambda q: math.hypot(q[0] - other_centre[0], q[1] - other_centre[1]) <= tip * 1.001

    scan(pa, pb, b, centre_b, near_for(b, centre_b))
    scan(pb, pa, a, centre_a, near_for(a, centre_a))
    return worst


def pose(result: dict, gear: dict, input_angle: float) -> tuple[list[float], float]:
    """World centre and rotation of a gear after the input has turned by input_angle radians."""
    rotation = gear["rotation_rad"] + gear["ratio_value"] * input_angle
    centre = gear["centre"]
    if result["kind"] == "planetary" and "carrier_angle_rad" in gear:
        angle = gear["carrier_angle_rad"] + result["carrier"]["ratio_value"] * input_angle
        centre = [result["arm_radius"] * math.cos(angle), result["arm_radius"] * math.sin(angle)]
    return centre, rotation


def check(result: dict, steps: int = 24, flank_points: int = 12) -> dict:
    """Rotate through two tooth pitches of each pair and report the deepest overlap."""
    gears = {g["name"]: g for g in result["gears"]}
    outlines = {n: profile(g["teeth"], g["module"], result["pressure_angle_deg"], result["backlash"],
                           g["internal"], flank_points) for n, g in gears.items()}
    carrier = result.get("carrier", {}).get("ratio_value", 0.0)
    pairs = []
    for mesh in result["meshes"]:
        a, b = gears[mesh["a"]], gears[mesh["b"]]
        relative = abs(a["ratio_value"] - carrier) or abs(b["ratio_value"] - carrier)
        span = 2.0 * TAU / (a["teeth"] if a["ratio_value"] != carrier else b["teeth"]) / relative
        worst = 0.0
        for i in range(steps):
            angle = span * i / steps
            ca, ra = pose(result, a, angle)
            cb, rb = pose(result, b, angle)
            worst = max(worst, penetration(outlines[a["name"]], a, ra, ca, outlines[b["name"]], b, rb, cb))
        pairs.append({"a": a["name"], "b": b["name"], "max_penetration": worst,
                      "penetration_in_modules": worst / a["module"], "ok": worst / a["module"] <= 0.01})
    return {"pairs": pairs, "ok": all(p["ok"] for p in pairs), "steps": steps}


# ---------------------------------------------------------------- command line

def load(path: str) -> dict:
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as problem:
        raise SpecError(f"cannot read {path}: {problem}") from problem


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    one = sub.add_parser("solve", help="solve a train and print or save JSON")
    one.add_argument("spec")
    one.add_argument("--out", help="write the full solution as JSON")
    two = sub.add_parser("check", help="rotate the train and measure tooth overlap; exit 1 if any exceeds 0.01 module")
    two.add_argument("spec")
    two.add_argument("--steps", type=int, default=24)
    args = parser.parse_args(argv)
    try:
        result = solve(load(args.spec))
        if args.command == "check":
            report = check(result, args.steps)
            report["warnings"] = result["warnings"]
            print(json.dumps(report, indent=2))
            return 0 if report["ok"] else 1
    except SpecError as problem:
        print(f"error: {problem}", file=sys.stderr)
        return 2
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"{'gear':<10}{'teeth':>6}{'ratio':>9}{'rpm':>9}{'centre':>22}{'rest deg':>10}{'pitch/frame':>13}")
    for g in result["gears"]:
        centre = f"({g['centre'][0]:.4f}, {g['centre'][1]:.4f})"
        print(f"{g['name']:<10}{g['teeth']:>6}{g['ratio']:>9}{g['rpm']:>9.3f}{centre:>22}"
              f"{math.degrees(g['rotation_rad']):>10.3f}{g['teeth_per_frame']:>13.3f}")
    if "carrier" in result:
        print(f"carrier    ratio {result['carrier']['ratio']}  rpm {result['carrier']['rpm']:.3f}")
    for mesh in result["meshes"]:
        print(f"mesh {mesh['a']}+{mesh['b']}: contact ratio {mesh['contact_ratio']:.3f}")
    for line in result["warnings"]:
        print(f"warning: {line}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
