#!/usr/bin/env python3
"""Solve four-bar and slider-crank linkages in closed form, for animation.

    python linkage.py fourbar --ground 4 --crank 1.5 --coupler 3.5 --rocker 3 --out fourbar.json
    python linkage.py slider  --crank 1 --rod 3 --offset 0.3

Frame: crank pivot A at the origin, rocker pivot D at (ground, 0). `branch` +1 puts the
coupler-rocker joint C to the left of the line B->D, -1 to the right; a real linkage never
changes branch without being taken apart. Lengths share one unit; angles are degrees on the
command line and radians in the driver expressions, where t is the crank angle.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

DRIVER_LIMIT = 255  # characters Blender stores in Driver.expression


class LinkageError(ValueError):
    """The lengths cannot be assembled, or not at the requested crank angle."""


def grashof(ground: float, crank: float, coupler: float, rocker: float) -> str:
    """Classify a four-bar by the Grashof condition (shortest + longest vs the other two)."""
    lengths = {"ground": ground, "crank": crank, "coupler": coupler, "rocker": rocker}
    ordered = sorted(lengths.values())
    total_extremes, total_middle = ordered[0] + ordered[3], ordered[1] + ordered[2]
    if math.isclose(total_extremes, total_middle, rel_tol=1e-9):
        return "change-point"
    if total_extremes > total_middle:
        return "non-grashof (triple rocker)"
    shortest = min(lengths, key=lengths.get)
    return {"ground": "drag-link (double crank)", "crank": "crank-rocker",
            "rocker": "rocker-crank (rocker is the revolving link)", "coupler": "grashof double rocker"}[shortest]


def fourbar_position(theta: float, ground: float, crank: float, coupler: float, rocker: float,
                     branch: int = 1) -> dict:
    """Joint positions and link angles at crank angle theta (radians)."""
    bx, by = crank * math.cos(theta), crank * math.sin(theta)
    span = math.hypot(ground - bx, by)
    if span > coupler + rocker + 1e-12 or span < abs(coupler - rocker) - 1e-12 or span == 0:
        raise LinkageError(f"cannot assemble at crank {math.degrees(theta):.1f} deg: B to D is {span:.4g}, "
                           f"coupler and rocker reach {abs(coupler - rocker):.4g} to {coupler + rocker:.4g}")
    base = math.atan2(-by, ground - bx)
    cos_coupler = max(-1.0, min(1.0, (coupler ** 2 - rocker ** 2 + span ** 2) / (2 * coupler * span)))
    theta3 = base + branch * math.acos(cos_coupler)
    cos_rocker = max(-1.0, min(1.0, (rocker ** 2 - coupler ** 2 + span ** 2) / (2 * rocker * span)))
    # pi + base keeps the angle continuous over a full turn when the ground link is longer than the crank.
    theta4 = math.pi + base - branch * math.acos(cos_rocker)
    cos_mu = max(-1.0, min(1.0, (coupler ** 2 + rocker ** 2 - span ** 2) / (2 * coupler * rocker)))
    return {"b": (bx, by), "c": (ground + rocker * math.cos(theta4), rocker * math.sin(theta4)),
            "coupler_angle": theta3, "rocker_angle": theta4, "transmission_angle": math.acos(cos_mu)}


def coupler_point(position: dict, along: float, across: float) -> tuple[float, float]:
    """A point fixed to the coupler: `along` from B towards C, `across` to its left."""
    c, s = math.cos(position["coupler_angle"]), math.sin(position["coupler_angle"])
    return (position["b"][0] + along * c - across * s, position["b"][1] + along * s + across * c)


def _number(value: float) -> str:
    return f"{value:.9g}"


def fourbar_drivers(ground: float, crank: float, coupler: float, rocker: float, branch: int = 1) -> dict:
    """Expressions in Blender's simple-expression subset (no ** or %), with t the crank angle."""
    g, a, b, c = map(_number, (ground, crank, coupler, rocker))
    span2 = f"({g}*{g}+{a}*{a}-2*{g}*{a}*cos(t))"
    base = f"atan2(-{a}*sin(t),{g}-{a}*cos(t))"
    sign, anti = ("+", "-") if branch > 0 else ("-", "+")
    result = {
        "pin_b_x": f"{a}*cos(t)",
        "pin_b_y": f"{a}*sin(t)",
        "coupler_angle": f"{base}{sign}acos(clamp(({b}*{b}-{c}*{c}+{span2})/(2*{b}*sqrt{span2}),-1,1))",
        "rocker_angle": f"pi+{base}{anti}acos(clamp(({c}*{c}-{b}*{b}+{span2})/(2*{c}*sqrt{span2}),-1,1))",
    }
    for key, expression in result.items():
        if len(expression) > DRIVER_LIMIT:
            raise LinkageError(f"{key} expression is {len(expression)} characters; Blender keeps {DRIVER_LIMIT}. "
                               f"Round the link lengths to fewer digits")
    return result


def crank_ranges(ground: float, crank: float, coupler: float, rocker: float) -> list[list[float]]:
    """Crank angles (degrees) at which the loop assembles; two mirrored arcs when 0 and 180 are both out.

    B to D must lie between |coupler - rocker| and coupler + rocker, which bounds cos(crank angle).
    """
    def cosine(span):
        return (ground ** 2 + crank ** 2 - span ** 2) / (2 * ground * crank)

    low, high = cosine(coupler + rocker), cosine(abs(coupler - rocker))
    if low > 1 or high < -1:
        return []
    near = math.degrees(math.acos(min(1.0, high)))   # smallest angle from the ground line
    far = math.degrees(math.acos(max(-1.0, low)))    # largest angle from the ground line
    if near == 0 and far == 180:
        return [[0.0, 360.0]]
    if near == 0:
        return [[-far, far]]
    if far == 180:
        return [[near, 360.0 - near]]
    return [[near, far], [-far, -near]]


def fourbar_solve(ground: float, crank: float, coupler: float, rocker: float, branch: int = 1,
                  samples: int = 360, point: tuple[float, float] | None = None) -> dict:
    for name, value in (("ground", ground), ("crank", crank), ("coupler", coupler), ("rocker", rocker)):
        if value <= 0:
            raise LinkageError(f"{name} length must be positive")
    if branch not in (1, -1):
        raise LinkageError("branch must be 1 or -1")
    longest = max(ground, crank, coupler, rocker)
    if longest >= ground + crank + coupler + rocker - longest:
        raise LinkageError("the longest link is longer than the other three together")
    positions, reachable = [], []
    for i in range(samples):
        theta = 2 * math.pi * i / samples
        try:
            p = fourbar_position(theta, ground, crank, coupler, rocker, branch)
        except LinkageError:
            continue
        reachable.append(i)
        row = {"crank_deg": 360.0 * i / samples, "coupler_deg": math.degrees(p["coupler_angle"]),
               "rocker_deg": math.degrees(p["rocker_angle"]),
               "transmission_deg": math.degrees(p["transmission_angle"])}
        if point:
            row["point"] = list(coupler_point(p, *point))
        positions.append(row)
    arcs = crank_ranges(ground, crank, coupler, rocker)
    full_turn = arcs == [[0.0, 360.0]] and len(reachable) == samples
    warnings = []
    if not full_turn:
        text = " or ".join(f"{a:.1f} to {b:.1f} deg" for a, b in arcs)
        warnings.append(f"the crank cannot make a full turn: it assembles only from {text}. Key it as a rocker "
                        f"inside that arc and stay a few degrees off the ends, where the rocker speed is unbounded")
    if full_turn:
        # B-to-D is shortest at crank 0 and longest at 180 deg, so the extremes of mu are there.
        ends = [math.degrees(fourbar_position(t, ground, crank, coupler, rocker, branch)["transmission_angle"])
                for t in (0.0, math.pi)]
        low, high = min(ends), max(ends)
    else:
        # At the ends of the arc coupler and rocker line up, so the full arc always reaches 0 or 180 deg.
        # Judge the angles actually used: read "samples" over the arc that is keyed.
        angles = [r["transmission_deg"] for r in positions]
        if not angles:
            raise LinkageError("no sampled crank angle assembles; raise --samples")
        low, high = min(angles), max(angles)
    worst = max(abs(90 - low), abs(90 - high))
    if worst > 50 and full_turn:
        warnings.append(f"transmission angle runs {low:.1f} to {high:.1f} deg; more than 50 deg away from 90 "
                        f"looks like it should jam and whips the rocker")
    if crank >= ground:
        warnings.append("ground is not longer than the crank: rocker_angle wraps by 360 deg; unwrap before baking")
    rockers = [r["rocker_deg"] for r in positions]
    out = {"kind": "fourbar", "ground": ground, "crank": crank, "coupler": coupler, "rocker": rocker,
           "branch": branch, "type": grashof(ground, crank, coupler, rocker), "full_turn": full_turn,
           "crank_range_deg": arcs,
           "transmission_deg": [low, high], "rocker_range_deg": [min(rockers), max(rockers)] if rockers else None,
           "drivers": fourbar_drivers(ground, crank, coupler, rocker, branch),
           "samples": positions, "warnings": warnings}
    if point:
        out["point"] = list(point)
    return out


def slider_position(theta: float, crank: float, rod: float, offset: float = 0.0) -> dict:
    """Slider-crank: slider moves on the line y = offset; returns x, rod angle and pin position."""
    py = crank * math.sin(theta)
    rise = offset - py
    if abs(rise) > rod:
        raise LinkageError(f"rod cannot reach the slide at crank {math.degrees(theta):.1f} deg")
    px = crank * math.cos(theta)
    return {"pin": (px, py), "x": px + math.sqrt(rod * rod - rise * rise), "rod_angle": math.asin(rise / rod)}


def slider_solve(crank: float, rod: float, offset: float = 0.0, samples: int = 360) -> dict:
    if crank <= 0 or rod <= 0:
        raise LinkageError("crank and rod must be positive")
    if rod < crank + abs(offset):
        raise LinkageError("rod must be at least crank + |offset| for the crank to turn fully")
    rows = []
    for i in range(samples):
        p = slider_position(2 * math.pi * i / samples, crank, rod, offset)
        rows.append({"crank_deg": 360.0 * i / samples, "x": p["x"], "rod_deg": math.degrees(p["rod_angle"])})
    far = math.sqrt((rod + crank) ** 2 - offset ** 2)
    near = math.sqrt(max((rod - crank) ** 2 - offset ** 2, 0.0))
    worst = math.degrees(math.asin(min(1.0, (crank + abs(offset)) / rod)))
    warnings = []
    if worst > 40:
        warnings.append(f"rod leans {worst:.1f} deg from the slide; over 40 deg reads as binding, lengthen the rod")
    a, l, e = map(_number, (crank, rod, offset))
    return {"kind": "slider", "crank": crank, "rod": rod, "offset": offset, "stroke": far - near,
            "x_range": [near, far], "max_rod_angle_deg": worst,
            "drivers": {"pin_b_x": f"{a}*cos(t)", "pin_b_y": f"{a}*sin(t)",
                        "slider_x": f"{a}*cos(t)+sqrt({l}*{l}-({e}-{a}*sin(t))*({e}-{a}*sin(t)))",
                        "rod_angle": f"asin(({e}-{a}*sin(t))/{l})"},
            "samples": rows, "warnings": warnings}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    four = sub.add_parser("fourbar", help="four-bar linkage")
    for name in ("ground", "crank", "coupler", "rocker"):
        four.add_argument(f"--{name}", type=float, required=True)
    four.add_argument("--branch", type=int, choices=(1, -1), default=1)
    four.add_argument("--point", type=float, nargs=2, metavar=("ALONG", "ACROSS"), help="trace a coupler point")
    slide = sub.add_parser("slider", help="slider-crank")
    slide.add_argument("--crank", type=float, required=True)
    slide.add_argument("--rod", type=float, required=True)
    slide.add_argument("--offset", type=float, default=0.0)
    for one in (four, slide):
        one.add_argument("--samples", type=int, default=360)
        one.add_argument("--out", help="write the full solution as JSON")
    args = parser.parse_args(argv)
    try:
        if args.command == "fourbar":
            result = fourbar_solve(args.ground, args.crank, args.coupler, args.rocker, args.branch,
                                   args.samples, tuple(args.point) if args.point else None)
        else:
            result = slider_solve(args.crank, args.rod, args.offset, args.samples)
    except LinkageError as problem:
        print(f"error: {problem}", file=sys.stderr)
        return 2
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({k: v for k, v in result.items() if k != "samples"}, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
