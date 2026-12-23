#!/usr/bin/env python3
"""Design a disc cam with a translating roller follower from a motion program.

    python cam.py design cam_program.json --out cam.json

Program (degrees of cam rotation; lengths in one unit; the lifts must return to zero):

    {"base_radius": 1.0, "roller_radius": 0.2, "offset": 0.0,
     "segments": [{"type": "rise", "deg": 90, "lift": 0.4, "law": "cycloidal"},
                  {"type": "dwell", "deg": 60},
                  {"type": "return", "deg": 120, "law": "poly345"},
                  {"type": "dwell", "deg": 90}]}

The cam turns counter-clockwise; the follower sits above it, moves along +Y, and is offset
along +X. `base_radius` is the base circle of the cam surface; the roller centre starts at
base_radius + roller_radius from the axis. Exit code 1 means the cam has a design fault.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path


class CamError(ValueError):
    """The motion program is inconsistent."""


# Normalised motion laws: u in [0, 1] -> (displacement, velocity, acceleration).
def _cycloidal(u):
    w = 2 * math.pi
    return u - math.sin(w * u) / w, 1 - math.cos(w * u), w * math.sin(w * u)


def _harmonic(u):
    return (1 - math.cos(math.pi * u)) / 2, math.pi / 2 * math.sin(math.pi * u), math.pi ** 2 / 2 * math.cos(math.pi * u)


def _poly345(u):
    return (u ** 3 * (10 - 15 * u + 6 * u * u), 30 * u * u * (1 - u) ** 2,
            60 * u * (1 - u) * (1 - 2 * u))


def _poly4567(u):
    return (u ** 4 * (35 - 84 * u + 70 * u * u - 20 * u ** 3), 140 * u ** 3 * (1 - u) ** 3,
            420 * u * u * (1 - u) ** 2 * (1 - 2 * u))


LAWS = {"cycloidal": _cycloidal, "harmonic": _harmonic, "poly345": _poly345, "poly4567": _poly4567}


def motion(program: dict, angle: float) -> tuple[float, float, float]:
    """Follower displacement, ds/dtheta and d2s/dtheta2 at a cam angle in radians."""
    degrees = math.degrees(angle) % 360.0
    level, start = 0.0, 0.0
    for segment in program["segments"]:
        span = float(segment["deg"])
        change = segment.get("_change", 0.0)
        if degrees < start + span:
            if segment["type"] == "dwell":
                return level, 0.0, 0.0
            s, v, a = LAWS[segment.get("law", "cycloidal")]((degrees - start) / span)
            beta = math.radians(span)
            return level + change * s, change * v / beta, change * a / beta ** 2
        start += span
        level += change
    return level, 0.0, 0.0


def prepare(program: dict) -> dict:
    """Validate the program and resolve the signed lift of every segment."""
    program = json.loads(json.dumps(program))
    segments = program.get("segments") or []
    for key in ("base_radius", "roller_radius"):
        if not program.get(key, 0) > 0:
            raise CamError(f"{key} must be positive")
    program.setdefault("offset", 0.0)
    if abs(program["offset"]) >= program["base_radius"] + program["roller_radius"]:
        raise CamError("offset must be smaller than base_radius + roller_radius")
    total = sum(float(s.get("deg", 0)) for s in segments)
    if not segments or abs(total - 360.0) > 1e-9:
        raise CamError(f"segment angles add to {total:g}, they must add to 360")
    level = 0.0
    for number, segment in enumerate(segments):
        kind = segment.get("type")
        if kind not in ("rise", "dwell", "return") or not float(segment.get("deg", 0)) > 0:
            raise CamError(f"segment {number}: type must be rise, dwell or return with deg above 0")
        if kind != "dwell" and segment.get("law", "cycloidal") not in LAWS:
            raise CamError(f"segment {number}: law must be one of {sorted(LAWS)}")
        if kind == "rise":
            change = float(segment.get("lift", 0))
            if change <= 0:
                raise CamError(f"segment {number}: a rise needs a positive lift")
        elif kind == "return":
            change = -float(segment.get("lift", level))
        else:
            change = 0.0
        segment["_change"] = change
        level += change
        if level < -1e-9:
            raise CamError(f"segment {number}: follower would drop below the base circle")
    if abs(level) > 1e-9:
        raise CamError(f"follower ends {level:g} above where it started; add a return")
    return program


def design(program: dict, samples: int = 720) -> dict:
    p = prepare(program)
    base, roller, offset = p["base_radius"], p["roller_radius"], p["offset"]
    y0 = math.sqrt((base + roller) ** 2 - offset ** 2)
    step = 2 * math.pi / samples
    pitch, rows = [], []
    for i in range(samples):
        theta = i * step
        s, ds, dds = motion(p, theta)
        # Roller centre expressed in the cam's own frame (undo the cam rotation).
        x, y = offset, y0 + s
        c, sn = math.cos(theta), math.sin(theta)
        pitch.append((c * x + sn * y, -sn * x + c * y))
        pressure = math.degrees(math.atan2(ds - offset, y0 + s))
        rows.append({"cam_deg": math.degrees(theta), "lift": s, "ds": ds, "dds": dds, "pressure_deg": pressure})
    profile, min_curvature = [], float("inf")
    for i in range(samples):
        (px, py), (x, y), (nx, ny) = pitch[i - 1], pitch[i], pitch[(i + 1) % samples]
        tx, ty = nx - px, ny - py
        length = math.hypot(tx, ty)
        # The pitch curve runs clockwise in the cam frame, so (ty, -tx) points to the axis.
        ux, uy = ty / length, -tx / length
        profile.append((x + roller * ux, y + roller * uy))
        a, b = math.hypot(x - px, y - py), math.hypot(nx - x, ny - y)
        cross = (x - px) * (ny - y) - (y - py) * (nx - x)
        if cross < -1e-15:  # convex for a clockwise curve
            min_curvature = min(min_curvature, a * b * length / (2 * abs(cross)))
    worst_pressure = max(abs(r["pressure_deg"]) for r in rows)
    rises = max(abs(r["pressure_deg"]) for r in rows if r["ds"] >= 0)
    warnings, faults = [], []
    if min_curvature <= roller:
        faults.append(f"undercut: pitch curve radius falls to {min_curvature:.4g}, not above the roller radius "
                      f"{roller:g}; enlarge base_radius or lengthen the segment")
    elif min_curvature < 1.5 * roller:
        warnings.append(f"sharp nose: pitch curve radius {min_curvature:.4g} is under 1.5 roller radii")
    if rises > 30:
        warnings.append(f"pressure angle reaches {rises:.1f} deg on the rise; keep a translating follower at 30 "
                        f"or less by enlarging base_radius or offsetting the follower")
    if any(s.get("law") == "harmonic" for s in p["segments"] if s["type"] != "dwell"):
        warnings.append("harmonic motion jumps in acceleration next to a dwell; it shows as a tick. "
                        "Use cycloidal or poly345")
    return {"kind": "cam", "base_radius": base, "roller_radius": roller, "offset": offset,
            "follower_y0": y0, "max_lift": max(r["lift"] for r in rows),
            "max_pressure_deg": worst_pressure, "max_rise_pressure_deg": rises,
            "min_pitch_radius": None if math.isinf(min_curvature) else min_curvature,
            "warnings": warnings, "faults": faults, "profile": profile, "samples": rows,
            "program": p}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    one = sub.add_parser("design", help="profile, pressure angle and curvature from a motion program")
    one.add_argument("program")
    one.add_argument("--samples", type=int, default=720)
    one.add_argument("--out", help="write profile and samples as JSON")
    args = parser.parse_args(argv)
    try:
        if args.samples < 36:
            raise CamError("use at least 36 samples")
        result = design(json.loads(Path(args.program).read_text(encoding="utf-8")), args.samples)
    except (CamError, OSError, ValueError, KeyError) as problem:
        print(f"error: {problem}", file=sys.stderr)
        return 2
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8")
    summary = {k: v for k, v in result.items() if k not in ("profile", "samples", "program")}
    print(json.dumps(summary, indent=2))
    return 1 if result["faults"] else 0


if __name__ == "__main__":
    sys.exit(main())
