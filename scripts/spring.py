#!/usr/bin/env python3
"""Damped settles, hard-stop bounces and coil-spring geometry, sampled to frames.

    python spring.py settle --overshoot 0.12 --settle-frames 14 --fps 24 --out settle.json
    python spring.py bounce --frames-to-impact 6 --restitution 0.35 --fps 24
    python spring.py coil --wire 0.08 --diameter 0.8 --active 6 --free 2.0 --compressed 1.2

`settle` designs a unit step response (0 -> 1) from how it should look: the peak overshoot
fraction and the frame by which it stays within --tolerance. `bounce` is a part driven into an
end stop by a constant force. `coil` checks a squared (closed, unground) compression spring.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path


class SpringError(ValueError):
    """The requested motion or spring is not physically possible."""


def zeta_from_overshoot(overshoot: float) -> float:
    """Damping ratio giving a peak overshoot fraction (0 < overshoot < 1); 0 gives critical damping."""
    if not 0 <= overshoot < 1:
        raise SpringError("overshoot is a fraction from 0 up to, not including, 1")
    if overshoot == 0:
        return 1.0
    log = math.log(overshoot)
    return -log / math.sqrt(math.pi ** 2 + log ** 2)


def overshoot_from_zeta(zeta: float) -> float:
    return 0.0 if zeta >= 1 else math.exp(-math.pi * zeta / math.sqrt(1 - zeta * zeta))


def response(t: float, zeta: float, omega: float, x0: float = 0.0, v0: float = 0.0, target: float = 1.0) -> float:
    """Exact position of m x'' + c x' + k (x - target) = 0 with omega = sqrt(k/m), zeta = c/(2 sqrt(km))."""
    y0 = x0 - target
    if abs(zeta - 1.0) < 1e-9:
        return target + (y0 + (v0 + omega * y0) * t) * math.exp(-omega * t)
    if zeta < 1:
        wd = omega * math.sqrt(1 - zeta * zeta)
        return target + math.exp(-zeta * omega * t) * (
            y0 * math.cos(wd * t) + (v0 + zeta * omega * y0) / wd * math.sin(wd * t))
    root = omega * math.sqrt(zeta * zeta - 1)
    r1, r2 = -zeta * omega + root, -zeta * omega - root
    c1 = (v0 - r2 * y0) / (r1 - r2)
    return target + c1 * math.exp(r1 * t) + (y0 - c1) * math.exp(r2 * t)


def settle_time(zeta: float, omega: float, tolerance: float = 0.02) -> float:
    """Last time the unit step response is more than `tolerance` from 1."""
    horizon = 40.0 / (omega * min(zeta, 1.0 / max(zeta, 1.0)))
    steps = 20000
    for i in range(steps, -1, -1):
        t = horizon * i / steps
        if abs(response(t, zeta, omega) - 1.0) > tolerance:
            return t + horizon / steps
    return 0.0


def design_settle(overshoot: float, settle_frames: int, fps: float, tolerance: float = 0.02) -> dict:
    if settle_frames < 2 or fps <= 0 or not 0 < tolerance < 1:
        raise SpringError("need settle_frames >= 2, a positive fps and a tolerance between 0 and 1")
    zeta = zeta_from_overshoot(overshoot)
    # settle time scales as 1/omega, so solve once at omega = 1 and rescale.
    omega = settle_time(zeta, 1.0, tolerance) / (settle_frames / fps)
    values = [response(f / fps, zeta, omega) for f in range(settle_frames + 1)]
    frequency = omega * math.sqrt(max(1 - zeta * zeta, 0.0)) / (2 * math.pi)
    warnings = []
    if frequency > 0 and fps / frequency < 4:
        warnings.append(f"{fps / frequency:.1f} frames per oscillation: the ring will alias. "
                        f"Allow more settle frames or less overshoot")
    peak = max(values)
    if overshoot and peak - 1 < overshoot * 0.75:
        warnings.append(f"the frame samples only reach {peak - 1:.3f} overshoot of {overshoot:g}; "
                        f"the peak falls between frames")
    return {"kind": "settle", "zeta": zeta, "omega": omega, "stiffness_per_unit_mass": omega ** 2,
            "damping_per_unit_mass": 2 * zeta * omega, "damped_frequency_hz": frequency, "fps": fps,
            "frames": values, "sampled_peak": peak, "warnings": warnings}


def bounce(frames_to_impact: int, restitution: float, fps: float, travel: float = 1.0,
           min_height: float = 0.005) -> dict:
    """A part starting at rest at 0, constant acceleration into a stop at `travel`.

    Rebound speed is restitution x impact speed. The first impact lands exactly on a frame.
    """
    if frames_to_impact < 1 or not 0 <= restitution < 1 or fps <= 0 or travel <= 0:
        raise SpringError("need frames_to_impact >= 1, 0 <= restitution < 1, fps > 0 and travel > 0")
    first = frames_to_impact / fps
    accel = 2 * travel / first ** 2
    impacts = [{"time": first, "speed": accel * first}]
    speed = accel * first * restitution
    while speed ** 2 / (2 * accel) > travel * min_height and len(impacts) < 20:
        impacts.append({"time": impacts[-1]["time"] + 2 * speed / accel, "speed": speed})
        speed *= restitution

    def position(t: float) -> float:
        if t <= first:
            return 0.5 * accel * t * t
        for hit in impacts:
            up = restitution * hit["speed"]
            if t < hit["time"] + 2 * up / accel:
                tau = t - hit["time"]
                return travel - up * tau + 0.5 * accel * tau * tau
        return travel

    last = impacts[-1]["time"] + 2 * restitution * impacts[-1]["speed"] / accel
    count = int(math.ceil(last * fps)) + 1
    warnings = []
    if len(impacts) > 1 and (impacts[1]["time"] - first) * fps < 2:
        warnings.append("the first rebound lasts under 2 frames and will not read; raise restitution or fps")
    return {"kind": "bounce", "fps": fps, "acceleration": accel, "impacts": impacts,
            "impact_frames": [round(h["time"] * fps, 3) for h in impacts],
            "total_time_ideal": first * (1 + restitution) / (1 - restitution),
            "frames": [position(f / fps) for f in range(count + 1)], "warnings": warnings}


def coil_check(wire: float, diameter: float, active: float, free: float, compressed: float | None = None,
               shear_modulus: float | None = None) -> dict:
    """Squared (closed, unground) helical compression spring: one dead coil at each end.

    Solid length (total coils + 1) * wire; rate G d^4 / (8 D^3 n) with n active coils.
    """
    if min(wire, diameter, active, free) <= 0:
        raise SpringError("wire, diameter, active coils and free length must be positive")
    total = active + 2
    solid = (total + 1) * wire
    pitch = (free - 3 * wire) / active
    if free <= solid:
        raise SpringError(f"free length {free:g} is not above the solid length {solid:g}")
    result = {"kind": "coil", "total_coils": total, "active_coils": active, "solid_length": solid,
              "free_pitch": pitch, "spring_index": diameter / wire, "max_deflection": free - solid,
              "warnings": []}
    if not 4 <= diameter / wire <= 12:
        result["warnings"].append(f"spring index D/d is {diameter / wire:.1f}; real springs sit around 4 to 12")
    if shear_modulus:
        result["rate"] = shear_modulus * wire ** 4 / (8 * diameter ** 3 * active)
    if compressed is not None:
        if compressed > free:
            raise SpringError("compressed length is longer than the free length")
        result["compressed_pitch"] = (compressed - 3 * wire) / active
        result["coil_clearance"] = result["compressed_pitch"] - wire
        result["travel"] = free - compressed
        if compressed < solid:
            raise SpringError(f"coil bind: {compressed:g} is below the solid length {solid:g}; "
                              f"the coils would pass through each other")
        if compressed < solid + 0.15 * (free - solid):
            result["warnings"].append("within 15% of solid; leave clearance so the coils still read as separate")
    return result


def coil_points(wire: float, diameter: float, active: float, length: float, per_turn: int = 24) -> list:
    """Centreline of the spring along +Z from z = wire/2 to z = length - wire/2.

    The height of every point is linear in `length`, so a shape key between the free and the
    compressed curve gives the exact centreline at every value in between.
    """
    total = active + 2
    pitch = (length - 3 * wire) / active
    if pitch < wire - 1e-9:
        raise SpringError(f"length {length:g} is below solid {(total + 1) * wire:g}")
    points = []
    count = int(round(total * per_turn))
    for i in range(count + 1):
        turn = total * i / count
        dead_below = min(turn, 1.0)
        live = max(0.0, min(turn - 1.0, active))
        dead_above = max(0.0, turn - 1.0 - active)
        z = wire / 2 + (dead_below + dead_above) * wire + live * pitch
        angle = 2 * math.pi * turn
        points.append((diameter / 2 * math.cos(angle), diameter / 2 * math.sin(angle), z))
    return points


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    one = sub.add_parser("settle", help="damped step response from overshoot and settle frames")
    one.add_argument("--overshoot", type=float, required=True, help="peak overshoot fraction, 0 for critical")
    one.add_argument("--settle-frames", type=int, required=True)
    one.add_argument("--tolerance", type=float, default=0.02)
    two = sub.add_parser("bounce", help="constant force into an end stop with rebounds")
    two.add_argument("--frames-to-impact", type=int, required=True)
    two.add_argument("--restitution", type=float, required=True)
    two.add_argument("--travel", type=float, default=1.0)
    three = sub.add_parser("coil", help="solid length, pitch, coil bind and rate")
    three.add_argument("--wire", type=float, required=True)
    three.add_argument("--diameter", type=float, required=True, help="mean coil diameter")
    three.add_argument("--active", type=float, required=True)
    three.add_argument("--free", type=float, required=True)
    three.add_argument("--compressed", type=float)
    three.add_argument("--shear-modulus", type=float, help="adds the spring rate, in matching units")
    for command in (one, two):
        command.add_argument("--fps", type=float, default=24.0)
    for command in (one, two, three):
        command.add_argument("--out", help="also write the JSON to a file")
    args = parser.parse_args(argv)
    try:
        if args.command == "settle":
            result = design_settle(args.overshoot, args.settle_frames, args.fps, args.tolerance)
        elif args.command == "bounce":
            result = bounce(args.frames_to_impact, args.restitution, args.fps, args.travel)
        else:
            result = coil_check(args.wire, args.diameter, args.active, args.free, args.compressed,
                                args.shear_modulus)
    except SpringError as problem:
        print(f"error: {problem}", file=sys.stderr)
        return 2
    text = json.dumps(result, indent=2)
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(text + "\n", encoding="utf-8")
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
