#!/usr/bin/env python3
"""Turn a button or trigger specification into per-frame travel and timed events.

    python actuation.py keys button.json --out button_keys.json

Spec (travel in mm, degrees or any unit; times in milliseconds):

    {"name": "key", "kind": "tactile", "travel": 4.0, "actuate": 2.0, "reset": 1.6,
     "bump": 1.2, "fps": 24, "lead_frames": 4, "press_ms": 125, "hold_ms": 250,
     "release_ms": 125, "rebound": 0.06, "tail_frames": 8}

kind: "linear" (even press), "tactile" (slows into `bump`, then snaps through), or
"trigger" (light take-up to `bump`, a held wall, then a sudden break).
Event `frame` is a sample index from 0. Keyed from scene frame 1 (the apply_rig.py default), sample 0
is frame 1, so `scene_frame` is one higher: use that one for sound and edit notes.
`actuate` fires on the way down and `reset` re-arms on the way up; reset must be shallower.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path


class ActuationError(ValueError):
    """The specification cannot produce a sensible actuation."""


def _smooth(u: float) -> float:
    return u * u * (3 - 2 * u)


def _segment(points: list[tuple[float, float, str]], t: float) -> float:
    """Piecewise motion through (time, value, ease-into) knots."""
    if t <= points[0][0]:
        return points[0][1]
    for (t0, v0, _), (t1, v1, ease) in zip(points, points[1:]):
        if t <= t1:
            u = 1.0 if t1 == t0 else (t - t0) / (t1 - t0)
            u = {"linear": u, "smooth": _smooth(u), "in": u * u, "out": 1 - (1 - u) ** 2}[ease]
            return v0 + (v1 - v0) * u
    return points[-1][1]


def validate(spec: dict) -> dict:
    s = {"kind": "linear", "fps": 24, "lead_frames": 4, "press_ms": 125, "hold_ms": 250, "release_ms": 125,
         "rebound": 0.05, "tail_frames": 8, **spec}
    if s["kind"] not in ("linear", "tactile", "trigger"):
        raise ActuationError("kind must be linear, tactile or trigger")
    for key in ("travel", "actuate", "reset", "fps", "press_ms", "release_ms"):
        if not isinstance(s.get(key), (int, float)) or s[key] <= 0:
            raise ActuationError(f"{key} must be a positive number")
    if s["actuate"] > s["travel"]:
        raise ActuationError("actuate is deeper than the total travel")
    if s["reset"] >= s["actuate"]:
        raise ActuationError("reset must be shallower than actuate (hysteresis), or the state chatters")
    if s["kind"] != "linear":
        s.setdefault("bump", 0.6 * s["actuate"])
        if not 0 < s["bump"] < s["actuate"]:
            raise ActuationError("bump must lie between 0 and actuate")
    if not 0 <= s["rebound"] < 0.3 or s["hold_ms"] < 0:
        raise ActuationError("rebound is a fraction of travel below 0.3; hold_ms cannot be negative")
    return s


def knots(spec: dict) -> list[tuple[float, float, str]]:
    """(seconds, travel, easing) knots for one press and release."""
    s = validate(spec)
    total, fps = s["travel"], s["fps"]
    start = s["lead_frames"] / fps
    press, hold, release = s["press_ms"] / 1000, s["hold_ms"] / 1000, s["release_ms"] / 1000
    rows = [(0.0, 0.0, "linear"), (start, 0.0, "linear")]
    if s["kind"] == "linear":
        rows.append((start + press, total, "smooth"))
    elif s["kind"] == "tactile":
        rows.append((start + 0.7 * press, s["bump"], "out"))       # resistance builds, finger slows
        rows.append((start + press, total, "in"))                   # dome gives way
    else:
        rows.append((start + 0.45 * press, s["bump"], "smooth"))    # take-up
        rows.append((start + 0.85 * press, s["bump"] + 0.1 * (s["actuate"] - s["bump"]), "linear"))  # wall
        rows.append((start + press, total, "in"))                   # break and over-travel
    down = start + press
    rows.append((down + hold, total, "linear"))
    up = down + hold + release
    rows.append((up, 0.0, "in"))                                    # spring-driven, fastest at the stop
    if s["rebound"] > 0:
        bounce = 2.0 / fps
        rows.append((up + bounce, s["rebound"] * total, "out"))     # leaves the stop
        rows.append((up + 2 * bounce, 0.0, "in"))
    return rows


def sample(spec: dict) -> dict:
    s = validate(spec)
    rows = knots(s)
    fps = s["fps"]
    last = int(math.ceil(rows[-1][0] * fps)) + s["tail_frames"]
    values = [_segment(rows, f / fps) for f in range(last + 1)]
    events, pressed = [], False
    for frame, value in enumerate(values):
        if not pressed and value >= s["actuate"] - 1e-9:
            pressed = True
            events.append({"frame": frame, "scene_frame": frame + 1, "event": "actuate"})
        elif pressed and value <= s["reset"] + 1e-9:
            pressed = False
            events.append({"frame": frame, "scene_frame": frame + 1, "event": "reset"})
    warnings = []
    if not events:
        warnings.append("no frame reaches the actuation point; lengthen press_ms or hold_ms")
    press_frames = s["press_ms"] / 1000 * fps
    if press_frames < 2:
        warnings.append(f"the press lasts {press_frames:.1f} frames and will read as a jump cut")
    if s["hold_ms"] / 1000 * fps < 3:
        warnings.append("held for under 3 frames; the eye will miss that it was pressed")
    return {"name": s.get("name", "control"), "kind": s["kind"], "fps": fps, "travel": s["travel"],
            "actuate": s["actuate"], "reset": s["reset"], "values": values, "events": events,
            "state": _states(len(values), events), "warnings": warnings}


def _states(count: int, events: list[dict]) -> list[int]:
    changes = {e["frame"]: 1 if e["event"] == "actuate" else 0 for e in events}
    state, out = 0, []
    for frame in range(count):
        state = changes.get(frame, state)
        out.append(state)
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    one = sub.add_parser("keys", help="sample travel per frame and list actuate/reset events")
    one.add_argument("spec")
    one.add_argument("--out", help="write the samples as JSON")
    args = parser.parse_args(argv)
    try:
        result = sample(json.loads(Path(args.spec).read_text(encoding="utf-8")))
    except (ActuationError, OSError, ValueError) as problem:
        print(f"error: {problem}", file=sys.stderr)
        return 2
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8")
    print(f"{result['name']}: {len(result['values'])} frames at {result['fps']:g} fps")
    for event in result["events"]:
        print(f"  sample {event['frame']:>3} (scene frame {event['scene_frame']} when keyed from frame 1)  "
              f"{event['event']}")
    print("  travel " + " ".join(f"{v:.2f}" for v in result["values"]))
    for line in result["warnings"]:
        print(f"warning: {line}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
