"""A planetary reducer turns a cam that lifts a sprung follower into a limit switch.

    blender -b -t 4 --python-exit-code 1 --python reducer_switch.py -- \
        --report report.json --frames frames/ --still hero.png --still-frame 52 --save shot.blend

One animated number (the sun angle) drives everything. The switch and its lamp use separate
make and break heights, so the light cannot chatter at the threshold.
"""
import argparse
import json
import math
import sys
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[2] / "scripts"
sys.path.insert(0, str(SCRIPTS))

import bpy

import blender_parts as parts
import build_mechanism as build
import cam as cam_math
import gear_train

FRAMES, FPS = 96, 24
SUN_TEETH_PER_FRAME = 0.229  # below the 0.25 where tooth motion starts to flicker
MAKE, BREAK = 0.7, 0.55      # fractions of cam lift
PROGRAM = {"base_radius": 0.9, "roller_radius": 0.14, "offset": 0.0,
           "segments": [{"type": "dwell", "deg": 10}, {"type": "rise", "deg": 36, "lift": 0.18},
                        {"type": "dwell", "deg": 10}, {"type": "return", "deg": 36, "law": "poly345"},
                        {"type": "dwell", "deg": 268}]}


def switch_states(lifts, max_lift):
    state, states = 0, []
    for lift in lifts:
        if not state and lift >= MAKE * max_lift:
            state = 1
        elif state and lift <= BREAK * max_lift:
            state = 0
        states.append(state)
    return states


def main():
    parser = build.arguments(argparse.ArgumentParser(description=__doc__))
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
    parts.reset_scene(FPS, FRAMES)
    mats = build._mats(parts)
    train = gear_train.solve(gear_train.load(str(SCRIPTS.parent / "templates" / "planetary.json")))
    design = cam_math.design(PROGRAM)
    if design["faults"]:
        raise parts.RigError("; ".join(design["faults"]))

    step = SUN_TEETH_PER_FRAME * 2 * math.pi / train["gears"][0]["teeth"]
    sun = [step * i for i in range(FRAMES)]
    ratio = train["carrier"]["ratio_value"]
    lifts = [cam_math.motion(design["program"], a * ratio)[0] for a in sun]
    states = switch_states(lifts, design["max_lift"])
    ctrl = parts.control("CTRL", input=sun, lit=states)
    shaft = parts.empty("SHAFT")
    shaft["angle"] = 0.0
    parts.add_driver(shaft, '["angle"]', train["carrier"]["driver_expression"], {"t": (ctrl, '["input"]')})

    gears = build.add_gears(parts, train, ctrl, "input", mats=mats,
                            holes={"sun": 6, "planet1": 3, "planet2": 3, "planet3": 3})
    cam = build.add_cam(parts, design, shaft, "angle", z=0.5, mats=mats)

    cam["cam"].data.materials[0] = mats["steel"]  # contrast against the brass sun behind it

    # Limit switch: its plunger rides on the collar once the collar reaches it.
    collar_top = design["follower_y0"] + cam["seat"] + 0.05
    plunger_rest = collar_top + 0.35 * design["max_lift"]
    follower = cam["follower"]
    plunger = parts.empty("switch_plunger", (0.248, plunger_rest, 0.5))
    parts.add_driver(plunger, "location", f"max({plunger_rest:.9g},y+{cam['seat'] + 0.05:.9g})",
                     {"y": (follower, "location.y")}, 1)
    parts.box("switch_pin", (0.08, 0.24, 0.1), mats["brass"], (0, 0.12, 0), parent=plunger)
    parts.box("switch_body", (0.42, 0.3, 0.2), mats["teal"], (0.43, plunger_rest + 0.37, 0.5), bevel=0.04)
    lamp = parts.disc("lamp", 0.085, 0.1, parts.material("lamp", (0.05, 0.7, 0.35), 0.0, 0.3, emission=0.02),
                      (0.48, plunger_rest + 0.37, 0.63))
    strength = lamp.data.materials[0].node_tree.nodes["Principled BSDF"].inputs["Emission Strength"]
    parts.add_driver(strength, "default_value", "0.02+lit*5", {"lit": (ctrl, '["lit"]')})

    parts.box("backplate", (16, 11, 0.1), mats["paper"], (0, 0, -0.35))
    camera = parts.studio(15.0, centre=(0.0, 0.0), tilt_deg=16)
    # Open on the whole gear set, then push in on the cam and switch with an eased move.
    start = camera.location.copy()
    near, tilt = 7.4 * camera.data.lens / camera.data.sensor_width, math.radians(16)
    end = (0.1, 0.75 - near * math.sin(tilt), near * math.cos(tilt))
    ease = [(u := i / (FRAMES - 1)) * u * (3 - 2 * u) for i in range(FRAMES)]
    for axis in range(3):
        parts.write_keys(camera, "location", [start[axis] + (end[axis] - start[axis]) * e for e in ease], axis)

    def contact(depsgraph):
        top = follower.evaluated_get(depsgraph).matrix_world.translation.y + cam["seat"] + 0.05
        pin = plunger.evaluated_get(depsgraph).matrix_world.translation.y
        return {"switch_penetration": max(0.0, top - pin)}

    checkers = [build.gears_checker(train, gears), build.cam_checker(design, cam),
                (contact, {"switch_penetration": 1e-4})]
    build.apply_render_settings(args)
    report = {"scene": "reducer_switch", **build.verify(checkers),
              "detail": {"make_frames": [i + 1 for i in range(1, FRAMES) if states[i] > states[i - 1]],
                         "break_frames": [i + 1 for i in range(1, FRAMES) if states[i] < states[i - 1]],
                         "max_rise_pressure_deg": design["max_rise_pressure_deg"]}}
    build.outputs(args, report)
    print("REPORT " + json.dumps({k: report[k] for k in ("frames", "drivers", "worst", "ok", "failures", "detail")}))
    return 0 if report["ok"] else 1


code = main()
if code:
    sys.exit(code)
