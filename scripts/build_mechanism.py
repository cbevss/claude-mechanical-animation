#!/usr/bin/env python3
"""Build a rigged mechanism procedurally in Blender, verify it frame by frame, and render it.

    blender -b -t 4 --python-exit-code 1 --python build_mechanism.py -- --scene gears \
        --report report.json --still gears.png --frames frames/ --save gears.blend --gltf gears.glb
    blender ... -- --scene gears --spec my_train.json --length 72 --save my_train.blend

Scenes: gears, planetary, linkage, cam, button, trigger. Without --spec the bundled template is built;
with it, the same JSON the solver scripts read. A linkage spec is {"ground", "crank", "coupler",
"rocker"} plus optional "branch", "point": [along, across] and "crank_deg": [from, to]. Every moving part follows one or two
animated properties on an empty named CTRL, so retiming that curve retimes the whole machine.
Exit code 1 means the verification pass found a fault.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import actuation
import cam as cam_math
import gear_train
import linkage

TEMPLATES = HERE.parent / "templates"
SCENES = ("gears", "planetary", "linkage", "cam", "button", "trigger")
TAU = 2.0 * math.pi

# Linear RGB.
STEEL, BRASS, DARK = (0.55, 0.57, 0.6), (0.72, 0.5, 0.2), (0.05, 0.055, 0.065)
RED, TEAL, PAPER = (0.55, 0.05, 0.03), (0.02, 0.25, 0.28), (0.6, 0.6, 0.58)


def _mats(parts):
    return {"steel": parts.material("steel", STEEL, 1.0, 0.32), "brass": parts.material("brass", BRASS, 1.0, 0.34),
            "dark": parts.material("dark", DARK, 0.3, 0.55), "red": parts.material("red", RED, 0.0, 0.35),
            "teal": parts.material("teal", TEAL, 0.2, 0.4), "paper": parts.material("paper", PAPER, 0.0, 0.6)}


def read_spec(path, template: str) -> dict:
    return gear_train.load(str(path or TEMPLATES / template))


def there_and_back(start: float, stop: float, frames: int) -> list[float]:
    """Smooth swing from start to stop and back, for an input that cannot turn fully."""
    return [start + (stop - start) * (1 - math.cos(TAU * i / frames)) / 2 for i in range(frames)]


def linear(start: float, stop: float, frames: int, loop: bool = True) -> list[float]:
    """Constant speed. With loop=True the frame after the last one equals `stop`, so a GIF cycles."""
    steps = frames if loop else frames - 1
    return [start + (stop - start) * i / steps for i in range(frames)]


# ---------------------------------------------------------------- gears

def _gear_scale(result) -> float:
    return min(g["module"] for g in result["gears"]) / 0.1


def add_gears(parts, result, ctrl, channel, offset=(0.0, 0.0), z=0.0, thickness=None, holes=None, mats=None):
    """Meshes and drivers for a solved train. Returns {name: object}."""
    k = _gear_scale(result)  # plates, pins and bevels are sized for module 0.1 and follow the module
    thickness = thickness or 0.18 * k
    mats = mats or _mats(parts)
    holes = holes or {}
    objects = {}
    carrier = None
    variables = {"t": (ctrl, f'["{channel}"]')}
    if result["kind"] == "planetary":
        carrier = parts.empty("carrier", (offset[0], offset[1], z))
        parts.add_driver(carrier, "rotation_euler", result["carrier"]["driver_expression"], variables, 2)
    for i, gear in enumerate(result["gears"]):
        name, radius = gear["name"], gear["radii"]
        outline = gear_train.profile(gear["teeth"], gear["module"], result["pressure_angle_deg"],
                                     result["backlash"], gear["internal"], flank_points=8)
        height = z + gear["layer"] * (thickness + 0.02 * k)
        cut = []
        if gear["internal"]:
            cut = [outline]
            outline = parts.circle(radius["root"] + 2.2 * gear["module"], points=128)
        else:
            cut = [parts.circle(min(0.09 * k, radius["root"] * 0.3))]
            count = holes.get(name, 5)
            if count and radius["root"] > 0.45 * k:
                orbit = radius["root"] * 0.56
                size = min(radius["root"] * 0.24, orbit * math.sin(math.pi / max(count, 2)) * 0.8)
                cut += parts.bolt_circle(count, orbit, size, math.pi / count)
        mat = mats["dark"] if gear["internal"] else mats["brass" if i % 2 == 0 else "steel"]
        centre = gear["centre"]
        parent, location = None, (centre[0] + offset[0], centre[1] + offset[1], height)
        planet = carrier is not None and "carrier_angle_rad" in gear
        if planet:
            parent, location = carrier, (centre[0], centre[1], 0.0)
        obj = parts.plate(name, outline, thickness, mat, cut, location, bevel=0.012 * k, parent=parent)
        # A planet is a child of the carrier, so its local speed excludes the carrier's.
        if planet:
            relative = gear["ratio_value"] - result["carrier"]["ratio_value"]
            expression = f"{gear['rotation_rad']:.9f}+t*({relative:.12g})"
        else:
            expression = gear["driver_expression"]
        parts.add_driver(obj, "rotation_euler", expression, variables, 2)
        if not gear["internal"]:
            parts.disc(f"{name}_pin", min(0.075 * k, radius["root"] * 0.25), thickness * 1.6, mats["dark"],
                       (location[0], location[1], location[2]), parent=parent)
        objects[name] = obj
    if carrier is not None:
        arm = result["arm_radius"]
        for k in range(result["planets"]):
            a = TAU * k / result["planets"]
            tip = (arm * math.cos(a), arm * math.sin(a))
            parts.plate(f"arm{k + 1}", parts.capsule((0, 0), tip, 0.09 * k), 0.06 * k, mats["red"],
                        location=(0, 0, thickness * 0.85), parent=carrier, bevel=0.01 * k)
        objects["carrier"] = carrier
    return objects


def gears_checker(result, objects, outlines_flank=8):
    gears = {g["name"]: g for g in result["gears"]}
    outlines = {n: gear_train.profile(g["teeth"], g["module"], result["pressure_angle_deg"], result["backlash"],
                                      g["internal"], outlines_flank) for n, g in gears.items()}

    def measure(depsgraph):
        worst = 0.0
        for mesh in result["meshes"]:
            posed = []
            for name in (mesh["a"], mesh["b"]):
                matrix = objects[name].evaluated_get(depsgraph).matrix_world
                posed.append((matrix.translation.xy, math.atan2(matrix[1][0], matrix[0][0])))
            a, b = gears[mesh["a"]], gears[mesh["b"]]
            depth = gear_train.penetration(outlines[a["name"]], a, posed[0][1], posed[0][0],
                                           outlines[b["name"]], b, posed[1][1], posed[1][0])
            worst = max(worst, depth / a["module"])
        return {"tooth_overlap_modules": worst}

    return measure, {"tooth_overlap_modules": 0.01}


def _frame_gears(parts, result, mats):
    """Backplate and camera sized to any train."""
    k = _gear_scale(result)
    reach = [(g["centre"], g["radii"]["root"] + 2.2 * g["module"] if g["internal"] else g["radii"]["tip"])
             for g in result["gears"]]
    left, right = min(c[0] - r for c, r in reach), max(c[0] + r for c, r in reach)
    low, high = min(c[1] - r for c, r in reach), max(c[1] + r for c, r in reach)
    centre = ((left + right) / 2, (low + high) / 2)
    width = max(right - left, (high - low) * 16 / 9) * 1.15
    depth = min(g["layer"] for g in result["gears"]) * 0.2 * k - 0.25 * k
    parts.box("backplate", (width * 1.5, width, 0.1 * k), mats["paper"], (*centre, depth), bevel=0.0)
    parts.studio(width, centre=centre)


def scene_gears(parts, frames, fps, spec=None):
    parts.reset_scene(fps, frames)
    mats = _mats(parts)
    result = gear_train.solve({**read_spec(spec, "gear_train.json"), "fps": fps})
    if result["kind"] != "train":
        raise gear_train.SpecError("this is a planetary spec; use --scene planetary")
    turn = result["input_rpm"] * TAU / 60.0 * frames / fps
    ctrl = parts.control("CTRL", input=linear(0.0, turn, frames))
    if spec:
        objects = add_gears(parts, result, ctrl, "input", mats=mats)
        _frame_gears(parts, result, mats)
        return [gears_checker(result, objects)], {"train": result["gears"], "warnings": result["warnings"]}
    # Hole counts divide each gear's travel per cycle, so the rendered loop closes.
    objects = add_gears(parts, result, ctrl, "input", offset=(0.0, 0.45), mats=mats,
                        holes={"drive": 4, "idler": 3, "hub": 6, "out": 3})
    parts.box("backplate", (12, 8, 0.1), mats["dark"], (0, 0, -0.45))
    parts.studio(8.4, centre=(-0.2, 0.15))
    return [gears_checker(result, objects)], {"train": result["gears"], "warnings": result["warnings"]}


def scene_planetary(parts, frames, fps, spec=None):
    parts.reset_scene(fps, frames)
    mats = _mats(parts)
    result = gear_train.solve({**read_spec(spec, "planetary.json"), "fps": fps})
    if result["kind"] != "planetary":
        raise gear_train.SpecError("this is not a planetary spec; use --scene gears")
    turn = result["input_rpm"] * TAU / 60.0 * frames / fps
    ctrl = parts.control("CTRL", input=linear(0.0, turn, frames))
    objects = add_gears(parts, result, ctrl, "input", mats=mats,
                        holes={"sun": 6, "planet1": 3, "planet2": 3, "planet3": 3})
    if spec:
        _frame_gears(parts, result, mats)
    else:
        parts.box("backplate", (14, 9, 0.1), mats["paper"], (0, 0, -0.3))
        parts.studio(12.6, centre=(0.0, 0.0))
    return [gears_checker(result, objects)], {"train": result["gears"], "warnings": result["warnings"]}


# ---------------------------------------------------------------- four-bar

def add_linkage(parts, solved, ctrl, channel, origin=(0.0, 0.0), z=0.0, point=None, mats=None):
    mats = mats or _mats(parts)
    g, a, b, c = (solved[k] for k in ("ground", "crank", "coupler", "rocker"))
    drivers = solved["drivers"]
    variables = {"t": (ctrl, f'["{channel}"]')}
    ox, oy = origin
    k = max(g, a, b, c) / 4.0  # bar sizes follow the longest link
    width = min(0.16 * k, 0.45 * min(a, b, c))
    hole = [parts.circle(0.38 * width)]
    crank = parts.plate("crank", parts.capsule((0, 0), (a, 0), width), 0.1 * k, mats["red"], hole,
                        (ox, oy, z), bevel=0.012 * k)
    parts.add_driver(crank, "rotation_euler", "t", variables, 2)
    coupler_outline = parts.capsule((0, 0), (b, 0), width)
    if point:
        along, across = point
        if abs(across) > width:
            side = math.copysign(1.0, across)
            coupler_outline = [(x, y * side) for x, y in (
                (-width, 0), (0, -width), (b, -width), (b + width, 0), (along, abs(across) + width))]
        else:
            coupler_outline = parts.capsule((min(0.0, along), 0), (max(b, along), 0), width)
    coupler = parts.plate("coupler", coupler_outline, 0.1 * k, mats["steel"], location=(ox, oy, z + 0.11 * k),
                          bevel=0.012 * k)
    parts.add_driver(coupler, "location", f"{ox:.9g}+{drivers['pin_b_x']}", variables, 0)
    parts.add_driver(coupler, "location", f"{oy:.9g}+{drivers['pin_b_y']}", variables, 1)
    parts.add_driver(coupler, "rotation_euler", drivers["coupler_angle"], variables, 2)
    rocker = parts.plate("rocker", parts.capsule((0, 0), (c, 0), width), 0.1 * k, mats["brass"], hole,
                         (ox + g, oy, z), bevel=0.012 * k)
    parts.add_driver(rocker, "rotation_euler", drivers["rocker_angle"], variables, 2)
    for name, parent, local in (("pin_a", None, (ox, oy, z + 0.11 * k)), ("pin_d", None, (ox + g, oy, z + 0.11 * k)),
                                ("pin_b", coupler, (0, 0, 0.08 * k)), ("pin_c", coupler, (b, 0, 0.02 * k))):
        parts.disc(name, 0.47 * width, 0.16 * k, mats["dark"], local, parent=parent)
    if point:
        parts.disc("tracer", 0.44 * width, 0.14 * k, mats["red"], (point[0], point[1], 0.04 * k), parent=coupler)
    return {"crank": crank, "coupler": coupler, "rocker": rocker}


def linkage_checker(solved, objects):
    from mathutils import Vector

    def measure(depsgraph):
        coupler = objects["coupler"].evaluated_get(depsgraph).matrix_world
        rocker = objects["rocker"].evaluated_get(depsgraph).matrix_world
        a = coupler @ Vector((solved["coupler"], 0, 0))
        b = rocker @ Vector((solved["rocker"], 0, 0))
        return {"loop_closure_error": (a.xy - b.xy).length}

    return measure, {"loop_closure_error": 1e-4 * max(1.0, solved["ground"] / 4.0)}


def scene_linkage(parts, frames, fps, spec=None):
    parts.reset_scene(fps, frames)
    mats = _mats(parts)
    data = read_spec(spec, "") if spec else {"ground": 4.0, "crank": 1.5, "coupler": 3.5, "rocker": 3.0,
                                             "point": [1.9, 1.3]}
    try:
        lengths = [float(data[name]) for name in ("ground", "crank", "coupler", "rocker")]
    except KeyError as missing:
        raise linkage.LinkageError(f"linkage spec needs {missing}") from missing
    point = tuple(data["point"]) if data.get("point") else None
    solved = linkage.fourbar_solve(*lengths, branch=data.get("branch", 1), point=point)
    if "crank_deg" in data:
        first, last = data["crank_deg"]
    elif solved["full_turn"]:
        first, last = 0.0, 360.0
    else:  # swing through the reachable arc, clear of its singular ends
        first, last = solved["crank_range_deg"][0]
        first, last = first + 0.05 * (last - first), last - 0.05 * (last - first)
    used = [first + (last - first) * i / 90 for i in range(91)]
    angles = [math.degrees(linkage.fourbar_position(math.radians(t), *lengths, solved["branch"])["transmission_angle"])
              for t in used]  # also raises if the requested arc cannot be assembled
    full = solved["full_turn"] and abs(last - first) >= 360.0
    swing = linear if full else there_and_back
    ctrl = parts.control("CTRL", crank=swing(math.radians(first), math.radians(last), frames))
    k = max(lengths) / 4.0
    if not full:  # keep only the part of the path that is travelled
        low, high = min(first, last), max(first, last)
        solved["samples"] = [r for r in solved["samples"]
                             if any(low <= r["crank_deg"] + turn <= high for turn in (-360, 0, 360))]
    xs, ys = [0.0, solved["ground"]], [-solved["crank"], solved["crank"]]
    for row in solved["samples"]:
        t = math.radians(row["rocker_deg"])
        xs.append(solved["ground"] + solved["rocker"] * math.cos(t))
        ys.append(solved["rocker"] * math.sin(t))
        if point:
            xs.append(row["point"][0])
            ys.append(row["point"][1])
    origin = (-(min(xs) + max(xs)) / 2, -(min(ys) + max(ys)) / 2)
    width = max(max(xs) - min(xs), (max(ys) - min(ys)) * 16 / 9) * 1.12
    objects = add_linkage(parts, solved, ctrl, "crank", origin=origin, point=point, mats=mats)
    for i, row in enumerate(solved["samples"][::5] if point else []):
        parts.disc(f"trace{i}", 0.025 * k, 0.02 * k, mats["teal"],
                   (origin[0] + row["point"][0], origin[1] + row["point"][1], -0.1 * k))
    parts.box("backplate", (width * 1.5, width, 0.1 * k), mats["paper"], (0, 0, -0.2 * k))
    parts.studio(width)
    return [linkage_checker(solved, objects)], {
        "type": solved["type"], "crank_deg": [first, last], "transmission_deg": [min(angles), max(angles)],
        "warnings": solved["warnings"]}


# ---------------------------------------------------------------- cam and follower

def add_cam(parts, design, ctrl, channel, origin=(0.0, 0.0), z=0.0, mats=None):
    """Cam, translating roller follower and its return spring, all driven by one angle."""
    mats = mats or _mats(parts)
    ox, oy = origin
    variables = {"t": (ctrl, f'["{channel}"]')}
    roller, offset, y0 = design["roller_radius"], design["offset"], design["follower_y0"]
    k = design["base_radius"] / 0.9  # guide, rod and spring sizes follow the base circle
    cam = parts.plate("cam", design["profile"][::2], 0.16 * k, mats["brass"],
                      [parts.circle(0.09 * k)] + parts.bolt_circle(3, design["base_radius"] * 0.55, 0.12 * k),
                      (ox, oy, z), bevel=0.012 * k)
    parts.add_driver(cam, "rotation_euler", "t", variables, 2)
    parts.disc("camshaft", 0.075 * k, 0.3 * k, mats["dark"], (ox, oy, z))
    follower = parts.empty("follower", (ox + offset, oy + y0, z))
    wrap = "fmod(fmod(t,2*pi)+2*pi,2*pi)"
    table = [(math.radians(r["cam_deg"]), oy + y0 + r["lift"]) for r in design["samples"][::2]]
    table.append((TAU, table[0][1]))
    parts.lookup_driver(follower, "location", 1, wrap, variables, table)
    parts.disc("roller", roller, 0.18 * k, mats["steel"], parent=follower, bevel=0.012 * k)
    parts.disc("roller_pin", roller * 0.3, 0.24 * k, mats["dark"], parent=follower)
    lift = design["max_lift"]
    rod_length, seat, half_collar = k + lift, roller + 0.3 * k, 0.05 * k
    edge = 0.02 * k
    parts.box("rod", (0.14 * k, rod_length, 0.1 * k), mats["steel"], (0, rod_length / 2, -0.02 * k), parent=follower,
              bevel=edge)
    parts.box("collar", (0.56 * k, 0.1 * k, 0.14 * k), mats["red"], (0, seat, 0), parent=follower, bevel=edge)
    # The spring sits between the collar (moving) and a fixed guide.
    guide_y = oy + y0 + seat + half_collar + lift + 0.55 * k
    for name, side in (("guide_left", -1), ("guide_right", 1)):
        parts.box(name, (0.3 * k, 0.16 * k, 0.2 * k), mats["dark"],
                  (ox + offset + side * 0.23 * k, guide_y + 0.08 * k, z), bevel=edge)
    minimum = guide_y - (oy + y0 + lift + seat + half_collar)
    free = lift + 0.75 * k
    coil = parts.coil_spring("spring", 0.05 * k, 0.36 * k, 5.0, free, minimum, mats["steel"],
                             (ox + offset, oy + y0 + seat + half_collar, z))
    parts.add_driver(coil, "location", f"y+{seat + half_collar:.9g}", {"y": (follower, "location.y")}, 1)
    parts.add_driver(coil.data.shape_keys.key_blocks["compress"], "value",
                     f"clamp(({free:.9g}-({guide_y:.9g}-(y+{seat + half_collar:.9g})))/{free - minimum:.9g},0,1)",
                     {"y": (follower, "location.y")})
    return {"cam": cam, "follower": follower, "spring": coil, "guide_y": guide_y, "seat": seat}


def cam_checker(design, objects):
    profile = design["profile"]

    def measure(depsgraph):
        cam = objects["cam"].evaluated_get(depsgraph).matrix_world
        centre = objects["follower"].evaluated_get(depsgraph).matrix_world.translation
        local = cam.inverted() @ centre
        nearest = gear_train._distance_to_outline((local.x, local.y), profile)
        coil = objects["spring"]
        key = coil.evaluated_get(depsgraph).data.shape_keys.key_blocks["compress"].value
        length = coil["free_length"] - key * (coil["free_length"] - coil["min_length"])
        bottom = coil.evaluated_get(depsgraph).matrix_world.translation.y
        return {"follower_contact_error": abs(nearest - design["roller_radius"]),
                "spring_seat_error": abs(bottom + length - objects["guide_y"])}

    return measure, {"follower_contact_error": 0.01 * design["roller_radius"], "spring_seat_error": 1e-4}


def scene_cam(parts, frames, fps, spec=None):
    parts.reset_scene(fps, frames)
    mats = _mats(parts)
    design = cam_math.design(read_spec(spec, "cam_program.json"))
    if design["faults"]:
        raise parts.RigError("; ".join(design["faults"]))
    ctrl = parts.control("CTRL", angle=linear(0.0, TAU, frames))
    if spec:
        objects = add_cam(parts, design, ctrl, "angle", mats=mats)
        k = design["base_radius"] / 0.9
        low = -(design["base_radius"] + design["max_lift"])
        high = max(objects["guide_y"] + 0.2 * k, design["follower_y0"] + 2 * design["max_lift"] + k)
        centre, width = (0.0, (low + high) / 2), (high - low) * 16 / 9 * 1.12
        parts.box("backplate", (width * 1.5, width, 0.1 * k), mats["paper"], (*centre, -0.3 * k))
        parts.studio(width, centre=centre)
    else:
        objects = add_cam(parts, design, ctrl, "angle", origin=(0.0, -0.9), mats=mats)
        parts.box("backplate", (9, 7, 0.1), mats["paper"], (0, 0, -0.3))
        parts.studio(7.6, centre=(0.0, -0.3))
    return [cam_checker(design, objects)], {k: design[k] for k in ("max_rise_pressure_deg", "warnings")}


# ---------------------------------------------------------------- button

def scene_button(parts, frames, fps, spec=None):
    spec = read_spec(spec, "button_tactile.json")
    spec["fps"] = fps
    keys = actuation.sample(spec)
    frames = len(keys["values"])
    parts.reset_scene(fps, frames)
    mats = _mats(parts)
    scale = 0.88 / keys["travel"]  # any travel is shown as the same visible stroke; a demo, not to scale
    ctrl = parts.control("CTRL", travel=keys["values"], lit=keys["state"])
    variables = {"d": (ctrl, '["travel"]')}
    free, travel = 1.6, keys["travel"] * scale
    floor, rest_y = -1.35, -1.35 + free
    stem = parts.empty("plunger", (0, rest_y, 0))
    parts.add_driver(stem, "location", f"{rest_y:.9g}-d*{scale:.9g}", variables, 1)
    parts.box("cap", (2.1, 0.55, 0.5), mats["red"], (0, 1.72, 0), parent=stem, bevel=0.14)
    parts.box("stem", (0.34, 1.5, 0.24), mats["paper"], (0, 0.75, -0.05), parent=stem)
    parts.box("seat", (0.85, 0.12, 0.45), mats["paper"], (0, 0.06, 0), parent=stem)
    coil = parts.coil_spring("return_spring", 0.075, 0.62, 5.0, free, free - travel, mats["steel"], (0, floor, 0))
    parts.add_driver(coil.data.shape_keys.key_blocks["compress"], "value",
                     f"clamp(d*{scale:.9g}/{travel:.9g},0,1)", variables)
    # Section view: the near half of the housing is simply not there.
    for side in (-1, 1):
        parts.box(f"wall{side}", (0.22, 2.0, 0.6), mats["dark"], (side * 0.95, floor + 0.9, -0.05))
        parts.box(f"lip{side}", (0.55, 0.16, 0.6), mats["dark"], (side * 0.72, floor + 1.98, -0.05))
    parts.box("base", (2.12, 0.24, 0.6), mats["dark"], (0, floor - 0.16, -0.05))
    lamp = parts.disc("led", 0.16, 0.12, parts.material("led", (0.05, 0.6, 0.35), 0.0, 0.3, emission=0.02),
                      (1.6, floor + 0.5, 0))
    strength = lamp.data.materials[0].node_tree.nodes["Principled BSDF"].inputs["Emission Strength"]
    parts.add_driver(strength, "default_value", "0.02+lit*4", {"lit": (ctrl, '["lit"]')})
    parts.box("backplate", (12, 9, 0.1), mats["paper"], (0, 0, -0.5))
    parts.studio(7.2, centre=(0.25, 0.3))

    def measure(depsgraph):
        top = stem.evaluated_get(depsgraph).matrix_world.translation.y
        key = coil.evaluated_get(depsgraph).data.shape_keys.key_blocks["compress"].value
        length = free - key * travel
        return {"spring_seat_error": abs(floor + length - top)}

    return [(measure, {"spring_seat_error": 1e-4})], {"events": keys["events"], "warnings": keys["warnings"]}


# ---------------------------------------------------------------- trigger

def scene_trigger(parts, frames, fps, spec=None):
    spec = read_spec(spec, "trigger.json")
    spec["fps"] = fps
    keys = actuation.sample(spec)
    frames = len(keys["values"])
    parts.reset_scene(fps, frames)
    mats = _mats(parts)
    angles = [math.radians(v) for v in keys["values"]]
    ctrl = parts.control("CTRL", pull=angles, fired=keys["state"])
    variables = {"a": (ctrl, '["pull"]')}
    pivot, arm = (0.0, 0.6), 0.85
    lever = parts.plate("trigger", [(-0.2, 0.15), (0.2, 0.15), (0.16, -0.5), (0.3, -1.1), (0.22, -1.55),
                                    (-0.05, -1.5), (-0.12, -1.0), (-0.22, -0.4)], 0.24, mats["red"],
                        [parts.circle(0.08)], (pivot[0], pivot[1], 0), bevel=0.04)
    # Negative Z rotation swings the lower end towards -X, which is the pull direction.
    parts.add_driver(lever, "rotation_euler", "-a", variables, 2)
    parts.disc("hinge_pin", 0.09, 0.4, mats["dark"], (pivot[0], pivot[1], 0))
    # A round boss on the lever bears on the flat plunger face, so x is exactly -arm*sin(a) - boss.
    boss = 0.14
    pin = parts.disc("boss", boss, 0.2, mats["brass"], (0, -arm, 0.2), parent=lever)
    face_rest = -boss
    plunger = parts.empty("plunger", (face_rest, pivot[1] - arm, 0.2))
    parts.add_driver(plunger, "location", f"{face_rest:.9g}-{arm:.9g}*sin(a)", variables, 0)
    parts.box("push_rod", (1.3, 0.2, 0.16), mats["steel"], (-0.65, 0, 0), parent=plunger)
    parts.box("push_collar", (0.1, 0.5, 0.22), mats["brass"], (-0.55, 0, 0), parent=plunger)
    full = arm * math.sin(math.radians(keys["travel"]))
    free = 1.3
    stop_x = face_rest - 0.6 - free  # the collar's left face rests on the free end of the spring
    minimum = free - full
    coil = parts.coil_spring("return_spring", 0.05, 0.34, 6.0, free, minimum, mats["steel"],
                             (stop_x, pivot[1] - arm, 0.2))
    coil.rotation_euler = (0, 0, -math.pi / 2)
    parts.add_driver(coil.data.shape_keys.key_blocks["compress"], "value",
                     f"clamp({arm:.9g}*sin(a)/{full:.9g},0,1)", variables)
    parts.box("spring_stop", (0.14, 0.6, 0.3), mats["dark"], (stop_x - 0.07, pivot[1] - arm, 0.2))
    parts.box("body", (3.2, 0.7, 0.2), mats["teal"], (-0.6, 1.05, -0.12), bevel=0.1)
    lamp = parts.disc("led", 0.13, 0.12, parts.material("led", (0.05, 0.6, 0.35), 0.0, 0.3, emission=0.02),
                      (0.65, 1.05, 0.05))
    strength = lamp.data.materials[0].node_tree.nodes["Principled BSDF"].inputs["Emission Strength"]
    parts.add_driver(strength, "default_value", "0.02+fired*4", {"fired": (ctrl, '["fired"]')})
    parts.box("backplate", (8, 6, 0.1), mats["paper"], (0, 0, -0.5))
    parts.studio(5.0, centre=(-0.55, 0.1))

    def measure(depsgraph):
        x = plunger.evaluated_get(depsgraph).matrix_world.translation.x
        boss_x = pin.evaluated_get(depsgraph).matrix_world.translation.x
        key = coil.evaluated_get(depsgraph).data.shape_keys.key_blocks["compress"].value
        length = free - key * full
        return {"plunger_contact_error": abs(x - (boss_x - boss)), "spring_seat_error": abs(x - 0.6 - stop_x - length)}

    return [(measure, {"plunger_contact_error": 1e-4, "spring_seat_error": 1e-4})], {
        "events": keys["events"], "warnings": keys["warnings"]}


BUILDERS = {"gears": scene_gears, "planetary": scene_planetary, "linkage": scene_linkage, "cam": scene_cam,
            "button": scene_button, "trigger": scene_trigger}


# ---------------------------------------------------------------- verify, render, export

def verify(checkers) -> dict:
    """Step every frame, check every driver and every geometric constraint on evaluated objects."""
    import bpy
    scene = bpy.context.scene
    worst: dict[str, float] = {}
    limits: dict[str, float] = {}
    for frame in range(scene.frame_start, scene.frame_end + 1):
        scene.frame_set(frame)
        depsgraph = bpy.context.evaluated_depsgraph_get()
        for measure, limit in checkers:
            limits.update(limit)
            for key, value in measure(depsgraph).items():
                worst[key] = max(worst.get(key, 0.0), value)
    drivers = []
    for block in [*bpy.data.objects, *bpy.data.shape_keys, *bpy.data.materials]:
        for tree in [block, getattr(block, "node_tree", None)]:
            if tree is not None and tree.animation_data:
                drivers += [(block.name, c) for c in tree.animation_data.drivers]
    invalid = [n for n, c in drivers if not (c.is_valid and c.driver.is_valid)]
    slow = [n for n, c in drivers if not c.driver.is_simple_expression]
    failures = [f"{k} {worst[k]:.5g} exceeds {limits[k]:g}" for k in worst if worst[k] > limits[k]]
    failures += [f"invalid driver on {n}" for n in invalid] + [f"non-simple driver on {n}" for n in slow]
    scene.frame_set(scene.frame_start)
    return {"frames": scene.frame_end - scene.frame_start + 1, "drivers": len(drivers), "worst": worst, "limits": limits,
            "failures": failures, "ok": not failures}


def outputs(args, report: dict) -> None:
    """Write whatever the flags asked for: report, .blend, .glb, still and frames."""
    import bpy
    scene = bpy.context.scene

    def target(path):
        path = Path(path).resolve()
        path.parent.mkdir(parents=True, exist_ok=True)
        return path

    if args.report:
        target(args.report).write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    if args.save:
        bpy.ops.wm.save_as_mainfile(filepath=str(target(args.save)))
    if args.gltf:
        # ACTIONS mode (the default) omits driven objects; SCENE mode samples the evaluated scene.
        # Without split_object=False every object becomes its own clip and a viewer plays only one part.
        bpy.ops.export_scene.gltf(filepath=str(target(args.gltf)), export_animation_mode="SCENE",
                                  export_anim_scene_split_object=False, export_cameras=True)
    if args.still:
        scene.frame_set(max(scene.frame_start, min(scene.frame_end, args.still_frame)))
        scene.render.filepath = str(target(args.still))
        bpy.ops.render.render(write_still=True)
    if args.frames:
        folder = target(Path(args.frames) / "x").parent
        for frame in range(scene.frame_start, scene.frame_end + 1, args.step):
            scene.frame_set(frame)
            scene.render.filepath = str(folder / f"frame_{frame:04d}.png")
            bpy.ops.render.render(write_still=True)


def arguments(parser: argparse.ArgumentParser) -> argparse.ArgumentParser:
    parser.add_argument("--report", help="write the verification report as JSON")
    parser.add_argument("--still", help="render one frame to this PNG")
    parser.add_argument("--still-frame", type=int, default=1)
    parser.add_argument("--frames", help="render the animation as PNGs into this folder")
    parser.add_argument("--step", type=int, default=1, help="render every Nth frame")
    parser.add_argument("--save", help="save the .blend")
    parser.add_argument("--gltf", help="export a .glb with the motion sampled to keyframes")
    parser.add_argument("--samples", type=int, default=24, help="Cycles samples")
    parser.add_argument("--resolution", type=int, nargs=2, default=(640, 360), metavar=("W", "H"))
    return parser


def apply_render_settings(args) -> None:
    import bpy
    scene = bpy.context.scene
    scene.cycles.samples = args.samples
    scene.render.resolution_x, scene.render.resolution_y = args.resolution


def main(argv=None) -> int:
    if argv is None:
        argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scene", choices=SCENES, required=True)
    parser.add_argument("--length", type=int, default=48, help="frames; button and trigger take it from their spec")
    parser.add_argument("--fps", type=int, help="default: the spec's fps, or 24")
    parser.add_argument("--spec", help="your own JSON spec instead of the bundled template")
    arguments(parser)
    args = parser.parse_args(argv)
    try:
        import blender_parts as parts
    except ImportError:
        print("error: run this inside Blender: blender -b --python build_mechanism.py -- --scene gears",
              file=sys.stderr)
        return 2
    try:
        if args.fps is None:
            args.fps = read_spec(args.spec, "").get("fps", 24) if args.spec else 24
        if args.fps != int(args.fps):
            raise ValueError(f"fps {args.fps} is fractional; build at the whole rate and set fps_base in Blender")
        args.fps = int(args.fps)
    except ValueError as problem:
        print(f"error: {problem}", file=sys.stderr)
        return 2
    if args.length < 2 or args.fps < 1 or args.step < 1:
        print("error: --length must be at least 2, --fps and --step at least 1", file=sys.stderr)
        return 2
    try:
        checkers, detail = BUILDERS[args.scene](parts, args.length, args.fps, args.spec)
    except (ValueError, parts.RigError) as problem:  # every solver error is a ValueError
        print(f"error: {problem}", file=sys.stderr)
        return 2
    apply_render_settings(args)
    report = {"scene": args.scene, **verify(checkers), "detail": detail}
    outputs(args, report)
    print("REPORT " + json.dumps({k: report[k] for k in ("scene", "frames", "drivers", "worst", "ok", "failures")}))
    for line in detail.get("warnings", []):
        print(f"warning: {line}")
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    code = main()
    if code:
        sys.exit(code)
