#!/usr/bin/env python3
"""Rig objects that already exist in a .blend: gear drivers from a solved train, per-frame keys, pivots.

    blender -b model.blend -t 4 --python-exit-code 1 --python apply_rig.py -- \
        --train solved.json --map names.json --save rigged.blend
    blender -b model.blend ... -- --origin Lid 0 0.04 0.012 --keys keys.json --object Cap \
        --path location --axis z --scale 0.001 --sign -1 --save rigged.blend

--train   output of `gear_train.py solve --out`. Objects are found by gear name, or through --map,
          a JSON object such as {"drive": "Gear.001", "idler": {"object": "Gear.002", "offset_deg": 4}}.
          Planetary trains also need "carrier", with each planet already parented to it.
--keys    output of `actuation.py keys` ("values") or `spring.py settle|bounce` ("frames").
--origin  move an object's origin to a pivot (world space) before animating; repeatable.

Gear axes must be world Z through each object's origin, with rotation applied. Origin spacing is
checked against the solver so a wrong unit or a misplaced origin fails loudly.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))


def arguments() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--train", help="solved gear train JSON")
    parser.add_argument("--map", help="JSON mapping gear names to object names and tooth offsets")
    parser.add_argument("--no-spacing-check", action="store_true", help="drive rotation even if origins disagree")
    parser.add_argument("--origin", nargs=4, action="append", default=[], metavar=("OBJECT", "X", "Y", "Z"))
    parser.add_argument("--keys", help="sample JSON to key onto one object channel")
    parser.add_argument("--object", help="object for --keys")
    parser.add_argument("--path", default="location", choices=("location", "rotation_euler", "scale"))
    parser.add_argument("--axis", default="z", choices=("x", "y", "z"))
    parser.add_argument("--scale", type=float, default=1.0, help="multiply each sample (mm to m is 0.001; degrees to radians is 0.0174533)")
    parser.add_argument("--sign", type=float, default=1.0)
    parser.add_argument("--start", type=int, default=1, help="frame of the first sample")
    parser.add_argument("--report", help="with --train: step every frame and write tooth overlap and driver health")
    parser.add_argument("--save", help="write the rigged .blend here")
    return parser


def _object_name(names: dict, gear: str) -> str:
    entry = names.get(gear, gear)
    return entry if isinstance(entry, str) else entry.get("object", gear)


def use_euler(obj) -> None:
    """Switch to XYZ Euler, keeping the pose. In quaternion mode rotation_euler keys and drivers do nothing."""
    if obj.rotation_mode != "XYZ":
        obj.rotation_mode = "XYZ"


def rig_train(parts, train: dict, names: dict, spacing_check: bool = True) -> list[str]:
    import bpy
    scene = bpy.context.scene

    def lookup(gear: str):
        obj = bpy.data.objects.get(_object_name(names, gear))
        if obj is None:
            raise parts.RigError(f"no object for gear '{gear}' (looked for '{_object_name(names, gear)}')")
        entry = names.get(gear)
        return obj, math.radians(entry.get("offset_deg", 0.0) if isinstance(entry, dict) else 0.0)

    found = {g["name"]: (g, *lookup(g["name"])) for g in train["gears"]}
    bpy.context.view_layer.update()
    if spacing_check:
        for mesh in train["meshes"]:
            (a, oa, _), (b, ob, _) = found[mesh["a"]], found[mesh["b"]]
            want = math.dist(a["centre"], b["centre"])
            step = ob.matrix_world.translation.xy - oa.matrix_world.translation.xy
            have = step.length
            if abs(have - want) > 0.01 * a["module"] + 1e-6:
                raise parts.RigError(f"{oa.name} to {ob.name}: origins are {have:.6g} apart, the solver needs "
                                     f"{want:.6g}. Fix the origins or the module (spec units = scene units)")
            # The tooth phase was solved for one centre direction; another direction needs another phase.
            aim = (b["centre"][0] - a["centre"][0], b["centre"][1] - a["centre"][1])
            if want and math.hypot(step.x - aim[0], step.y - aim[1]) > 0.02 * a["module"] + 1e-6:
                raise parts.RigError(f"{oa.name} to {ob.name}: the model has this pair at "
                                     f"{math.degrees(math.atan2(step.y, step.x)):.3f} deg, the spec at "
                                     f"{math.degrees(math.atan2(aim[1], aim[0])):.3f} deg. Set angle_deg in the "
                                     f"spec and solve again, or the teeth will not be in phase")
    frames = scene.frame_end - scene.frame_start + 1
    turn = train["input_rpm"] * 2 * math.pi / 60.0 / scene.render.fps * scene.render.fps_base
    ctrl = bpy.data.objects.get("CTRL") or parts.empty("CTRL")
    ctrl["input"] = 0.0
    parts.write_keys(ctrl, '["input"]', [turn * i for i in range(frames)], start=scene.frame_start)
    variables = {"t": (ctrl, '["input"]')}
    carrier = None
    if train["kind"] == "planetary":
        carrier, _ = lookup("carrier")
        parts.add_driver(carrier, "rotation_euler", train["carrier"]["driver_expression"], variables, 2)
    notes = []
    for name, (gear, obj, offset) in found.items():
        ratio, rest = gear["ratio_value"], gear["rotation_rad"] + offset
        if carrier is not None and "carrier_angle_rad" in gear:
            if obj.parent != carrier:
                raise parts.RigError(f"{obj.name} must be parented to {carrier.name} before rigging")
            ratio -= train["carrier"]["ratio_value"]
        use_euler(obj)  # before reading rotation_euler: imported glTF objects are in quaternion mode
        tilt = obj.matrix_world.to_3x3().col[2].normalized()
        if abs(tilt.x) > 1e-4 or abs(tilt.y) > 1e-4 or tilt.z < 0:
            raise parts.RigError(f"{obj.name}: its local Z axis is not world +Z, so the drivers would turn it about "
                                 f"the wrong axis. Apply its rotation (and its parents') first")
        if abs(obj.rotation_euler.z) > 1e-4:
            notes.append(f"{obj.name}: its Z rotation of {math.degrees(obj.rotation_euler.z):.3f} deg is replaced "
                         f"by the solved rest angle; apply rotation first if the teeth were modelled in place")
        parts.add_driver(obj, "rotation_euler", f"{rest:.9f}+t*({ratio:.12g})", variables, 2)
        notes.append(f"{obj.name}: {gear['ratio']} of input, rest {math.degrees(rest):.3f} deg")
    return notes


def main() -> int:
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    parser = arguments()
    args = parser.parse_args(argv)
    if not (args.train or args.keys or args.origin):
        parser.error("nothing to do: give --train, --keys or --origin")
    if args.keys and not args.object:
        parser.error("--keys needs --object")
    try:
        import bpy
        import blender_parts as parts
    except ImportError:
        print("error: run this inside Blender: blender -b model.blend --python apply_rig.py -- ...",
              file=sys.stderr)
        return 2
    try:
        for name, *coords in args.origin:
            obj = bpy.data.objects.get(name)
            if obj is None:
                raise parts.RigError(f"--origin: no object named '{name}'")
            parts.set_origin(obj, [float(v) for v in coords])
            print(f"origin of {name} moved to {coords}")
        if args.train:
            train = json.loads(Path(args.train).read_text(encoding="utf-8"))
            names = json.loads(Path(args.map).read_text(encoding="utf-8")) if args.map else {}
            for line in rig_train(parts, train, names, not args.no_spacing_check):
                print(line)
        report = None
        if args.train and args.report:
            import build_mechanism
            objects = {g["name"]: bpy.data.objects[_object_name(names, g["name"])] for g in train["gears"]}
            report = build_mechanism.verify([build_mechanism.gears_checker(train, objects)])
        if args.keys:
            data = json.loads(Path(args.keys).read_text(encoding="utf-8"))
            values = data.get("values") or data.get("frames")
            obj = bpy.data.objects.get(args.object)
            if obj is None or not values:
                raise parts.RigError(f"need an object named '{args.object}' and a values or frames list")
            render = bpy.context.scene.render
            rate = render.fps / render.fps_base  # 23.976 is stored as 24 / 1.001
            if data.get("fps") and abs(data["fps"] - rate) > 0.01:
                raise parts.RigError(f"samples are at {data['fps']:g} fps, the scene is at {rate:.6g}: "
                                     f"resample with the scene rate")
            if args.path == "rotation_euler":
                use_euler(obj)
            index = "xyz".index(args.axis)
            # Samples are offsets from the modelled rest pose (scale samples are offsets from 1).
            base = getattr(obj, args.path)[index]
            parts.write_keys(obj, args.path, [base + args.sign * args.scale * v for v in values],
                             index=index, start=args.start)
            print(f"keyed {len(values)} frames on {obj.name}.{args.path}[{index}] from rest {base:.6g}")
            for event in data.get("events", []):
                print(f"{event['event']} on scene frame {args.start + event['frame']}")
    except (parts.RigError, OSError, ValueError, KeyError) as problem:
        print(f"error: {problem}", file=sys.stderr)
        return 2
    if report is not None:
        target = Path(args.report).resolve()
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print("REPORT " + json.dumps({k: report[k] for k in ("frames", "drivers", "worst", "ok", "failures")}))
    if args.save:
        out = Path(args.save).resolve()
        out.parent.mkdir(parents=True, exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=str(out))
        print(f"saved {out.name}")
    return 0 if report is None or report["ok"] else 1


if __name__ == "__main__":
    code = main()
    if code:
        sys.exit(code)
