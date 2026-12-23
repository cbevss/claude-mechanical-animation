# Workflows

- [Build a gear train from a brief](#build-a-gear-train-from-a-brief)
- [Rig a delivered model](#rig-a-delivered-model)
- [Hinges, lids and levers](#hinges-lids-and-levers)
- [Linkages and cams](#linkages-and-cams)
- [Buttons and triggers](#buttons-and-triggers)
- [Retiming](#retiming)
- [Export to glTF](#export-to-gltf)

`SKILL` below stands for the installed skill folder. All Blender commands take `-b -t 4 --python-exit-code 1`.

## Build a gear train from a brief

1. Decide what must be visible: overall ratio, direction of the output, space envelope.
2. Choose teeth. Integer pairs of 17 or more; use coprime pairs (for example 19/41) if the same teeth should not meet every turn, and simple multiples when you want a seamless loop.
3. Write the spec (start from `templates/gear_train.json`). `angle_deg` is the direction from the parent to the new gear; change it to fit the envelope, the solver re-phases.
4. `python SKILL/scripts/gear_train.py solve train.json --out solved.json`, then `check train.json`. Fix warnings.
5. Seamless loop: pick the input rotation per loop, then confirm each gear turns a multiple of its own visual symmetry (teeth and holes). In the gear template the input turns 90° per 48 frames, so 4, 3, 6 and 3 holes all close.
6. Build in Blender or apply to existing meshes (`apply_rig.py`):

```bash
blender -b -t 4 --python-exit-code 1 --python SKILL/scripts/build_mechanism.py -- \
    --scene gears --spec train.json --length 96 --report report.json --still gears.png --save gears.blend
```

Plate thickness, pins, backplate and camera follow the module and the size of the train, so a spec in millimetres works as well as one in metres. Restyle the saved file; the drivers stay.

Non-adjacent gears may collide in the same layer; the solver only checks meshing pairs. Give a second `layer` to anything that crosses, and close loops with `also_mesh` so a jammed train is rejected.

## Rig a delivered model

1. Inspect: count teeth, measure outer diameters (`module = diameter / (z + 2)`), list origins and rotations. Apply rotation and scale.
2. Put every gear origin on its axis. For a rim of selected vertices, export their coordinates and run `pivot.py circle`:

```python
# Run inside Blender: write the selected vertices of the active object in world space.
import bpy, json
o = bpy.context.active_object
pts = [list(o.matrix_world @ v.co) for v in o.data.vertices if v.select]
open(bpy.path.abspath("//rim.json"), "w").write(json.dumps({"points": pts}))
```

3. Write a spec whose teeth, module and centre directions match the model, and solve it. Spec units must be scene units.
4. Write the name map. `offset_deg` corrects a mesh whose tooth 0 is not on +X at rest (measure the angle from the gear's centre to any tooth tip and use minus that angle).
5. Rig:

```bash
blender -b model.blend -t 4 --python-exit-code 1 --python SKILL/scripts/apply_rig.py -- \
    --train solved.json --map names.json --report report.json --save rigged.blend
```

A gear whose axis is not world Z stops the run, and so does a centre direction that differs from the spec, because the tooth phase was solved for that direction: put the measured `angle_deg` in the spec and solve again. A centre-distance mismatch stops the run with the two numbers, which usually means a unit error (a model in metres, a spec in millimetres) or an origin off its axis. `--report` measures overlap with the standard involute outline, so it is exact only for meshes with that profile; for stylised teeth, judge a close-up at several frames as well.

## Hinges, lids and levers

1. Get two poses of the moving part: from the CAD assembly's open and closed states, or two OBJ exports.
2. `python SKILL/scripts/pivot.py hinge --closed closed.obj --open open.obj` gives type, axis, point and angle. Both files must list vertices in the same order. OBJ files are taken as Y-up, the default of Blender's exporter, and the result is in Blender's Z-up world axes; pass `--obj-up z` for files written Z-up. Wrong axes give a confident but wrong pivot, so check that `point` lies on the part.
3. If only one pose exists, select the knuckle or pin edge loop and use `pivot.py circle`.
4. Move the origin and swing it in one run. `spring.py settle` gives 0 to 1, so `--scale` is the open angle in radians, negative when the reported axis points along a negative world axis:

```bash
python SKILL/scripts/spring.py settle --overshoot 0.05 --settle-frames 20 --fps 24 --out settle.json
blender -b box.blend -t 4 --python-exit-code 1 --python SKILL/scripts/apply_rig.py -- \
    --origin Lid 3 1.4 1 --keys settle.json --object Lid --path rotation_euler --axis x --scale -1.2217 --save rigged.blend
```

   Children keep their world position. A lid must not overshoot into a hard stop: use `--overshoot 0` or `spring.py bounce` there. If the axis is not a world axis, add an empty at the point, align its Z to the axis, parent the part to it and animate the empty's local Z.
5. Exit check: at the open angle, the part matches the open pose and nothing crosses the body through the whole swing. A single pivot cannot reproduce a four-bar hinge; if the two-pose fit reports `screw` or a large residual, ask how the real hinge works.

## Linkages and cams

1. Solve: `linkage.py fourbar ... --point ALONG ACROSS --out fb.json` or `cam.py design program.json --out cam.json`.
2. Read `type`, `transmission_deg`, `faults`, `warnings` before modelling anything.
3. Model each link with its origin at its own pivot and its length along +X. Drive the crank rotation with `t`, the coupler location with `pin_b_x`, `pin_b_y` and rotation with `coupler_angle`, the rocker rotation with `rocker_angle`. The strings in `drivers` paste directly into a scripted driver with variable `t`. To see the linkage first, put the lengths in a JSON file (`{"ground": 60, "crank": 45, "coupler": 30, "rocker": 35}`, optional `point`, `branch`, `crank_deg`) and run `build_mechanism.py --scene linkage --spec`. On your own meshes:

```python
# Run inside Blender with SKILL/scripts on sys.path. crank, coupler and rocker are your mesh objects.
import json, math
import blender_parts as parts
d = json.load(open("fb.json", encoding="utf-8"))["drivers"]
ctrl = parts.control("CTRL", crank=[math.radians(3.75 * i) for i in range(96)])
t = {"t": (ctrl, '["crank"]')}
ax, ay = crank.location.x, crank.location.y          # crank pivot; rocker pivot is ground away on +X
parts.add_driver(crank, "rotation_euler", "t", t, 2)
parts.add_driver(coupler, "location", f"{ax:.9g}+{d['pin_b_x']}", t, 0)
parts.add_driver(coupler, "location", f"{ay:.9g}+{d['pin_b_y']}", t, 1)
parts.add_driver(coupler, "rotation_euler", d["coupler_angle"], t, 2)
parts.add_driver(rocker, "rotation_euler", d["rocker_angle"], t, 2)
```

   If `full_turn` is false, key the crank inside `crank_range_deg` instead of a full turn.
4. For a cam, `blender_parts.lookup_driver` turns the driver's own F-curve into a lift table indexed by the wrapped cam angle, so the follower matches the profile at any speed or direction.

## Buttons and triggers

1. Fill `templates/button_tactile.json` or `templates/trigger.json`: travel and actuation from the data sheet if there is one, times in milliseconds from the shot.
2. `actuation.py keys spec.json --out keys.json`; check the event frames against the edit. The sound effect goes on `scene_frame` of the `actuate` event (`frame` is the 0-based sample; with another `--start`, `apply_rig.py` prints the real scene frame).
3. Apply: `apply_rig.py --keys keys.json --object Cap --path location --axis z --scale 0.001 --sign -1` (millimetres into metres, pressing downwards). A trigger spec in degrees is keyed with `--path rotation_euler --scale 0.0174533`.
4. Drive everything else from that one channel: spring compression, plunger, dome squash, lamp, screen change.

For reference, a common full-travel keyboard switch data sheet (CHERRY MX2A Brown) lists 4 mm travel, 2 mm pre-travel, 45 cN actuation and 55 cN pressure-point force. Device buttons travel far less; exaggerate for legibility and say so to the client.

## Retiming

Edit only the `CTRL` curves. Constant speed wants linear keys; a motor spinning up wants an ease over 6 to 12 frames; a hand crank wants a slight speed variation once per turn. After retiming, re-read teeth per frame at the fastest point (the steepest slope, not the average).

## Export to glTF

glTF has no drivers or constraints: motion must be sampled into keys.

```python
bpy.ops.export_scene.gltf(filepath="machine.glb", export_animation_mode="SCENE",
                          export_anim_scene_split_object=False)
```

Tested on Blender 5.3.1:

- The default `ACTIONS` mode exported only the object that had its own action and omitted the driven and constrained ones; `SCENE` mode, or `export_bake_animation=True`, included them.
- `SCENE` mode splits by object unless told otherwise: the four-gear scene came out as four animations, so a viewer playing one clip turns one gear. `export_anim_scene_split_object=False` gives a single clip.
- Re-importing into Blender places clips on NLA tracks, so a still-looking import is not proof of a bad file. Read the animation list and one key value from the GLB instead, as `tests/test_scripts.py` does (Blender +Z becomes glTF +Y).

Keep every rotation under 180° between exported frames or quaternion interpolation takes the short way round. Shape-key drivers and material drivers (the lamp) were not verified through export.
