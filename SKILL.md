---
name: mechanical-animation
description: "Rig and animate mechanisms: gear and planetary trains, four-bar and slider-crank linkages, cams, springs, buttons, triggers, hinges, pivots, Blender drivers. Use when teeth intersect or turn wrong, a lid rotates about the wrong point, links stretch, a spring squashes, or a press feels weightless. Not for exploded views (exploded-view-animation), physics simulation (blender-physics-simulation) or easing curves alone (advanced-animation-easing)."
license: MIT
compatibility: "Solvers need Python 3.10+ (pivot.py also needs numpy; preview.py needs Pillow). Blender scripts need Blender 5.0+; tested on 5.3.1."
metadata:
  author: cbevss
  version: "1.0.0"
  collection: cinematic-production-skills
  category: animation
---

# Mechanical Animation

Animate machines so that every moving part is moved by the thing that would really move it. The core principle: **one input, solved outputs**. Animate the motor angle or the finger's travel; derive everything else (ratios, joint positions, follower lift, spring length, switch state) with exact geometry, expressed as drivers, and verify it on every frame. Hand-keying two parts of one mechanism separately is how teeth cross, rods stretch and springs detach.

## Settle first

Inspect before asking:

- Scene units, frame rate, and whether objects have applied rotation and scale (`rotation_euler` near 0, `scale` 1).
- Where each moving object's origin is. Imported CAD and glTF parts usually have origins at the world origin.
- Tooth counts on the model (count them), hinge geometry, and which faces touch which.
- Where the result goes: a Blender render, or a glTF for a web viewer or engine (decides whether drivers can stay live).

Ask only when it changes the build: Which part is driven, and by what (motor, finger, gravity)? Should it be mechanically truthful, or is a readable cheat acceptable? How long is the shot and what must the viewer understand from it?

## Choose the approach

| Need | Use | Avoid |
|---|---|---|
| Gears, pulleys, shafts | `scripts/gear_train.py`, then drivers on rotation | keying each gear; a `Copy Rotation` constraint with a guessed influence |
| Planetary reducer | same script, `"planetary"` spec; planets parented to the carrier | spinning planets by eye |
| Closed loop (four-bar, slider-crank) | `scripts/linkage.py` closed-form drivers | an IK chain for a loop that has an exact solution |
| Cam and follower | `scripts/cam.py` profile, follower on a lookup driver | a Shrinkwrap guess, or easing that does not match the cam shape |
| Hinge, lid, lever from an existing model | `scripts/pivot.py`, then move the origin | rotating about the bounding-box centre |
| Button, key, trigger | `scripts/actuation.py` keyed travel, everything else driven from it | one ease-in-out down and up |
| Snap, latch, end stop | `scripts/spring.py settle` or `bounce` | overshoot on a part that has a hard stop |
| Coil spring | two-helix shape key (`blender_parts.coil_spring`) | scaling the spring object (the wire becomes elliptical) |
| Loose or falling debris, chains | physics (blender-physics-simulation) | drivers |

## Workflow

1. **Draw the chain.** List input, each transmitting contact, each output, each fixed pivot. Exit: every moving part has exactly one parent cause; no part has two independent animators.
2. **Fix pivots and axes.** Fit hinge and wheel centres from geometry (`pivot.py`), move origins there, apply rotation and scale. Exit: rotating each part by hand keeps its bearing surface in place.
3. **Solve.** Run the solver for each stage and read its warnings. Exit: no warnings left unexplained (aliasing, undercut, transmission angle, pressure angle, coil bind).
4. **Set the time budget.** Choose the input speed from what must be legible (see rules), then the duration. Exit: teeth per frame 0.25 or less; presses held 3 frames or more.
5. **Rig.** One `CTRL` empty with a custom property per input; drivers everywhere else. Exit: every driver reports `is_valid` and `is_simple_expression`.
6. **Verify every frame.** Overlap, loop closure, contact gap, coil pitch. Exit: the report says `"ok": true`; never judge meshing from one still.
7. **Add mass and tolerance.** Settles, rebounds, backlash, a small housing reaction, each after the primary motion is correct. Exit: primary positions still pass step 6.
8. **Deliver.** Render, or bake for export. Exit: for glTF, the file holds one animation and a driven key value matches the solver.

## Rules and reasons

- **Meshing gears share module and pressure angle**; centre distance is `module × (z1 + z2) / 2` (ring: `module × (zr − zp) / 2`). Any other distance either jams or floats.
- **Ratio is exact tooth counts, not decimals.** `-24/18` in the driver never drifts; `-1.333` slips a tooth over a long shot.
- **External mesh reverses, internal mesh keeps direction, coaxial parts share speed.** An idler changes direction and position, never the overall ratio.
- **Phase the teeth.** A correct ratio with the wrong rest angle runs tooth-through-tooth for the whole shot.
- **Watch temporal aliasing.** At 0.5 tooth pitches per frame the direction is ambiguous, above it a gear appears to reverse, and at 1 it stands still. Limit: `rpm ≤ 30 × fps / z` to avoid reversal; half that reads cleanly. Motion blur softens it, it does not fix it. Spokes and holes alias the same way.
- **Transmission angle stays within 40 to 50 degrees of 90** in a four-bar, or the rocker visibly whips and looks as if it should jam.
- **Cam pressure angle stays at or under 30 degrees on the rise** for a translating follower; use cycloidal or poly345 next to dwells, never harmonic.
- **Actuate and reset at different travel points.** Real switches have hysteresis; a single threshold makes indicator lamps chatter.
- **Hard stops bounce, they do not overshoot.** Overshoot through a stop is interpenetration. Use restitution (rebound speed = e × impact speed, e of 0.2 to 0.5 for plastic-on-plastic as a starting look, not a measured value).
- **Spring-driven return is fastest at the end; finger-driven press is shaped by resistance.** Equal symmetric easing is what reads as fake.
- **Driver expressions use Blender's simple subset** (`+ - * /`, comparisons, `and or not`, ternary, `pi`, `sin cos tan asin acos atan atan2 sqrt pow exp log abs floor ceil round trunc fmod min max clamp lerp smoothstep radians degrees`; no `**`, `%`, `//`, `math.`, `sign` or `hypot`) and at most 255 characters. Anything else needs Python auto-execution, which is off for untrusted files, and longer text is silently truncated.
- **Imported glTF objects are in quaternion mode**, where `rotation_euler` keys and drivers silently do nothing. Set `rotation_mode = "XYZ"` first (`apply_rig.py` does).
- **Sample index is not scene frame.** Solver JSON counts from 0, Blender keys start at frame 1. Quote `scene_frame` to editors and sound.
- **Blender 5.x has no `Action.fcurves`.** Use `bpy_extras.anim_utils.action_ensure_channelbag_for_slot`.
- **glTF's default animation mode drops driven and constrained objects.** Export with `export_animation_mode="SCENE"` and `export_anim_scene_split_object=False`, or each part becomes a separate clip.

## Failure, cause, fix

| Symptom | Cause | Fix |
|---|---|---|
| Teeth pass through each other | wrong phase or centre distance | solve the train; `gear_train.py check` |
| Gear appears to run backwards | more than 0.5 pitch per frame | lower input speed, more teeth is worse, not better |
| Lid orbits or shears as it opens | origin not on the hinge axis, or unapplied scale | `pivot.py hinge` from two poses; `apply_rig.py --origin` |
| Rocker detaches from coupler | coupler and rocker keyed separately | drivers from `linkage.py` |
| Four-bar comes apart at one end of the swing | crank driven past its reachable arc; the driver clamps silently | stay inside `crank_range_deg` from `linkage.py` |
| Four-bar flips to the mirrored shape | branch changed | keep one `branch` value |
| Spring wire goes oval or coils cross | object scaled, or compressed past solid | shape key between two helices; `spring.py coil` |
| Press reads as a blink | under 3 frames held, under 2 frames of travel | longer `hold_ms`, `press_ms` |
| Exported model stands still, or only one part moves | drivers not sampled; one clip per object | SCENE mode, `export_anim_scene_split_object=False` |

## Acceptance criteria

- Verification over every frame: tooth overlap at most 0.01 module, loop closure under 1e-4 units, follower contact error under 1% of the roller radius, no coil pitch below wire diameter.
- Every driver valid and simple; `CTRL` curves are the only animation on mechanism parts.
- No solver warning without a written reason.
- Teeth per frame 0.25 or less on every gear the camera can resolve.
- Changing the input curve's timing keeps the mechanism correct without other edits.
- A retimed or exported version shows the same motion.

## Scripts

Paths below work after installation. Units: any length unit, consistently; degrees on the command line, radians in drivers.

| Script | Does | Command |
|---|---|---|
| `scripts/gear_train.py` | ratios, centres, phase, drivers, aliasing and undercut warnings, overlap test | `python "${CLAUDE_SKILL_DIR}/scripts/gear_train.py" solve train.json --out solved.json` (also `check`) |
| `scripts/linkage.py` | four-bar and slider-crank, transmission angle, coupler curve, driver strings | `python "${CLAUDE_SKILL_DIR}/scripts/linkage.py" fourbar --ground 4 --crank 1.5 --coupler 3.5 --rocker 3 --out fb.json` |
| `scripts/cam.py` | profile, pressure angle, undercut from a motion program | `python "${CLAUDE_SKILL_DIR}/scripts/cam.py" design cam.json --out cam_solved.json` |
| `scripts/pivot.py` | circle axis; hinge or slide from two poses | `python "${CLAUDE_SKILL_DIR}/scripts/pivot.py" hinge --closed a.obj --open b.obj` |
| `scripts/spring.py` | settle, bounce, coil geometry and bind | `python "${CLAUDE_SKILL_DIR}/scripts/spring.py" settle --overshoot 0.1 --settle-frames 14 --fps 24` |
| `scripts/actuation.py` | button and trigger travel per frame, actuate and reset events | `python "${CLAUDE_SKILL_DIR}/scripts/actuation.py" keys button.json --out keys.json` |
| `scripts/build_mechanism.py` | builds a rig from your solver spec, or the bundled template without `--spec` (gears, planetary, linkage, cam, button, trigger); verify, render, glTF | `blender -b -t 4 --python-exit-code 1 --python "${CLAUDE_SKILL_DIR}/scripts/build_mechanism.py" -- --scene gears --spec train.json --report r.json --still gears.png --save gears.blend` |
| `scripts/apply_rig.py` | rig a delivered model: origins, gear drivers, keyed travel | `blender -b model.blend -t 4 --python-exit-code 1 --python "${CLAUDE_SKILL_DIR}/scripts/apply_rig.py" -- --train solved.json --map names.json --report r.json --save rigged.blend` |
| `scripts/preview.py` | animated WebP or GIF, or contact sheet, from frames | `python "${CLAUDE_SKILL_DIR}/scripts/preview.py" sheet frames/ --out sheet.png` |

`scripts/blender_parts.py` is the bpy library behind the two Blender scripts above (outline extrusion, coil spring, drivers, keys, `set_origin`); import it for custom rigs.

## Read when

| File | Open when |
|---|---|
| `references/fundamentals.md` | you need a formula: gears, planetary, linkage, cam, spring, damping |
| `references/workflows.md` | rigging a model, driving a new mechanism, or exporting |
| `references/advanced-techniques.md` | motion is correct but reads weightless, fake or confusing on screen |
| `references/troubleshooting.md` | a driver is red, a mesh collides, an export is still |
| `references/quality-control.md` | before calling a shot finished |
| `references/compatibility.md` | working outside Blender 5.3 |
| `references/sources.md` | checking where a number came from |
| `templates/` | starting a gear, planetary, cam, button or trigger spec |
| `examples/basic/` | first run: solve a train and render it |
| `examples/intermediate/` | the model already exists and only needs rigging |
| `examples/advanced/` | several mechanisms coupled in one shot |

## Related skills

If a neighbour is not installed, say where its work starts and do the basics here.

- **exploded-view-animation**: separating parts to show assembly. Here parts stay in contact and work.
- **advanced-animation-easing**: curve maths and cross-tool easing. Here timing follows the mechanism.
- **blender-physics-simulation**: unscripted contact, collapse, chains.
- **blender-procedural-modelling**: building the product geometry itself.
- **product-visualisation**: glTF clean-up, studio, turntables and hero angles around the mechanism.
