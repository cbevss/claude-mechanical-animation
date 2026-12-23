<p align="center">
  <img src="assets/banner.svg" alt="Mechanical Animation: Mechanisms that move the way real parts are constrained to move" width="100%">
</p>

# Mechanical Animation

> Claude can solve, rig, verify and render gears, linkages, cams, springs, buttons, triggers and hinges so that each part is moved by the part that would really move it.

[![Validate](https://github.com/cbevss/claude-mechanical-animation/actions/workflows/validate.yml/badge.svg)](https://github.com/cbevss/claude-mechanical-animation/actions/workflows/validate.yml)
[![Release](https://img.shields.io/github/v/release/cbevss/claude-mechanical-animation?sort=semver)](https://github.com/cbevss/claude-mechanical-animation/releases)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Agent Skills](https://img.shields.io/badge/Agent%20Skills-compatible-informational)](https://agentskills.io)
[![Claude Code](https://img.shields.io/badge/Claude%20Code-skill-8A63D2)](https://code.claude.com/docs/en/skills)

Product shots that open a lid, press a key or turn a gear fail in recognisable ways: teeth cross, a rod stretches, a spring squashes like rubber, a hinge orbits. This skill gives Claude one method against all of them: animate a single input, solve everything else exactly, express it as Blender drivers, and measure the result on every frame before rendering.

It ships pure-Python solvers for the geometry and Blender scripts that build six rigged mechanisms or rig a model you already have.

![A planetary reducer turning a cam that lifts a sprung follower into a limit switch](assets/previews/reducer_switch.webp)

*`examples/advanced/reducer_switch.py`, Blender 5.3.1, Cycles on CPU, 48 frames at 640x360 shown at 480 px. One animated angle drives the whole chain.*

## What it does

- Solves simple, compound, internal and planetary gear trains: exact ratios and directions, centre positions, tooth phase, involute outlines, driver expressions, and warnings for aliasing, undercut and low contact ratio.
- Solves four-bar and slider-crank linkages in closed form, with Grashof class, transmission angle and coupler curves.
- Designs disc cams from a rise, dwell and return program, with pressure-angle and undercut checks.
- Recovers a pivot or hinge axis from points on a circular edge or from two poses of a part.
- Calculates damped settles, hard-stop bounces and coil springs, including coil bind.
- Samples button and trigger actuation with separate actuate and reset points.
- Builds rigs in Blender with drivers from your own JSON spec or the bundled ones, checks overlap, loop closure and contact on every frame, renders, and exports glTF with the motion sampled.

## Use cases

- A commercial needs the inside of a device: a gear stage behind a section cut, turning correctly in close-up.
- A delivered CAD or glTF model has a lid, keys and a dial with origins in the wrong place.
- A button press has to land on a sound effect and light a status lamp on the right frame.
- A web product viewer needs a hinge or mechanism as keyframed glTF animation.
- An existing rig looks wrong and nobody can say why.

## Install

Requires [Claude Code](https://code.claude.com/docs/en/setup). The commands use the [`skills` CLI](https://github.com/vercel-labs/skills), which needs Node.js 22.20 or newer.

Every project on this machine:

```bash
npx skills add cbevss/claude-mechanical-animation --agent claude-code --global --yes
```

One project (run in the project root):

```bash
npx skills add cbevss/claude-mechanical-animation --agent claude-code --yes
```

Without Node.js, clone the repository into your skills folder under the skill's name:

```bash
git clone https://github.com/cbevss/claude-mechanical-animation.git ~/.claude/skills/mechanical-animation
```

On Windows PowerShell use `git clone https://github.com/cbevss/claude-mechanical-animation.git "$HOME\.claude\skills\mechanical-animation"`. For a single project, clone into `.claude/skills/mechanical-animation` inside it.

Start a new Claude Code session, or run `/reload-skills`, then type `/mechanical-animation`.

To update: `npx skills update mechanical-animation --global`. To remove: `npx skills remove mechanical-animation --global --agent claude-code`.

To install the whole collection, see [Cinematic Production Director](https://github.com/cbevss/claude-cinematic-production-director).

## Use

Claude loads the skill when a request is about a mechanism, or when you type `/mechanical-animation` followed by the task.

```text
Make the three gears in watch_back.blend mesh correctly and turn from one hand-crank control.

The laptop lid rotates around the middle of the screen. Find the real hinge axis and fix it.

Animate this power button: 1.5 mm travel, click at 1 mm, release with a small spring bounce, 24 fps.

Design a 24 rpm planetary reducer we can show in section, and tell me if it will strobe on screen.

Rig a four-bar flip-up stand with drivers, and check that it never looks like it would jam.

Our exported GLB has no motion in the web viewer although Blender plays it fine.
```

## Example output

`python scripts/gear_train.py solve templates/gear_train.json` printed:

```text
gear       teeth    ratio      rpm                centre  rest deg  pitch/frame
drive         24      1/1    7.500     (-2.2000, 0.0000)     0.000        0.125
idler         18     -4/3  -10.000     (-0.1000, 0.0000)    10.000        0.125
hub           36     -4/3  -10.000     (-0.1000, 0.0000)     0.000        0.250
out           18      8/3   20.000     (2.1117, -1.5487)     5.000        0.250
mesh drive+idler: contact ratio 1.566
mesh hub+out: contact ratio 1.611
```

The rigs built by `scripts/build_mechanism.py`, each with its verification result over every frame. All animations are Blender 5.3.1 Cycles CPU frames encoded by `scripts/preview.py` (Pillow 13.0.0).

| Gear train (`--scene gears`): tooth overlap 0 | Four-bar (`--scene linkage`): loop error below 7e-7 |
|---|---|
| ![Compound gear train](assets/previews/gears.webp) | ![Four-bar linkage with coupler curve](assets/previews/linkage.webp) |
| **Cam and follower** (`--scene cam`): contact error 3e-5 | **Button** (`--scene button`): sectioned, spring from two helices |
| ![Cam with sprung roller follower](assets/previews/cam.webp) | ![Tactile button in section](assets/previews/button.webp) |
| **Trigger** (`--scene trigger`): take-up, wall, break | **Planetary** (`--scene planetary`) appears in the shot above |
| ![Trigger with return spring](assets/previews/trigger.webp) | |

Frames from the advanced shot, made with `python scripts/preview.py sheet`:

![Four frames of the reducer and switch shot](assets/previews/reducer_switch_frames.png)

## Compatibility

| Component | Version or platform | Status |
|---|---|---|
| Solver scripts | Python 3.13.14, Windows 11 | Tested |
| Solver scripts | Python 3.10 to 3.12, Linux, macOS | Documented, not tested |
| Blender scripts | Blender 5.3.1, background mode, Windows | Tested |
| Blender scripts | Blender 5.0 to 5.2 | Documented, not tested |
| Blender scripts | Blender 4.x | Documented, not tested: expected to fail (5.0 animation API) |
| glTF export of driven transforms | single clip, key values checked, Blender 5.3.1 | Tested |
| Playback in web viewers and game engines | any | Conceptual |

Details in [references/compatibility.md](references/compatibility.md).

## Requirements

To use the guidance: Claude Code. Nothing else.

To run the scripts:

- Python 3.10 or newer for the solvers (standard library only).
- numpy for `pivot.py`; Pillow for `preview.py`.
- Blender 5.0 or newer for `build_mechanism.py`, `apply_rig.py` and the examples.

## Repository structure

```text
SKILL.md                     workflow, rules, acceptance criteria
references/                  formulas, procedures, craft, QC, troubleshooting, versions, sources
scripts/gear_train.py        gear and planetary solver, overlap test
scripts/linkage.py           four-bar and slider-crank
scripts/cam.py               disc cam from a motion program
scripts/pivot.py             axes and hinges from geometry
scripts/spring.py            settle, bounce, coil spring
scripts/actuation.py         button and trigger travel and events
scripts/blender_parts.py     bpy library: meshes, springs, drivers, keys
scripts/build_mechanism.py   build, verify, render, export six rigs
scripts/apply_rig.py         rig an existing .blend
scripts/preview.py           animated previews and contact sheets
scripts/validate.py          repository structure check
templates/                   gear, planetary, cam, button and trigger specs
examples/                    basic, intermediate and advanced, each with commands
tests/                       pytest suite
assets/                      banner and rendered previews
```

## Testing and validation

The tests cover known answers (the KHK contact-ratio table, published motion-law peaks, Willis equation, analytic against numerically integrated springs, recovered hinge axes), that solved gear phases do not overlap while a half-pitch error does, that driver strings reproduce the solved geometry, the templates, and `--help` for every command-line script. The Blender tests build and verify all six scenes, three user specs in other units and the advanced shot, rig an unrigged file, and read the animation back out of an exported GLB.

```bash
python -m pip install -r tests/requirements.txt
python scripts/validate.py
python -m pytest tests -q
```

Blender tests run when `blender` is on PATH, or when `BLENDER_CMD` holds the command that starts it; otherwise they skip. CI runs the validator and the tests on Ubuntu without Blender.

Local run for this release (Windows 11, Python 3.13.14, pytest 9.2.0, numpy 2.5.5, Blender 5.3.1): 87 tests passed with Blender available; without it, 75 passed and 12 Blender tests skipped. The validator reported 0 errors and 0 warnings. Not tested: Linux and macOS runs, Blender versions other than 5.3.1, playback outside Blender, and EEVEE rendering.

## Troubleshooting

- **A driver does nothing after reopening the file.** The expression is outside Blender's simple subset and script auto-run is off. Use only the operators and functions listed in SKILL.md.
- **`no object for gear 'x'`.** Object names differ from the spec; pass `--map`.
- **`origins are ... apart, the solver needs ...`.** A unit mismatch or an origin off its axis.
- **The exported GLB does not move, or only one part does.** Export with `export_animation_mode="SCENE"` and `export_anim_scene_split_object=False`.
- **A keyed or driven part imported from glTF does not rotate.** It is in quaternion mode; `apply_rig.py` switches it, your own code must set `rotation_mode = "XYZ"`.
- **Gears seem to turn backwards.** Temporal aliasing; lower the input speed.

More in [references/troubleshooting.md](references/troubleshooting.md).

## FAQ

**Does it simulate forces?** No. It solves kinematics and shapes timing. Unscripted motion belongs to physics simulation.

**Are the gear teeth manufacturable?** No. They are standard involute flanks with a radial segment below the base circle, with no root fillet or profile shift. They are for pictures.

**Why drivers instead of keyframes?** Retiming one curve retimes the machine, and the parts cannot drift apart. Bake only for export or for history-dependent effects such as backlash.

**Can it work in another application?** The solvers output JSON and expressions that apply anywhere; only the Blender scripts are tool-specific.

## Known limitations

- Planar mechanisms only. Bevel, worm, helical and rack-and-pinion stages, spherical linkages and Geneva drives are not solved.
- The overlap check covers meshing pairs; it does not find collisions between unrelated parts.
- Cams assume a translating roller follower.
- Slider-cranks are solved but have no Blender builder; the driver strings apply to your own meshes.
- Button and trigger scenes are demonstration models: a spec changes their timing and stroke, not their shape.
- Coil springs are drawn with closed, unground ends.
- `apply_rig.py` assumes gear axes parallel to world Z.

## Related skills

- [exploded-view-animation](https://github.com/cbevss/claude-exploded-view-animation) separates assemblies to show how they fit.
- [advanced-animation-easing](https://github.com/cbevss/claude-advanced-animation-easing) owns curve mathematics and cross-tool easing.
- [blender-physics-simulation](https://github.com/cbevss/claude-blender-physics-simulation) covers rigid bodies, cloth and baking.
- [blender-procedural-modelling](https://github.com/cbevss/claude-blender-procedural-modelling) generates product geometry from code.
- [product-visualisation](https://github.com/cbevss/claude-product-visualisation) runs the product-shot pipeline around the mechanism.

The collection hub is [Cinematic Production Director](https://github.com/cbevss/claude-cinematic-production-director).

## Contributing

Corrections with a source and reproducible reports are welcome; see [CONTRIBUTING.md](CONTRIBUTING.md).

If this skill saves you time, a star helps other people find it.

## License

[MIT](LICENSE). No third-party assets are bundled; all preview images are rendered from geometry generated by this repository's code.
