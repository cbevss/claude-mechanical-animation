# Compatibility

`Tested` means run for this release. `Documented, not tested` means taken from documentation. `Conceptual` means reasoned without either.

| Component | Version or platform | Status | Notes |
|---|---|---|---|
| Solver scripts | Python 3.13.14, Windows 11 | Tested | standard library only, except `pivot.py` (numpy 2.5.5) and `preview.py` (Pillow 13.0.0) |
| Solver scripts | Python 3.10 to 3.12 | Documented, not tested | no features newer than 3.10 are used |
| Solver scripts | Linux, macOS | Documented, not tested | `pathlib` and UTF-8 throughout; CI is configured for Ubuntu |
| Blender scripts | Blender 5.3.1, Windows, Cycles CPU | Tested | background mode with `--python-exit-code 1` |
| Blender scripts | Blender 5.0 to 5.2 | Documented, not tested | the slotted-action helper used here appeared in 5.0 |
| Blender scripts | Blender 4.2 LTS and other 4.x | Documented, not tested: expected to fail | `action_ensure_channelbag_for_slot` is new in 5.0; material and world node trees also differ |
| Driver expressions | any Blender with simple expressions | Tested on 5.3.1 | `%` and `**` reported `is_simple_expression == False`; stored length capped at 255 |
| glTF export, `SCENE` mode | Blender 5.3.1 | Tested | one clip, driven gear angle at frame 13 read from the GLB and matched; not played in another viewer |
| glTF export of shape-key and material drivers | any | Conceptual | not verified; check in the target viewer |
| Playback in Three.js, Unity, Unreal, Godot | any | Conceptual | not run |
| EEVEE rendering | 5.3.1 | Documented, not tested | previews are Cycles |

## Version notes

- `Action.fcurves`, `Action.groups` and `Action.id_root` were removed in 5.0. F-curves live in a channelbag per slot.
- `driver.is_simple_expression` is how the scripts reject expressions that would need auto-run.
- The `math` module is not available to a driver when auto-run is disabled: `math.sin(t)` printed `restricted access disallows name 'math'`.
