# Quality control

## Automated, over every frame

| Check | Pass | Measured by |
|---|---|---|
| Tooth overlap | at most 0.01 module | `build_mechanism.verify` with `gears_checker`, or `gear_train.py check` |
| Linkage loop closure | under 1e-4 scene units | `linkage_checker` |
| Follower on cam | contact error under 1% of roller radius | `cam_checker` |
| Spring ends on their seats | under 1e-4 scene units | scene checkers |
| Coil pitch | not below wire diameter | `spring.py coil --compressed` at the shortest length |
| Drivers | all valid, all simple expressions | `verify` |

For your own rig, add a checker: a function taking the depsgraph and returning `{name: error}`, plus a limit per name, and pass it to `verify`.

```python
def lid_gap(depsgraph):
    a = lid.evaluated_get(depsgraph).matrix_world.translation
    b = seat.evaluated_get(depsgraph).matrix_world.translation
    return {"lid_gap": (a - b).length}
report = build_mechanism.verify([(lid_gap, {"lid_gap": 1e-4})])
```

The scripts check meshing pairs and the listed constraints only. They do not detect collisions between unrelated parts: scrub the shot from two angles for that.

## By eye

- [ ] The input is identifiable within the first second of the shot.
- [ ] Each output moves because something visibly touches it.
- [ ] Every toothed or spoked wheel appears to turn the correct way at playback speed (not only when stepping).
- [ ] No part starts or stops without a cause.
- [ ] Presses are held for at least 3 frames; the state change (lamp, sound, screen) is on the actuation frame.
- [ ] Hard stops rebound or stop dead; nothing passes through them.
- [ ] Springs keep a round wire and visible gaps between coils at full compression.
- [ ] Section cuts and hidden parts are intentional, and nobody could mistake a cheat for the real product's construction.

## Handover

- [ ] Frame rate, unit and input channel stated.
- [ ] Solver specs and JSON kept beside the .blend so the rig can be regenerated.
- [ ] Event frames listed for sound.
- [ ] For glTF: one animation in the file, one driven key compared, file played in the target viewer (not covered by these scripts).
