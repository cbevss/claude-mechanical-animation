# Intermediate: rig a model that already exists

The usual production case: the parts were modelled or imported by someone else, have anonymous names, nothing is animated, and the button cap's origin is at the world origin. `make_assets.py` creates such a file; `apply_rig.py` rigs it.

Run from the repository root:

```bash
blender -b -t 4 --python-exit-code 1 --python examples/intermediate/make_assets.py -- out/assets.blend
python scripts/gear_train.py solve templates/gear_train.json --out out/solved.json
python scripts/actuation.py keys templates/button_tactile.json --out out/keys.json
blender -b out/assets.blend -t 4 --python-exit-code 1 --python scripts/apply_rig.py -- --train out/solved.json --map examples/intermediate/names.json --origin Part.005 2.4 1.5 0 --keys out/keys.json --object Part.005 --path location --axis y --scale 0.08 --sign -1 --report out/report.json --save out/rigged.blend
blender -b out/rigged.blend -t 4 -o //frame_#### -f 12
```

`//` in the last command means "beside the .blend file". Git Bash on Windows rewrites a leading `//`, so set `MSYS_NO_PATHCONV=1` there, or use PowerShell. A relative `-o` path without `//` is not resolved against the current folder on Windows.

Expected:

- `Part.001` to `Part.004` (quaternion rotation mode, as the glTF importer leaves objects) are reported at `1/1`, `-4/3`, `-4/3` and `8/3` of the input with their rest angles.
- `keyed 32 frames on Part.005.location[1] from rest 1.5`, then the actuate and reset events with their scene frames.
- The report line has `"ok": true` and zero tooth overlap over 48 frames.
- Frame 12 shows the cap pressed.

To see the guard work, move `Part.002` in the file, or change `module` in a copy of the spec: the run stops with the measured and required centre distances.

Status: **Tested** with Blender 5.3.1 on Windows 11.
