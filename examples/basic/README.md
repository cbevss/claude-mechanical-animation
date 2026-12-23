# Basic: solve a compound train and render it

Demonstrates ratios, directions, tooth phase, drivers and the per-frame overlap check on the four-gear train in `templates/gear_train.json`.

Run from the repository root:

```bash
python scripts/gear_train.py solve templates/gear_train.json
python scripts/gear_train.py check templates/gear_train.json
blender -b -t 4 --python-exit-code 1 --python scripts/build_mechanism.py -- --scene gears --report out/gears.json --still out/gears.png --resolution 960 540
```

Expected solver table (rpm for 7.5 rpm in):

| gear | teeth | ratio | rpm | rest angle |
|---|---|---|---|---|
| drive | 24 | 1/1 | 7.5 | 0° |
| idler | 18 | -4/3 | -10 | 10° |
| hub | 36 | -4/3 | -10 | 0° |
| out | 18 | 8/3 | 20 | 5° |

`check` prints `"max_penetration": 0.0` for both meshing pairs and exits 0. The Blender report says `"ok": true` with `tooth_overlap_modules` 0.0 over 48 frames and 4 drivers.

Try `--frames out/gears/` and then `python scripts/preview.py anim out/gears --out out/gears.webp`: the loop closes because each gear turns a whole number of its hole symmetry.

Status: **Tested** with Python 3.13.14 and Blender 5.3.1 (Cycles CPU) on Windows 11.
