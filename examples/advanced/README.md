# Advanced: reducer, cam, follower and limit switch in one shot

`reducer_switch.py` builds a short product-mechanism shot from one animated number:

1. the sun gear of a 24/18/60 planetary set turns;
2. the carrier turns at 2/7 of it (ring fixed);
3. a cam on the carrier shaft lifts a sprung roller follower;
4. the follower's collar pushes a switch plunger;
5. the lamp lights at 70% of lift and goes out at 55%.

The sun speed is set from the aliasing budget (0.229 tooth pitches per frame), the cam program keeps the rise pressure angle under 30°, and the camera starts on the whole gear set and pushes in on the switch with an eased move.

Run from the repository root:

```bash
blender -b -t 4 --python-exit-code 1 --python examples/advanced/reducer_switch.py -- --report out/shot.json --still out/shot.png --still-frame 68 --frames out/shot --step 2
python scripts/preview.py anim out/shot --out out/shot.webp --fps 12
```

Expected report: `"ok": true`, 13 drivers, `make_frames` [34], `break_frames` [76], `max_rise_pressure_deg` about 26.9, zero tooth overlap, follower contact error below 1e-4, no switch penetration.

Status: **Tested** with Blender 5.3.1 (Cycles CPU) on Windows 11.
