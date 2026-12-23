"""Stand in for a delivered model: unrigged gears with anonymous names and a button cap.

    blender -b -t 4 --python-exit-code 1 --python make_assets.py -- assets.blend

Nothing here is animated or parented. The button cap's origin is deliberately left at the world
origin, the usual state of an imported CAD or glTF part.
"""
import sys
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[2] / "scripts"
sys.path.insert(0, str(SCRIPTS))

import bpy

import blender_parts as parts
import gear_train

out = Path(sys.argv[sys.argv.index("--") + 1]).resolve()
parts.reset_scene(24, 48)
solved = gear_train.solve(gear_train.load(str(SCRIPTS.parent / "templates" / "gear_train.json")))
brass = parts.material("brass", (0.72, 0.5, 0.2), 1.0, 0.34)
steel = parts.material("steel", (0.55, 0.57, 0.6), 1.0, 0.32)
names = {"drive": "Part.001", "idler": "Part.002", "hub": "Part.003", "out": "Part.004"}
for index, gear in enumerate(solved["gears"]):
    outline = gear_train.profile(gear["teeth"], gear["module"], 20.0, 0.04)
    holes = [parts.circle(0.09)] + parts.bolt_circle(3, gear["radii"]["root"] * 0.56, gear["radii"]["root"] * 0.2)
    # Modelled at rotation zero: the rig supplies the phase that seats the teeth.
    part = parts.plate(names[gear["name"]], outline, 0.18, brass if index % 2 == 0 else steel, holes,
                       (gear["centre"][0], gear["centre"][1], gear["layer"] * 0.2), bevel=0.012)
    part.rotation_mode = "QUATERNION"  # how Blender's glTF importer leaves objects

cap = parts.box("Part.005", (1.3, 0.5, 0.3), parts.material("red", (0.55, 0.05, 0.03), 0.0, 0.35), bevel=0.1)
for vertex in cap.data.vertices:  # geometry away from the origin, as imported parts often are
    vertex.co.x += 2.4
    vertex.co.y += 1.5
parts.box("backplate", (12, 8, 0.1), parts.material("dark", (0.05, 0.055, 0.065), 0.3, 0.55), (0, 0, -0.45))
parts.studio(8.4, centre=(-0.2, 0.0))
out.parent.mkdir(parents=True, exist_ok=True)
bpy.ops.wm.save_as_mainfile(filepath=str(out))
print(f"saved {out.name}")
