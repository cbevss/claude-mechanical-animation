# Troubleshooting

## Drivers

| Symptom | Cause | Fix |
|---|---|---|
| Driver field shows red or does nothing when the file is reopened | expression is outside the simple subset and auto-run scripts is off (the console says `restricted access disallows name`) | rewrite with the simple functions; no `math.`, `**`, `%` |
| Expression cut off mid-way | Blender stores 255 characters | split into intermediate custom properties, or round the constants; `blender_parts.add_driver` raises instead of truncating |
| Keys or drivers on `rotation_euler` are there but nothing turns | the object is in quaternion mode, as glTF imports are | `obj.rotation_mode = "XYZ"` before animating |
| Part jumps by a full turn between frames | `atan2` wrapping | offset by π as in `linkage.py`, or unwrap before baking |
| Driver works forward, wrong when scrubbing | expression depends on history (backlash, accumulation) | bake it to keys |
| `AttributeError: 'Action' object has no attribute 'fcurves'` | code written for Blender 4.x or earlier | `anim_utils.action_ensure_channelbag_for_slot(action, slot).fcurves` |
| Lookup-curve driver returns the input value | the new driver F-curve already has two points (0,0) and (1,1) | remove them before adding the table |

## Gears

| Symptom | Cause | Fix |
|---|---|---|
| Teeth overlap at rest | phase not solved, or a mesh whose tooth 0 is elsewhere | apply the solved rest angle plus `offset_deg` |
| Overlap appears only while turning | ratio entered as a rounded decimal or wrong sign | use the fraction from the solver |
| `apply_rig.py` says the pair is at a different angle | the spec's `angle_deg` is not the model's centre direction | enter the measured direction and solve again |
| Visible gap between teeth | centre distance too large, or modules differ | recompute `m (z1 + z2) / 2` |
| Tips dig into roots with few teeth | undercut region; this outline has a radial flank below the base circle | 17 teeth or more |
| `locked train` | an odd loop of external meshes, or unequal ratios round a loop | remove a mesh or add an idler |
| Planets cannot be spaced | `(sun + ring) / N` not an integer | change the tooth counts |

## Geometry and transforms

| Symptom | Cause | Fix |
|---|---|---|
| Part orbits instead of spinning | origin off the axis | `pivot.py circle`, then `apply_rig.py --origin` |
| Hinge point from OBJ files is nowhere near the part | up axis of the OBJ misread | `pivot.py hinge --obj-up z` (default is Y-up) |
| Linkage comes apart near the end of its swing | crank outside `crank_range_deg`; the driver's `clamp` hides the error | shorten the swing or change the lengths |
| Sound is one frame early | 0-based sample index used as a scene frame | use `scene_frame` |
| Part shears as it rotates | non-uniform scale on a parent | apply scale on the whole chain |
| Child jumps when parented | parent inverse | set `matrix_world` again after parenting, or parent with keep transform |
| Spring detaches from its seat | spring length and moving part keyed separately | drive the shape key from the same channel as the part |
| Shape key value pops | value driven beyond 0..1 and clipped | compute it with `clamp` and check travel does not exceed the minimum length |

## Rendering and export

| Symptom | Cause | Fix |
|---|---|---|
| Wheel looks stationary | one tooth pitch per frame | change speed; see `fundamentals.md` |
| Exported GLB does not move | `ACTIONS` export mode skips driven objects | `export_animation_mode="SCENE"` |
| Only one part moves in the viewer | one animation per object | `export_anim_scene_split_object=False` |
| Script fails but the exit code is 0 | Blender swallows Python errors | pass `--python-exit-code 1` before `--python` |
| Printed report missing from the end of a log | Python output is printed before Blender's header lines when captured | search the whole log |
