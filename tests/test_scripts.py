import json
import math
import os
import shlex
import shutil
import struct
import subprocess
import sys

import pytest
from conftest import ROOT

CLI = ["scripts/gear_train.py", "scripts/linkage.py", "scripts/cam.py", "scripts/pivot.py", "scripts/spring.py",
       "scripts/actuation.py", "scripts/build_mechanism.py", "scripts/apply_rig.py", "scripts/preview.py",
       "scripts/validate.py"]


@pytest.mark.parametrize("script", CLI)
def test_help_exits_zero(script):
    done = subprocess.run([sys.executable, str(ROOT / script), "--help"], capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    assert "usage" in done.stdout.lower()


def test_blender_script_outside_blender_says_how_to_run_it():
    done = subprocess.run([sys.executable, str(ROOT / "scripts" / "build_mechanism.py"), "--scene", "gears"],
                          capture_output=True, text=True)
    assert done.returncode == 2 and "inside Blender" in done.stderr


@pytest.mark.parametrize("path", sorted((ROOT / "templates").glob("*.json")), ids=lambda p: p.name)
def test_every_template_loads_into_its_solver(path):
    import actuation
    import cam
    import gear_train
    data = json.loads(path.read_text(encoding="utf-8"))
    if "gears" in data or "planetary" in data:
        assert not gear_train.solve(data)["warnings"]
    elif "segments" in data:
        assert not cam.design(data)["faults"]
    else:
        assert actuation.sample(data)["events"]


# Blender tests run when Blender is on PATH, or when BLENDER_CMD gives the command that starts it.
COMMAND = os.environ.get("BLENDER_CMD", "")
BLENDER = shlex.split(COMMAND.replace("\\", "/") if os.name == "nt" else COMMAND) or ([shutil.which("blender")] if shutil.which("blender") else [])
needs_blender = pytest.mark.skipif(not BLENDER, reason="Blender not found (set BLENDER_CMD or put blender on PATH)")


def blender(*args):
    done = subprocess.run([*BLENDER, "-b", "-t", "4", *map(str, args)], capture_output=True, text=True,
                          encoding="utf-8", errors="replace")
    assert done.returncode == 0, (done.stdout + done.stderr)[-4000:]
    return done.stdout


@needs_blender
@pytest.mark.parametrize("scene", ["gears", "planetary", "linkage", "cam", "button", "trigger"])
def test_blender_scene_passes_its_own_verification(tmp_path, scene):
    report = tmp_path / "report.json"
    blender("--python-exit-code", "1", "--python", ROOT / "scripts" / "build_mechanism.py", "--",
            "--scene", scene, "--report", report)
    data = json.loads(report.read_text(encoding="utf-8"))
    assert data["ok"] and data["drivers"] > 0, data["failures"]


@needs_blender
@pytest.mark.parametrize("scene,spec", [
    ("gears", {"module": 1.5, "fps": 30, "input": {"gear": "wind", "rpm": 5}, "gears": [
        {"name": "wind", "teeth": 20, "position": [0, 0]}, {"name": "big", "teeth": 50, "mesh": "wind", "angle_deg": 20},
        {"name": "small", "teeth": 17, "coaxial": "big"}, {"name": "dial", "teeth": 51, "mesh": "small", "angle_deg": 80}]}),
    ("linkage", {"ground": 40, "crank": 30, "coupler": 20, "rocker": 22}),  # the crank cannot turn fully
    ("cam", {"base_radius": 12, "roller_radius": 3, "segments": [
        {"type": "rise", "deg": 120, "lift": 5}, {"type": "dwell", "deg": 90}, {"type": "return", "deg": 150}]}),
], ids=["gears", "linkage", "cam"])
def test_blender_builds_a_user_spec_in_other_units(tmp_path, scene, spec):
    path, report = tmp_path / "spec.json", tmp_path / "report.json"
    path.write_text(json.dumps(spec), encoding="utf-8")
    blender("--python-exit-code", "1", "--python", ROOT / "scripts" / "build_mechanism.py", "--",
            "--scene", scene, "--spec", path, "--report", report)
    data = json.loads(report.read_text(encoding="utf-8"))
    assert data["ok"], data["failures"]


def glb_animations(path):
    """Animations of a .glb as [(name, {node name: (path, values)})], read without any 3D library."""
    data = path.read_bytes()
    length = struct.unpack_from("<I", data, 12)[0]
    doc, blob = json.loads(data[20:20 + length]), data[28 + length:]
    width = {"SCALAR": 1, "VEC3": 3, "VEC4": 4}

    def read(index):
        accessor = doc["accessors"][index]
        view = doc["bufferViews"][accessor["bufferView"]]
        n = width[accessor["type"]]
        start = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
        flat = struct.unpack_from(f"<{accessor['count'] * n}f", blob, start)
        return [flat[i:i + n] for i in range(0, len(flat), n)]

    out = []
    for animation in doc.get("animations", []):
        channels = {}
        for channel in animation["channels"]:
            sampler = animation["samplers"][channel["sampler"]]
            node = doc["nodes"][channel["target"]["node"]]["name"]
            channels[node] = (channel["target"]["path"], read(sampler["output"]))
        out.append((animation.get("name"), channels))
    return out


@needs_blender
def test_gltf_export_is_one_clip_carrying_the_driven_motion(tmp_path):
    glb = tmp_path / "gears.glb"
    blender("--python-exit-code", "1", "--python", ROOT / "scripts" / "build_mechanism.py", "--",
            "--scene", "gears", "--gltf", glb)
    animations = glb_animations(glb)
    assert len(animations) == 1, "a viewer that plays one clip must move every gear"
    channels = animations[0][1]
    assert {"drive", "idler", "hub", "out"} <= set(channels)
    import gear_train
    gear = gear_train.solve(gear_train.load(str(ROOT / "templates" / "gear_train.json")))["gears"][-1]
    turned = 7.5 * 2 * math.pi / 60 * 12 / 24  # input angle at frame 13
    expected = gear["rotation_rad"] + gear["ratio_value"] * turned
    path, values = channels["out"]
    # Blender +Z is glTF +Y, so the gear angle is carried by the quaternion's y and w.
    x, y, z, w = values[12]
    assert path == "rotation"
    assert (2 * math.atan2(y, w) - expected + math.pi) % (2 * math.pi) - math.pi == pytest.approx(0, abs=1e-4)


@needs_blender
def test_apply_rig_drives_an_unrigged_file(tmp_path):
    import gear_train
    assets, solved, report = tmp_path / "assets.blend", tmp_path / "solved.json", tmp_path / "report.json"
    gear_train.main(["solve", str(ROOT / "templates" / "gear_train.json"), "--out", str(solved)])
    import actuation
    keys = tmp_path / "keys.json"
    actuation.main(["keys", str(ROOT / "templates" / "button_tactile.json"), "--out", str(keys)])
    example = ROOT / "examples" / "intermediate"
    blender("--python-exit-code", "1", "--python", example / "make_assets.py", "--", assets)
    blender(assets, "--python-exit-code", "1", "--python", ROOT / "scripts" / "apply_rig.py", "--",
            "--train", solved, "--map", example / "names.json", "--report", report,
            "--origin", "Part.005", "2.4", "1.5", "0", "--keys", keys, "--object", "Part.005", "--axis", "y",
            "--scale", "0.08", "--sign", "-1",
            "--save", tmp_path / "rigged.blend")
    assert json.loads(report.read_text(encoding="utf-8"))["ok"]


@needs_blender
def test_advanced_example_verifies(tmp_path):
    report = tmp_path / "report.json"
    blender("--python-exit-code", "1", "--python", ROOT / "examples" / "advanced" / "reducer_switch.py", "--",
            "--report", report)
    data = json.loads(report.read_text(encoding="utf-8"))
    assert data["ok"], data["failures"]
    assert data["detail"]["make_frames"] == [34] and data["detail"]["break_frames"] == [76]
