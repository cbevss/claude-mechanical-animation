import json
import math
from fractions import Fraction

import pytest
from conftest import ROOT

import gear_train as g


def template(name):
    return json.loads((ROOT / "templates" / name).read_text(encoding="utf-8"))


def pair(z1=24, z2=18, angle=0.0, **extra):
    return {"module": 0.1, "gears": [{"name": "a", "teeth": z1, "position": [0, 0]},
                                     {"name": "b", "teeth": z2, "mesh": "a", "angle_deg": angle}], **extra}


def test_compound_train_ratios_directions_and_centres():
    out = {x["name"]: x for x in g.solve(template("gear_train.json"))["gears"]}
    assert [out[n]["ratio"] for n in ("drive", "idler", "hub", "out")] == ["1/1", "-4/3", "-4/3", "8/3"]
    assert out["idler"]["centre"] == pytest.approx([-0.1, 0.0])  # 0.1 * (24 + 18) / 2 from -2.2
    assert math.dist(out["hub"]["centre"], out["out"]["centre"]) == pytest.approx(0.1 * (36 + 18) / 2)
    assert out["out"]["rpm"] == pytest.approx(7.5 * 8 / 3)


@pytest.mark.parametrize("z1,z2,angle", [(24, 18, 0), (24, 18, 37.3), (19, 41, -112), (40, 17, 200)])
def test_solved_phase_never_overlaps_and_half_a_pitch_off_does(z1, z2, angle):
    result = g.solve(pair(z1, z2, angle))
    assert g.check(result, steps=12)["ok"]
    result["gears"][1]["rotation_rad"] += math.pi / z2
    assert not g.check(result, steps=12)["ok"]


def test_planetary_speeds_follow_willis_for_every_arrangement():
    zs, zr = 24, 60
    for fixed in ("sun", "ring", "carrier"):
        for driven in ("sun", "ring", "carrier"):
            if fixed == driven:
                continue
            w = g.planetary_speeds(zs, zr, fixed, driven)
            assert w["sun"] * zs + w["ring"] * zr == w["carrier"] * (zs + zr)
            assert w[fixed] == 0 and w[driven] == 1
    assert g.planetary_speeds(zs, zr, "ring", "sun")["carrier"] == Fraction(zs, zs + zr)
    assert g.planetary_speeds(zs, zr, "carrier", "sun")["ring"] == Fraction(-zs, zr)


def test_planetary_template_meshes_every_planet_with_sun_and_ring():
    result = g.solve(template("planetary.json"))
    gears = {x["name"]: x for x in result["gears"]}
    carrier = result["carrier"]["ratio_value"]
    for k in (1, 2, 3):
        planet = gears[f"planet{k}"]
        # Planet speed seen from the ring side must agree with the speed seen from the sun side.
        assert planet["ratio_value"] == pytest.approx(carrier + 60 / 18 * (0 - carrier))
        result["meshes"] = [{"a": "sun", "b": planet["name"]}, {"a": planet["name"], "b": "ring"}]
        assert g.check(result, steps=12)["ok"]


def test_contact_ratio_matches_the_published_khk_table():
    # KHK Gear Technical Reference, Table 10.1: standard 20 degree spur gears.
    assert g.contact_ratio(20, 20, 1.0, 20.0) == pytest.approx(1.557, abs=0.001)
    assert g.contact_ratio(17, 17, 1.0, 20.0) == pytest.approx(1.514, abs=0.001)


def test_undercut_limit_is_about_seventeen_teeth():
    assert g.min_teeth_without_undercut(20) == pytest.approx(17.097, abs=0.001)
    assert any("undercut" in w for w in g.solve(pair(30, 12))["warnings"])


def test_aliasing_warning_gives_a_usable_limit():
    warnings = g.solve(pair(input={"gear": "a", "rpm": 60}))["warnings"]
    assert any("backwards" in w and "below 30 rpm" in w for w in warnings)


@pytest.mark.parametrize("spec,match", [
    ({"module": 0.1, "gears": []}, "no gears"),
    (pair(z2=5), "6 or more"),
    ({"planetary": {"module": 1, "sun": 20, "planet": 15, "planets": 3}}, "not divisible"),
    ({"planetary": {"module": 1, "sun": 12, "planet": 30, "planets": 4}}, "collide"),
    ({"planetary": {"module": 1, "sun": 24, "planet": 18, "ring": 61}}, "ring must have"),
])
def test_impossible_designs_are_rejected(spec, match):
    with pytest.raises(g.SpecError, match=match):
        g.solve(spec)


def test_three_external_gears_in_a_ring_are_locked():
    side = 0.1 * 20
    spec = pair(20, 20)
    spec["gears"].append({"name": "c", "teeth": 20, "mesh": "b", "angle_deg": 120, "also_mesh": ["a"]})
    assert math.dist((side / 2, side * math.sqrt(3) / 2), (0, 0)) == pytest.approx(side)
    with pytest.raises(g.SpecError, match="locked"):
        g.solve(spec)


def test_driver_expressions_reproduce_the_ratio_and_stay_simple():
    for gear in g.solve(template("gear_train.json"))["gears"]:
        expression = gear["driver_expression"]
        assert len(expression) <= 255 and "**" not in expression
        value = eval(expression, {"__builtins__": {}}, {"t": 1.5})
        assert value == pytest.approx(gear["rotation_rad"] + 1.5 * gear["ratio_value"])


def test_backlash_holds_the_output_until_slack_is_taken_up():
    out = g.with_backlash([0.0, 0.5, 1.0, 0.95, 0.85, 0.5], play=0.2, start=0.0)
    assert out == pytest.approx([0.0, 0.4, 0.9, 0.9, 0.9, 0.6])


def test_command_line_round_trip(tmp_path):
    out = tmp_path / "solved.json"
    assert g.main(["solve", str(ROOT / "templates" / "gear_train.json"), "--out", str(out)]) == 0
    assert json.loads(out.read_text(encoding="utf-8"))["kind"] == "train"
    assert g.main(["check", str(ROOT / "templates" / "planetary.json"), "--steps", "8"]) == 0
    assert g.main(["solve", str(tmp_path / "absent.json")]) == 2


@pytest.mark.parametrize("ring_first", [True, False])
def test_ring_mesh_can_be_confirmed_with_also_mesh(ring_first):
    # Odd tooth difference: measuring the direction from the wrong centre is half a pitch out.
    ring, pinion = {"name": "r", "teeth": 60, "internal": True}, {"name": "p", "teeth": 17}
    first, second = (ring, pinion) if ring_first else (pinion, ring)
    first["position"] = [0, 0]
    second.update(mesh=first["name"], angle_deg=25, also_mesh=[first["name"]])
    assert g.check(g.solve({"module": 0.1, "gears": [first, second]}), steps=12)["ok"]
