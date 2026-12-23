import json
import math

import pytest
from conftest import ROOT

import actuation
import pivot
import preview
import spring

np = pytest.importorskip("numpy")


@pytest.mark.parametrize("zeta", [0.2, 1.0, 2.0])
def test_analytic_response_matches_numerical_integration(zeta):
    omega, x, v, t, dt = 9.0, 0.3, -2.0, 0.0, 1e-5
    while t < 0.5 - dt / 2:
        v += (-2 * zeta * omega * v - omega ** 2 * (x - 1)) * dt
        x += v * dt
        t += dt
    assert spring.response(0.5, zeta, omega, x0=0.3, v0=-2.0) == pytest.approx(x, abs=1e-3)


def test_designed_settle_has_the_requested_overshoot_and_duration():
    result = spring.design_settle(0.12, 14, 24)
    zeta, omega = result["zeta"], result["omega"]
    fine = [spring.response(i / 5000, zeta, omega) for i in range(10000)]
    assert max(fine) - 1 == pytest.approx(0.12, abs=1e-4)
    assert spring.settle_time(zeta, omega) == pytest.approx(14 / 24, abs=2e-3)
    assert spring.overshoot_from_zeta(spring.zeta_from_overshoot(0.3)) == pytest.approx(0.3)
    assert max(spring.design_settle(0, 10, 24)["frames"]) <= 1.0


def test_bounce_lands_on_frames_and_follows_the_geometric_series():
    result = spring.bounce(6, 0.45, 24)
    assert result["frames"][6] == pytest.approx(1.0)
    assert max(result["frames"]) <= 1.0 + 1e-9
    speeds = [hit["speed"] for hit in result["impacts"]]
    assert speeds[1] / speeds[0] == pytest.approx(0.45)
    assert result["total_time_ideal"] == pytest.approx(0.25 * 1.45 / 0.55)


def test_coil_geometry_and_bind():
    info = spring.coil_check(0.08, 0.8, 6, 2.0, 1.2, shear_modulus=80000)
    assert info["solid_length"] == pytest.approx((8 + 1) * 0.08)
    assert info["rate"] == pytest.approx(80000 * 0.08 ** 4 / (8 * 0.8 ** 3 * 6))
    with pytest.raises(spring.SpringError, match="coil bind"):
        spring.coil_check(0.08, 0.8, 6, 2.0, 0.6)
    free = np.array(spring.coil_points(0.08, 0.8, 6, 2.0))
    short = np.array(spring.coil_points(0.08, 0.8, 6, 1.2))
    half = np.array(spring.coil_points(0.08, 0.8, 6, 1.6))
    assert np.allclose((free + short) / 2, half)  # why one shape key is exact
    assert free[0, 2] == pytest.approx(0.04) and free[-1, 2] == pytest.approx(1.96)


def load(name):
    return json.loads((ROOT / "templates" / name).read_text(encoding="utf-8"))


@pytest.mark.parametrize("name", ["button_tactile.json", "trigger.json"])
def test_actuation_templates_fire_once_and_reset_shallower(name):
    result = actuation.sample(load(name))
    assert [e["event"] for e in result["events"]] == ["actuate", "reset"]
    assert result["values"][0] == 0 and result["values"][-1] == 0
    assert max(result["values"]) == pytest.approx(result["travel"])
    assert not result["warnings"]
    press = result["events"][0]["frame"]
    assert result["state"][press] == 1 and result["state"][press - 1] == 0


def test_actuation_rejects_chattering_and_warns_on_invisible_presses():
    spec = load("button_tactile.json")
    with pytest.raises(actuation.ActuationError, match="hysteresis"):
        actuation.sample({**spec, "reset": 2.0})
    assert actuation.sample({**spec, "press_ms": 40})["warnings"]


def rotation(axis, angle):
    a = np.array(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def test_hinge_recovered_from_two_poses():
    part = np.random.default_rng(3).uniform(-1, 1, (20, 3))
    axis, point = np.array([1.0, 2.0, 0.5]), np.array([0.3, -0.7, 0.2])
    r = rotation(axis, math.radians(57))
    moved = (part - point) @ r.T + point
    found = pivot.screw_axis(part, moved)
    assert found["type"] == "hinge" and found["angle_deg"] == pytest.approx(57)
    unit = axis / np.linalg.norm(axis)
    assert np.allclose(found["axis"], unit)
    assert np.linalg.norm(np.cross(np.array(found["point"]) - point, unit)) < 1e-9


def test_slide_and_screw_and_half_turn():
    part = np.random.default_rng(4).uniform(-1, 1, (10, 3))
    slide = pivot.screw_axis(part, part + [0, 0, 0.4])
    assert slide["type"] == "slide" and slide["distance"] == pytest.approx(0.4)
    screw = pivot.screw_axis(part, part @ rotation([0, 0, 1], 1.0).T + [0, 0, 0.3])
    assert screw["type"] == "screw" and screw["slide_along_axis"] == pytest.approx(0.3)
    half = pivot.screw_axis(part, part @ rotation([0, 1, 0], math.pi).T)
    assert half["angle_deg"] == pytest.approx(180) and abs(half["axis"][1]) == pytest.approx(1)


def test_circle_fit_from_a_noisy_arc():
    rng = np.random.default_rng(5)
    r = rotation([1, 1, 0], 0.6)
    angles = np.linspace(0, math.radians(150), 40)
    pts = np.c_[0.8 * np.cos(angles), 0.8 * np.sin(angles), np.zeros(40)] @ r.T + [1, 2, 3]
    found = pivot.fit_circle(pts + rng.normal(0, 1e-4, pts.shape))
    assert found["radius"] == pytest.approx(0.8, abs=1e-3)
    assert np.allclose(found["centre"], [1, 2, 3], atol=1e-3)
    assert abs(np.dot(found["axis"], r[:, 2])) == pytest.approx(1, abs=1e-5)
    with pytest.raises(pivot.PivotError, match="collinear"):
        pivot.fit_circle([[0, 0, 0], [1, 0, 0], [2, 0, 0]])


def test_hinge_reads_obj_exports(tmp_path):
    part = [[1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 1]]
    for name, pts in (("closed", part), ("open", np.array(part) @ rotation([0, 0, 1], 0.5).T)):
        (tmp_path / f"{name}.obj").write_text("".join(f"v {p[0]} {p[1]} {p[2]}\n" for p in pts), encoding="utf-8")
    assert pivot.main(["hinge", "--closed", str(tmp_path / "closed.obj"), "--open", str(tmp_path / "open.obj")]) == 0


def test_preview_frame_selection():
    assert preview.pick(list(range(10)), 4) == [0, 3, 6, 9]
    assert preview.pick([1, 2], 8) == [1, 2]


def test_y_up_obj_is_read_in_blender_axes(tmp_path):
    path = tmp_path / "p.obj"
    path.write_text("v 1 3 -2\n", encoding="utf-8")  # Blender's exporter writes (1, 2, 3) like this
    assert pivot.read_obj(path) == [[1, 2, 3]]
    assert pivot.read_obj(path, "z") == [[1, 3, -2]]


def test_events_give_the_scene_frame_as_well_as_the_sample_index():
    for event in actuation.sample(load("button_tactile.json"))["events"]:
        assert event["scene_frame"] == event["frame"] + 1
