import json
import math

import pytest
from conftest import ROOT

import cam
import linkage

SAFE = {"__builtins__": {}}
FUNCTIONS = {"cos": math.cos, "sin": math.sin, "atan2": math.atan2, "acos": math.acos, "asin": math.asin,
             "sqrt": math.sqrt, "pi": math.pi, "clamp": lambda v, lo, hi: max(lo, min(hi, v))}


def run(expression, t):
    return eval(expression, SAFE, {**FUNCTIONS, "t": t})


@pytest.mark.parametrize("lengths,kind", [
    ((4, 1.5, 3.5, 3), "crank-rocker"), ((1.5, 4, 3.5, 3), "drag-link (double crank)"),
    ((4, 3, 1.5, 3.5), "grashof double rocker"), ((4, 3, 2, 2.2), "non-grashof (triple rocker)"),
    ((4, 2, 4, 2), "change-point"),
])
def test_grashof_classes(lengths, kind):
    assert linkage.grashof(*lengths) == kind


@pytest.mark.parametrize("branch", [1, -1])
def test_fourbar_closes_and_driver_expressions_match(branch):
    solved = linkage.fourbar_solve(4, 1.5, 3.5, 3, branch=branch)
    previous = None
    for i in range(97):
        t = 2 * math.pi * i / 96
        p = linkage.fourbar_position(t, 4, 1.5, 3.5, 3, branch)
        assert math.dist(p["b"], p["c"]) == pytest.approx(3.5)
        assert math.dist((4, 0), p["c"]) == pytest.approx(3)
        theta3 = run(solved["drivers"]["coupler_angle"], t)
        theta4 = run(solved["drivers"]["rocker_angle"], t)
        tip = (p["b"][0] + 3.5 * math.cos(theta3), p["b"][1] + 3.5 * math.sin(theta3))
        assert tip == pytest.approx((4 + 3 * math.cos(theta4), 3 * math.sin(theta4)), abs=1e-6)
        if previous is not None:
            assert abs(theta4 - previous) < 0.3, "rocker angle must not jump by a full turn"
        previous = theta4


def test_transmission_angle_extremes_come_from_crank_at_0_and_180():
    solved = linkage.fourbar_solve(4, 1.5, 3.5, 3)
    angles = [row["transmission_deg"] for row in solved["samples"]]
    assert solved["transmission_deg"] == pytest.approx([min(angles), max(angles)])
    law_of_cosines = math.degrees(math.acos((3.5 ** 2 + 3 ** 2 - 2.5 ** 2) / (2 * 3.5 * 3)))
    assert solved["transmission_deg"][0] == pytest.approx(law_of_cosines)


def test_linkage_that_cannot_turn_is_reported():
    solved = linkage.fourbar_solve(4, 3, 2, 2.2)
    assert not solved["full_turn"] and solved["warnings"]
    with pytest.raises(linkage.LinkageError):
        linkage.fourbar_solve(10, 1, 1, 1)


def test_slider_crank_stroke_and_rod_length():
    solved = linkage.slider_solve(1, 3)
    assert solved["stroke"] == pytest.approx(2.0)
    offset = linkage.slider_solve(1, 3, 0.3)
    xs = [r["x"] for r in offset["samples"]]
    assert min(xs) == pytest.approx(offset["x_range"][0], abs=1e-3)
    assert max(xs) == pytest.approx(offset["x_range"][1], abs=1e-3)
    for t in (0.3, 2.0, 4.4):
        x = run(offset["drivers"]["slider_x"], t)
        assert math.dist((math.cos(t), math.sin(t)), (x, 0.3)) == pytest.approx(3)


def program():
    return json.loads((ROOT / "templates" / "cam_program.json").read_text(encoding="utf-8"))


@pytest.mark.parametrize("law,velocity,acceleration", [
    ("harmonic", 1.57, 4.93), ("cycloidal", 2.0, 6.28), ("poly345", 1.88, 5.77), ("poly4567", 2.19, 7.51)])
def test_motion_law_peaks_match_published_coefficients(law, velocity, acceleration):
    rows = [cam.LAWS[law](i / 2000) for i in range(2001)]
    assert rows[0][0] == pytest.approx(0) and rows[-1][0] == pytest.approx(1)
    assert max(r[1] for r in rows) == pytest.approx(velocity, abs=0.006)
    assert max(r[2] for r in rows) == pytest.approx(acceleration, abs=0.006)


def test_cam_surface_keeps_one_roller_radius_from_the_roller_centre():
    design = cam.design(program())
    assert not design["faults"] and design["max_lift"] == pytest.approx(0.35)
    from gear_train import _distance_to_outline
    for row in design["samples"][::40]:
        t = math.radians(row["cam_deg"])
        x, y = design["offset"], design["follower_y0"] + row["lift"]
        local = (math.cos(t) * x + math.sin(t) * y, -math.sin(t) * x + math.cos(t) * y)
        assert _distance_to_outline(local, design["profile"]) == pytest.approx(0.16, abs=2e-3)


def test_pressure_angle_matches_the_numerical_normal_of_the_pitch_curve():
    design = cam.design(program(), samples=3600)
    y0, e = design["follower_y0"], design["offset"]

    def pitch(theta):
        s = cam.motion(design["program"], theta)[0]
        x, y = e, y0 + s
        return (math.cos(theta) * x + math.sin(theta) * y, -math.sin(theta) * x + math.cos(theta) * y)

    for degrees in (30, 50, 80, 200, 250):
        t, h = math.radians(degrees), 1e-6
        (ax, ay), (bx, by) = pitch(t - h), pitch(t + h)
        # Follower direction (+Y world) in the cam frame is (sin t, cos t).
        tangent = math.atan2(by - ay, bx - ax)
        follower = math.atan2(math.cos(t), math.sin(t))
        angle_to_normal = math.degrees((follower - (tangent + math.pi / 2) + math.pi / 2) % math.pi - math.pi / 2)
        expected = design["samples"][degrees * 10]["pressure_deg"]
        assert abs(angle_to_normal) == pytest.approx(abs(expected), abs=0.01)


def test_cam_faults_and_bad_programs():
    sharp = program()
    sharp["segments"][0].update(deg=20, lift=0.9)
    sharp["segments"][1]["deg"] = 140
    assert cam.design(sharp)["faults"]
    unclosed = program()
    unclosed["segments"][2] = {"type": "dwell", "deg": 120}
    with pytest.raises(cam.CamError, match="add a return"):
        cam.design(unclosed)
    short = program()
    short["segments"].pop()
    with pytest.raises(cam.CamError, match="360"):
        cam.design(short)


@pytest.mark.parametrize("lengths", [(4, 1.5, 3.5, 3), (4, 3, 2, 2.2), (4, 3, 1.5, 3.5), (2, 3, 4, 1.5), (3, 3, 5, 1)])
def test_reported_crank_arcs_match_what_assembles(lengths):
    arcs = linkage.crank_ranges(*lengths)
    for degrees in range(360):
        inside = any(a <= degrees + turn <= b for a, b in arcs for turn in (-360, 0))
        try:
            linkage.fourbar_position(math.radians(degrees), *lengths)
            assembles = True
        except linkage.LinkageError:
            assembles = False
        assert inside == assembles, degrees
