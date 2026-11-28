"""Frame geometry solver: nodes and derived numbers against hand calculations."""

import math

import pytest

from cadbuildr.bikes import (
    FORMULAS,
    PRESETS,
    FrameGeometry,
    GeometryError,
    UnknownStandard,
    frame_geometry,
)


def _R(bsd, w):
    return bsd / 2 + w


def test_stack_reach_and_axles():
    g = FrameGeometry(
        stack=570,
        reach=385,
        head_angle=72.5,
        seat_angle=73.5,
        bb_drop=72,
        chainstay=410,
        fork_length=370,
        fork_offset=45,
        tyre_width=28,
    )
    s = g.solve(lower_stack=11.5)
    assert s.nodes["ht_top"] == pytest.approx((385, 0, 570))
    rx = -math.sqrt(410**2 - 72**2)
    assert s.nodes["rear_axle"] == pytest.approx((rx, 0, 72))
    # head tube solved so the front axle is level with the rear one
    assert s.nodes["front_axle"][2] == pytest.approx(72, abs=1e-6)
    h = math.radians(72.5)
    htl = (570 - 72 + 45 * math.cos(h)) / math.sin(h) - 11.5 - math.sqrt(370**2 - 45**2)
    assert s.head_tube_length == pytest.approx(htl)
    # crown race to axle is exactly the axle-to-crown
    c, f = s.nodes["crown_race"], s.nodes["front_axle"]
    assert math.dist(c, f) == pytest.approx(370)
    assert not s.issues


def test_derived_numbers_match_the_formulas():
    g = frame_geometry("road")
    s = g.solve(lower_stack=11.5)
    h, a = math.radians(g.head_angle), math.radians(g.seat_angle)
    R = _R(622, g.tyre_width)
    trail = (R * math.cos(h) - g.fork_offset) / math.sin(h)
    d = s.derived
    assert d["trail"] == pytest.approx(trail)
    assert d["mechanical_trail"] == pytest.approx(trail * math.sin(h))
    assert d["wheel_flop"] == pytest.approx(trail * math.sin(h) * math.cos(h))
    assert d["wheelbase"] == pytest.approx(
        s.nodes["front_axle"][0] - s.nodes["rear_axle"][0]
    )
    assert d["front_centre"] == pytest.approx(s.nodes["front_axle"][0])
    assert d["effective_top_tube"] == pytest.approx(g.reach + g.stack / math.tan(a))
    assert d["bb_height"] == pytest.approx(R - g.bb_drop)
    # road 56 sanity: 57-62 mm trail, ~990 mm wheelbase
    assert 55 < d["trail"] < 63 and 970 < d["wheelbase"] < 1010
    # toe clearance (ISO 4210-2 method): tyre arc at pedal height minus the crank
    fx, fz = s.nodes["front_axle"][0], s.nodes["front_axle"][2]
    toe = fx - math.sqrt(R**2 - fz**2) - g.crank_length
    assert d["toe_clearance"] == pytest.approx(toe)
    assert d["toe_overlap"] == pytest.approx(max(0.0, g.toe_reach - toe))
    assert set(FORMULAS) >= {"trail", "wheelbase", "front_centre", "standover"}


def test_top_tube_meets_seat_tube_on_its_axis():
    s = frame_geometry("gravel").solve()
    x, _, z = s.nodes["tt_seat"]
    a = math.radians(73.5)
    assert z / -x == pytest.approx(math.tan(a))  # on the seat-tube line through the BB
    tx, _, tz = s.nodes["tt_head"]
    assert math.degrees(math.atan2(tz - z, tx - x)) == pytest.approx(8.0)  # the slope


def test_given_head_tube_length_reports_pitch():
    g = frame_geometry("road", head_tube_length=140.0)
    s = g.solve()
    assert [i["code"] for i in s.issues] == ["bikes.geometry.level"]
    assert s.derived["front_axle_dz"] > 2  # a short head tube lifts the front axle


@pytest.mark.parametrize("name", list(PRESETS))
def test_presets_solve_level(name):
    s = PRESETS[name].solve()
    assert abs(s.derived["front_axle_dz"]) < 1e-6
    assert 60 <= s.head_tube_length <= 260


@pytest.mark.parametrize(
    "bad",
    [
        dict(fork_offset=400),
        dict(chainstay=100),
        dict(head_angle=50),
        dict(top_tube_slope=-80),
        dict(seat_tube_length=100),
    ],
)
def test_impossible_geometry_raises(bad):
    with pytest.raises(GeometryError):
        frame_geometry("road", **bad).solve()


def test_unknown_preset():
    with pytest.raises(UnknownStandard):
        frame_geometry("tandem")
