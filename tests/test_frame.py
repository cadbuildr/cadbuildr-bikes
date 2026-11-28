"""BikeFrame: assembly, placement by interfaces, checks, cut list, BOM, demos, manifest."""

import math

import numpy as np
import pytest

from cadbuildr.foundation.compute_functions import tf_in_component
from cadbuildr.foundation.dag_utils import show_dag
from cadbuildr.foundation.interfaces import IncompatibleInterfaces
from cadbuildr.foundation.library import get_manifest
from cadbuildr.foundation.library.evaluate import evaluate
from cadbuildr.foundation.math_utils import quaternion_rotate_vector

from cadbuildr.bikes import (
    BikeFrame,
    HardtailMTBFrame,
    IncompatibleStandard,
    LuggedSteelRoadFrame,
    MitreError,
    RigidFork,
    WheelEnvelope,
    fillet_section_area,
    fork_layout,
    frame_configurations,
)

CONFIGS = frame_configurations()


@pytest.fixture(scope="module")
def road():
    return LuggedSteelRoadFrame()


@pytest.fixture(scope="module")
def hardtail():
    return HardtailMTBFrame()


def _world(asm, part, anchor):
    t, q = tf_in_component(part.anchor(anchor).frame, asm)
    return np.array(t), np.array(quaternion_rotate_vector(list(q), [0.0, 0.0, 1.0]))


def errors(issues):
    return [i for i in issues if i["severity"] == "error"]


# --------------------------------------------------------------------------- manifest


def test_manifest_lists_every_item():
    m = get_manifest("cadbuildr.bikes")
    assert "errors" not in m
    ids = {i["id"] for i in m["items"]}
    assert ids == {
        "bikes:BikeFrame",
        "bikes:LuggedSteelRoadFrame",
        "bikes:HardtailMTBFrame",
        "bikes:RigidFork",
        "bikes:BottomBracketShell",
        "bikes:HeadTube",
        "bikes:Dropout",
        "bikes:BrakeMountBoss",
        "bikes:ButtedTube",
        "bikes:WheelEnvelope",
    }
    assert m["toolbar"]["tab"] == "Bikes"
    listed = {i for s in m["toolbar"]["sections"] for i in s["items"]}
    assert {f"bikes:{i}" for i in listed} == ids or listed == ids
    frame = next(i for i in m["items"] if i["id"] == "bikes:BikeFrame")
    names = {c["name"] for c in frame["configurations"]}
    assert {"road", "gravel", "mtb_hardtail", "track", "city"} <= names
    types = {i["type"] for it in m["items"] for i in it.get("interfaces", [])}
    assert {
        "BBShellBore",
        "SteeringSeat",
        "HubAxle",
        "BrakeMount",
        "SeatpostBore",
    } <= types or {"BBShellBore", "SteeringSeat", "HubAxle", "BrakeMount"} <= types


@pytest.mark.parametrize(
    "item,inputs",
    [
        ("bikes:BikeFrame", CONFIGS["gravel"]),
        ("bikes:BikeFrame", dict(CONFIGS["track"], wheels=False)),
        ("bikes:BottomBracketShell", {"standard": "BSA73", "thread": "modelled"}),
        ("bikes:HeadTube", {"standard": "ZS44/EC49", "length": 110}),
        ("bikes:Dropout", {"axle": "12x142", "side": "drive"}),
        (
            "bikes:RigidFork",
            {
                "fork_length": 395,
                "offset": 50,
                "steerer": "1-1/8-1.5",
                "axle": "12x100",
                "brake": "flat",
                "rotor": 160,
            },
        ),
        (
            "bikes:WheelEnvelope",
            {"bsd": "559", "tyre_width": 53, "axle": "QR135", "rotor": 160},
        ),
        ("bikes:BrakeMountBoss", {"standard": "IS", "rotor": 160}),
        (
            "bikes:ButtedTube",
            {"od": 34.9, "butt_wall": 0.9, "centre_wall": 0.6, "length": 700},
        ),
    ],
)
def test_eval(item, inputs):
    r = evaluate({"item": item, "inputs": inputs})
    assert r["ok"], r.get("error")
    assert errors(r["dag"].get("checks", [])) == []


@pytest.mark.parametrize("name", sorted(CONFIGS))
def test_every_preset_builds_clean(name):
    f = BikeFrame(**CONFIGS[name])
    issues = f.check()
    assert errors(issues) == [], issues
    assert not [
        i
        for i in issues
        if i["code"].startswith("interface") or "unconnected" in i["code"]
    ]
    c = f.clearances()
    assert c["tyre_chainstay"] >= 6.0 and c["tyre_seatstay"] >= 6.0


# --------------------------------------------------------------------------- placement


def test_wheels_and_fork_land_on_the_solved_axles(hardtail):
    f = hardtail
    rear, front = f.solved.nodes["rear_axle"], f.solved.nodes["front_axle"]
    p, z = _world(f, f.wheels["rear"], "hub_centre")
    assert p == pytest.approx(rear, abs=1e-6) and z == pytest.approx(
        [0, 1, 0], abs=1e-9
    )
    p, _ = _world(f, f.wheels["front"], "hub_centre")
    assert p == pytest.approx(front, abs=1e-6)
    p, z = _world(f, f.fork_parts["crown"], "crown_race")
    assert p == pytest.approx(f.solved.nodes["crown_race"], abs=1e-6)
    assert z == pytest.approx(-f.solved.steering_axis, abs=1e-9)
    p, _ = _world(f, f.seat_tube, "seatpost")
    assert p == pytest.approx(f.solved.nodes["st_top"], abs=1e-6)
    p, _ = _world(f, f.tubes["top_tube"], "node_b")
    assert p == pytest.approx(f.solved.nodes["tt_seat"], abs=1e-6)


def test_fork_and_head_tube_standards_must_match():
    with pytest.raises(IncompatibleStandard):
        from cadbuildr.bikes.standards import check_fork_fits, head_tube_standard

        check_fork_fits(head_tube_standard("EC34/EC34"), "1-1/8-1.5")
    f = HardtailMTBFrame(wheels=False)
    assert f.steerer == "1-1/8-1.5"
    race = f.fork_parts["crown"].interface("crown_race").spec
    assert race.race == "40"


def test_wrong_wheel_axle_is_refused(road):
    asm = LuggedSteelRoadFrame(wheels=False)
    wheel = WheelEnvelope("622", 25, "12x142")
    with pytest.raises(IncompatibleInterfaces):
        asm.connect(
            wheel.interface("hub_centre"), asm.dropouts["left"].interface("hub_centre")
        )


# --------------------------------------------------------------------------- checks


def test_tyre_chainstay_check_in_checks_hook():
    f = BikeFrame(
        **dict(CONFIGS["mtb_hardtail"], stay_bend=False, wheels=False, fork=False)
    )
    codes = {i["code"]: i for i in f.__checks__()}
    assert codes["bikes.clearance.tyre_chainstay"]["severity"] == "error"
    assert codes["bikes.clearance.tyre_chainstay"]["delta"]["clearance"] < 6
    dag_codes = [i["code"] for i in show_dag(f)["checks"]]
    assert "bikes.clearance.tyre_chainstay" in dag_codes


def test_bent_stays_clear_the_tyre(hardtail):
    c = hardtail.clearances()
    assert c["tyre_chainstay"] >= 6.0 and c["tyre_seatstay"] >= 6.0
    assert len(hardtail.stay_segments["chainstay_left"]) == 2
    # the elbow is a mitre: both segments cut on the same plane
    seg1, seg2 = (hardtail.tubes[r] for r in hardtail.stay_segments["chainstay_left"])
    assert seg1.cut_data()["host_b"] == "elbow" and seg2.cut_data()["host_a"] == "elbow"
    assert seg1.cut_data()["mitre_b"] == pytest.approx(
        seg2.cut_data()["mitre_a"], abs=0.05
    )


def test_toe_and_heel(road):
    c = road.clearances()
    issues = {i["code"] for i in road.check()}
    assert c["toe_clearance"] == pytest.approx(road.solved.derived["toe_clearance"])
    assert ("bikes.clearance.toe" in issues) == (c["toe_clearance"] < 89)
    assert c["heel"] > 0


def test_mitre_errors():
    with pytest.raises(
        MitreError
    ):  # a 38.1 mm aluminium down tube cannot mitre onto a 36 mm EC34 head tube
        BikeFrame(
            **dict(
                CONFIGS["road"],
                tubeset="al_6061",
                seatpost="31.6",
                wheels=False,
                fork=False,
            )
        )
    with pytest.raises(IncompatibleStandard):  # 31.6 post in a 28.6 seat tube
        BikeFrame(**dict(CONFIGS["road"], seatpost="31.6", wheels=False, fork=False))


# --------------------------------------------------------------------------- cut list / BOM


def test_cut_list_mitre_angles(road):
    rows = {r["role"]: r for r in road.cut_list()}
    g = road.geometry
    acute = lambda x: min(
        x, 180 - x
    )  # noqa: E731  (the cut list gives the included acute angle)
    assert rows["top_tube"]["mitre_a"] == pytest.approx(
        acute(g.head_angle + g.top_tube_slope), abs=0.05
    )
    assert rows["top_tube"]["mitre_b"] == pytest.approx(
        acute(g.seat_angle + g.top_tube_slope), abs=0.05
    )
    assert rows["seat_tube"]["mitre_a"] == pytest.approx(90.0)
    dt = road.solved.node("dt_head")
    dt_angle = math.degrees(math.atan2(dt[2], dt[0]))
    assert rows["down_tube"]["mitre_b"] == pytest.approx(
        acute(180 - g.head_angle - dt_angle), abs=0.05
    )
    for r in rows.values():
        assert r["cut_length"] <= r["centreline"] + 1e-6 or r["role"].endswith("_2")
        assert r["mass_kg"] > 0
    assert "top_tube" in road.cut_list_table()


def test_frame_mass_is_plausible(road, hardtail):
    m = road.mass()
    assert 1.6 < m["frame"] < 2.4  # lugged 4130 OS road frames weigh ~1.8-2.2 kg
    assert 0.5 < m["fork"] < 1.0
    assert 2.4 < hardtail.mass()["frame"] < 3.6
    bom = {r["name"]: r for r in road.bom()}
    assert len(road.lugs) == 4 and all(
        k in bom for k in ("lug_head_top", "lug_head_bottom", "lug_seat", "lug_bb")
    )
    assert bom["top_tube"]["mass_kg"] == pytest.approx(
        road.tubes["top_tube"].cut_data()["mass_kg"]
    )


def test_fillet_brazed_beads():
    f = BikeFrame(**dict(CONFIGS["city"], wheels=False, fork=False))
    assert f.construction == "fillet"
    assert len(f.fillets) == 1 + 1 + 3 + 4
    bead = f.fillets[0]
    assert bead.volume == pytest.approx(fillet_section_area(6.0) * bead.saddle_length)
    assert fillet_section_area(6.0) == pytest.approx(36 * (1 - math.pi / 4))
    assert (
        bead.saddle_length > math.pi * 28.6
    )  # the saddle is longer than the tube's circumference


# --------------------------------------------------------------------------- fork


def test_fork_layout_reproduces_offset():
    lay = fork_layout(370, 45, "QR100")
    off = lay.bend_radius * (1 - math.cos(lay.beta)) + lay.tip_length * math.sin(
        lay.beta
    )
    assert off == pytest.approx(45, abs=1e-6)
    assert lay.axle == pytest.approx((45, 0, -math.sqrt(370**2 - 45**2)))
    fork = RigidFork(
        brake="post",
        axle="15x110",
        steerer="1-1/8-1.5",
        fork_length=505,
        offset=44,
        rotor=180,
    )
    assert errors(fork.check()) == []
    p, _ = _world(fork, fork.parts["dropout_left"], "hub_centre")
    assert p == pytest.approx(fork.layout.axle, abs=1e-6)


def test_lugs_are_bored_to_the_tubes(road):
    from cadbuildr.bikes.joints import BRAZE_GAP

    by_name = {lug.junction.name: lug for lug in road.lugs}
    head = by_name["head_top"]
    assert head.junction.radius == pytest.approx(18.0)  # EC34 head tube, 36 mm OD
    assert head.junction.branches[0].od == pytest.approx(28.6)
    bb = by_name["bb"]
    assert not bb.junction.sleeve and len(bb.junction.branches) == 4
    assert BRAZE_GAP == pytest.approx(0.05)
    for lug in road.lugs:
        assert lug.volume > 0
