"""Tubes, mitres and the standard interface parts against published / hand values."""

import math

import numpy as np
import pytest

from cadbuildr.foundation import estimate_part_extents
from cadbuildr.bikes import (
    BB_SHELLS,
    BottomBracketShell,
    BrakeMountBoss,
    ButtedTube,
    ButtingError,
    Cope,
    Dropout,
    FrameTube,
    HeadTube,
    IncompatibleStandard,
    TubeSpec,
    UnknownStandard,
    WheelEnvelope,
    check_fork_fits,
    tube_material,
    tubeset,
)
from cadbuildr.bikes.standards import head_tube_standard, seat_tube_for_post


def _bbox(part):
    """Axis-aligned size of the part from foundation's extent estimate."""
    pts = []
    for box in estimate_part_extents(part).boxes:
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    pts.append(
                        box.center + box.axes.T @ (box.half * np.array([sx, sy, sz]))
                    )
    pts = np.array(pts)
    return list(np.round(pts.max(0) - pts.min(0), 6))


def annulus(D, w):
    return math.pi / 4 * (D**2 - (D - 2 * w) ** 2)


def frustum_annulus(D, w0, w1, L):
    """Volume of a constant-OD tube whose wall goes linearly w0 -> w1 over L."""
    R = D / 2
    r0, r1 = R - w0, R - w1
    return math.pi * L * (R**2 - (r0**2 + r0 * r1 + r1**2) / 3)


# --------------------------------------------------------------------------- tubes


def test_butted_tube_walls_and_volume():
    spec = TubeSpec(28.6, (0.8, 0.5, 0.8), (120.0, 120.0), 25.0)
    L = 560.0
    assert spec.wall_at(60, L) == pytest.approx(0.8)
    assert spec.wall_at(120 + 12.5, L) == pytest.approx(0.65)
    assert spec.wall_at(280, L) == pytest.approx(0.5)
    assert spec.wall_at(L - 10, L) == pytest.approx(0.8)
    centre = L - 2 * (120 + 25)
    hand = (
        2 * annulus(28.6, 0.8) * 120
        + 2 * frustum_annulus(28.6, 0.8, 0.5, 25)
        + annulus(28.6, 0.5) * centre
    )
    assert spec.volume(L) == pytest.approx(hand, rel=1e-9)
    # 4130 at 7.85 g/cm3
    assert spec.mass_kg(L, "4130") == pytest.approx(hand * 7.85e-6, rel=1e-9)
    assert spec.kind == "double-butted" and spec.designation() == "28.6 x 0.8/0.5/0.8"


def test_straight_gauge_titanium_mass():
    ts = tubeset("ti_3al25v")
    dt = ts["down"]
    assert dt.kind == "straight-gauge"
    assert dt.mass_kg(650, ts.material) == pytest.approx(
        annulus(38.1, 0.9) * 650 * 4.48e-6
    )
    assert tube_material("aluminium").density == 2700  # from cadbuildr.stdlib materials


def test_butted_tube_part_is_hollow_with_its_profile():
    t = ButtedTube()
    prof = t.wall_profile
    assert min(r for r, _ in prof) == pytest.approx(14.3 - 0.8)  # butt bore
    assert max(r for r, _ in prof) == pytest.approx(14.3)
    assert any(
        r == pytest.approx(14.3 - 0.5) for r, _ in prof
    )  # thinner centre section
    ext = estimate_part_extents(t)
    assert ext is not None


def test_butting_errors():
    with pytest.raises(ButtingError):
        TubeSpec(28.6, (0.8, 0.5, 0.8), (120.0, 120.0), 25.0).stations(250.0)
    with pytest.raises(ButtingError):
        ButtedTube(butt_wall=0.5, centre_wall=0.8)


def _saddle(rb, rh, theta, phi):
    """Distance from the host axis along the branch to the saddle (intersecting axes)."""
    return (
        math.sqrt(rh**2 - (rb * math.sin(phi)) ** 2)
        - rb * math.cos(phi) * math.cos(theta)
    ) / math.sin(theta)


@pytest.mark.parametrize("theta_deg", [90.0, 73.0, 60.0])
def test_saddle_cut_matches_the_analytic_mitre(theta_deg):
    rb, rh, L = 14.3, 18.0, 300.0
    th = math.radians(theta_deg)
    # host axis through the tube's node B, in the tube's XZ plane at angle theta to it
    cope = Cope(
        (0.0, 0.0, L),
        (math.sin(th), 0.0, math.cos(th)),
        ((-200.0, rh), (200.0, rh)),
        "host",
    )
    tube = FrameTube(TubeSpec(2 * rb, (0.8,) * 3), L, copes={"b": cope})
    pts = tube.cope_points("b")
    for phi_deg, z in pts[::6]:
        # |p - host axis| = rh solved for the distance s back from the node:
        # s^2 sin^2 + 2 r cos(phi) sin cos s + r^2 (1 - cos^2(phi) sin^2) - rh^2 = 0
        expect = _saddle(rb, rh, th, math.radians(phi_deg))
        assert L - z == pytest.approx(expect, abs=0.05)
    row = tube.cut_data()
    assert row["mitre_b"] == pytest.approx(theta_deg, abs=0.05)
    long_pt = max(_saddle(rb, rh, th, p) for p in np.linspace(0, 2 * math.pi, 721))
    assert L - row["cut_length"] == pytest.approx(
        min(_saddle(rb, rh, th, p) for p in np.linspace(0, 2 * math.pi, 721)), abs=0.05
    )
    assert long_pt > L - row["cut_length"]


# --------------------------------------------------------------------------- standards


def test_bb_shell_dimensions():
    bsa = BottomBracketShell("BSA68")
    assert bsa.width == 68 and bsa.bore == pytest.approx(
        34.798 - 1.0825 * 25.4 / 24, abs=1e-3
    )
    assert BB_SHELLS["BSA73"].thread_major == pytest.approx(34.798)
    assert BB_SHELLS["BSA73"].thread[2] is True  # BSA drive side is left-hand
    t47 = BottomBracketShell("T47-68", thread="modelled")
    assert t47.bore == pytest.approx(
        47.0
    )  # modelled thread: bore at the major, ridges added
    assert (
        BottomBracketShell("BB86").bore == 41.0
        and BottomBracketShell("BB86").width == 86.5
    )
    assert BottomBracketShell("BB92").width == 89.5
    pf = BottomBracketShell("PF30-73")
    assert pf.bore == 46.0
    hand = math.pi / 4 * (51.0**2 - 46.0**2) * 73.0
    assert pf.volume == pytest.approx(hand, rel=0.01)  # minus the 0.5 mm chamfers
    with pytest.raises(UnknownStandard):
        BottomBracketShell("BB30-ish")


def test_head_tubes_follow_shis():
    ec = HeadTube("EC34/EC34", 150)
    assert (
        ec.spec.upper_bore == pytest.approx(33.875)
        and 33.80 <= ec.spec.lower_bore <= 33.95
    )
    tap = HeadTube("ZS44/ZS56", 120)
    assert (
        55.90 <= tap.spec.lower_bore <= 55.95 and 43.90 <= tap.spec.upper_bore <= 43.95
    )
    assert tap.outer == [(0.0, 31.0), (120.0, 25.0)]  # conical outside
    assert tap.spec.tapered and not ec.spec.tapered
    assert tap.shis("40") == "ZS44/28.6 | ZS56/40"
    assert 49.55 <= head_tube_standard("ZS44/EC49").lower_bore <= 49.60
    assert check_fork_fits(head_tube_standard("ZS44/ZS56"), "1-1/8-1.5") == "40"
    with pytest.raises(IncompatibleStandard):
        check_fork_fits(head_tube_standard("EC34/EC34"), "1-1/8-1.5")
    assert {i.anchor.name.value for i in tap.interfaces} >= {"steering"}


def test_seat_post_sizes():
    assert seat_tube_for_post("27.2", 28.6) == pytest.approx(27.25)
    assert seat_tube_for_post("31.6", 34.9) == pytest.approx(31.65)
    with pytest.raises(IncompatibleStandard):
        seat_tube_for_post("30.9", 31.8)  # 0.45 mm wall


def test_dropouts():
    ta = Dropout("12x148", "non-drive")
    assert ta.axle_std.spacing == 148 and ta.axle_std.axle == 12
    hub = [i for i in ta.interfaces if i.anchor.name.value == "hub_centre"]
    assert hub and hub[0].spec.spacing == 148
    # the hub centre is half the spacing (+ half the plate) inboard of the plate
    pos = ta.anchor("hub_centre").frame.position
    assert pos[1] == pytest.approx(-(148 + ta.plate) / 2)
    drive = Dropout("12x142", "drive")
    assert any(a.name.value == "hanger" for a in drive.anchors)
    assert not any(
        a.name.value == "hanger" for a in Dropout("Track120", "drive").anchors
    )
    assert Dropout("QR130").axle_std.slot == pytest.approx(10.2)
    assert Dropout("QR100").axle_std.axle == 9.0


def test_brake_mount_spacing():
    for std, spacing in (("flat", 34.0), ("post", 74.0), ("IS", 51.0)):
        rotor = 160
        m = BrakeMountBoss(std, rotor)
        p0, p1 = (np.array(m.anchor(n).frame.position) for n in ("bolt_0", "bolt_1"))
        assert np.linalg.norm(p1 - p0) == pytest.approx(spacing)
    assert BrakeMountBoss("flat", 160).hole == pytest.approx(
        5.5
    )  # M5 clearance, ISO 273 normal
    assert BrakeMountBoss("post", 160).hole == pytest.approx(
        6 - 1.0825 * 1.0, abs=0.01
    )  # M6 minor
    with pytest.raises(IncompatibleStandard):
        BrakeMountBoss("flat", 180)


def test_wheel_envelope_sizes():
    w = WheelEnvelope("622", 28, "QR130")
    assert w.radius == pytest.approx(311 + 28) and w.tyre_name == "28-622"
    assert w.flanges == (38.0, 19.0)
    mtb = WheelEnvelope("584", 58, "15x110", 180)
    assert mtb.radius == pytest.approx(292 + 58)
    assert mtb.rotor_plane == pytest.approx(55 - 15 - 0.9)
    assert _bbox(WheelEnvelope("559", 53, "QR135"))[0] == pytest.approx(
        2 * (279.5 + 53)
    )
    assert sorted(_bbox(HeadTube("ZS44/ZS56", 120)))[::2] == pytest.approx(
        [62.0, 120.0]
    )
    assert sorted(_bbox(BottomBracketShell("BSA73"))) == pytest.approx(
        [40.0, 40.0, 73.0]
    )


def _helices(shell):
    """Thread ops expand to Sweeps along a Helix3D path."""
    return [op.path for op in shell.operations if type(op).__name__ == "Sweep"]


def test_modelled_bsa_thread_is_left_hand_on_the_drive_side():
    shell = BottomBracketShell("BSA68", thread="modelled", thread_length=17)
    helices = _helices(shell)
    assert len(helices) == 2
    assert all(h.pitch.value == pytest.approx(25.4 / 24, abs=1e-4) for h in helices)
    # ridge root on the 34.80 mm major diameter, crest 5/8 H inward
    H = (25.4 / 24) * math.sqrt(3) / 2
    assert helices[0].radius.value == pytest.approx(34.798 / 2 + H / 4, abs=1e-3)
    # drive side = +Z half of the shell: the BSA drive cup is left-hand (reverse) thread
    drive = max(helices, key=lambda h: h.center.z.value)
    other = min(helices, key=lambda h: h.center.z.value)
    assert drive.lefthand.value is True and other.lefthand.value is False
    assert not any(
        h.lefthand.value
        for h in _helices(BottomBracketShell("T47-68", thread="modelled"))
    )
    assert (
        _helices(BottomBracketShell("BSA68")) == []
    )  # cosmetic: bore at the minor diameter


def test_head_tube_masses_are_realistic():
    # machined steel head tubes weigh ~100-350 g (estimated; walls 1.0-1.6 mm + cup seats)
    for key, lo, hi in (("EC34/EC34", 0.08, 0.16), ("ZS44/ZS56", 0.25, 0.42)):
        assert lo < HeadTube(key, 120).__bom__()["mass_kg"] < hi
