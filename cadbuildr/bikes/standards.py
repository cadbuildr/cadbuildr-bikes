"""Bicycle interface standards as data: BB shells, head tubes (SHIS), axles
and dropouts, seat posts, disc-brake mounts and wheel sizes (ETRTO).

Every row says where its numbers come from; values marked *Estimated* are
typical framebuilding practice, not a published standard, and are listed
in the module docstrings and the README. All dimensions in mm.

Sources
-------
* **BB shells** — Park Tool, "Bottom Bracket Standards and Terminology"
  (parktool.com/blog/repair-help/bottom-bracket-standards-and-terminology):
  BSA = 1.37" x 24 TPI (~34.8 mm), shell ID ~33.7, drive side left-hand;
  T47 = M47 x 1.0, shell ID ~46; BB86 / BB92 = 41 mm bore (PF41 family),
  name = nominal shell width; PF30 = ~46 mm bore (PF46), 68-73 wide.
  Sheldon Brown, "Bottom Bracket Dimensions" (sheldonbrown.com/bbsize.html):
  BSA shells 68 (road) / 73 mm (MTB), 1.370" x 24 tpi. Shimano press-fit
  shell widths 86.5 (road, "BB86") and 89.5 / 92 (MTB, "BB92") —
  Shimano dealer manual SM-BB71/BB72 (si.shimano.com). The BSC thread is a
  60 degree form: internal minor = major - 1.0825 P (ISO 68-1 basic form).
* **Head tubes** — SHIS (Standardized Headset Identification System,
  2010, Cane Creek / Chris King / FSA et al.); bore tables from Park Tool
  "Standardized Headset Identification System": EC34 bore 33.80-33.95,
  EC44 43.90-43.95, EC49 49.55-49.60, ZS44 43.90-43.95, ZS56
  55.90-55.95; steerer code 28.6 (1-1/8"), 38.1 (1-1/2"); crown race
  code 30 (1-1/8", seat 30.1) and 40 (1-1/2", seat 39.8, race ID 39.7).
* **Axles** — QR rear 10 mm (3/8") axle in 130 (road) / 135 (MTB) mm
  spacing, front 9 mm in 100: Sheldon Brown, "Frame and Hub Spacing"
  (sheldonbrown.com/frame-spacing.html). Thru axles 12 x 142, 12 x 148
  (Boost), 12 x 100, 15 x 110 (Boost front); drive-side threads M12 x 1.0
  (Syntace X-12), M12 x 1.5 (Shimano E-THRU), M12 x 1.75 (SRAM Maxle):
  Shimano disc brake standards C-076 (hub O.L.D. 100 / 110, axle 9 / 12 /
  15 / 20), bike-components.de "Hubs & axles: dimensions" (2021).
* **Disc-brake mounts** — SRAM "Disc Brake Caliper Mounting Specifications"
  GEN.0000000005232 Rev V (2025): frame flat mount 34 mm bolt spacing,
  fork flat mount 70 mm, post mount 74 mm, IS 51 mm; flat mount rear
  dimension B (bottom slot to axle) 36.5 mm for 140 mm rotors and 45 mm
  for 160 mm rotors direct; flat-mount bolt engagement 5-7 mm, post-mount
  9-13 mm. Shimano "Disc Brake Standards" (2017/2019) C-080: flat-mount
  rear thickness 10-35 mm with 23.2-48.2 mm bolts (bolt = boss + 13.2),
  M5 fixing bolts; post mount M6, 74.2 +/- 0.1 between bolt centres. ISO
  4210-2:2023 clause 4.6 (brakes) gives the test loads, not these
  dimensions.
* **Wheels** — ETRTO / ISO 5775-1 bead seat diameters: 622 (700C / 29"),
  584 (650B / 27.5"), 559 (26"); a tyre ``w``-mm wide is named
  ``w-BSD`` (e.g. 28-622).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Optional, Tuple

from .errors import IncompatibleStandard, UnknownStandard

__all__ = [
    "BB_SHELLS",
    "BRAKE_MOUNTS",
    "CROWN_RACES",
    "FRONT_AXLES",
    "HEAD_TUBES",
    "REAR_AXLES",
    "SEATPOSTS",
    "WHEEL_SIZES",
    "AxleStandard",
    "BBShellStandard",
    "BrakeMountStandard",
    "HeadTubeStandard",
    "bb_shell",
    "brake_mount",
    "check_fork_fits",
    "front_axle",
    "head_tube_standard",
    "lookup",
    "rear_axle",
    "seat_tube_for_post",
    "tyre_outer_radius",
]

INCH = 25.4


def lookup(table: Dict[str, object], key: str, kind: str):
    if key not in table:
        raise UnknownStandard(kind, key, table)
    return table[key]


# --------------------------------------------------------------------------- #
# Bottom-bracket shells
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class BBShellStandard:
    """One BB shell standard.

    ``bore``: modelled shell bore (threaded: internal thread minor diameter;
    press-fit: the bearing / cup bore). ``thread``: (major, pitch, drive-side
    left-hand?) or None for press-fit. ``od``: shell outside diameter
    (*Estimated*, typical machined steel / Ti shells; aluminium press-fit
    shells are thicker).
    """

    key: str
    family: str  # "threaded" / "press-fit"
    width: float
    bore: float
    od: float
    thread: Optional[Tuple[float, float, bool]] = None
    thread_name: str = ""
    source: str = ""

    @property
    def thread_major(self) -> Optional[float]:
        return None if self.thread is None else self.thread[0]

    @property
    def thread_pitch(self) -> Optional[float]:
        return None if self.thread is None else self.thread[1]


_BSA_MAJOR = round(1.370 * INCH, 3)  # 34.798
_BSA_PITCH = round(INCH / 24, 4)  # 1.0583
_BSA_MINOR = round(_BSA_MAJOR - 1.0825 * _BSA_PITCH, 3)  # 33.652
_T47_MINOR = round(47.0 - 1.0825 * 1.0, 3)  # 45.918

BB_SHELLS: Dict[str, BBShellStandard] = {
    "BSA68": BBShellStandard(
        "BSA68",
        "threaded",
        68.0,
        _BSA_MINOR,
        40.0,
        (_BSA_MAJOR, _BSA_PITCH, True),
        '1.370" x 24 TPI (BSC), drive side LH',
        "Park Tool; Sheldon Brown bbsize",
    ),
    "BSA73": BBShellStandard(
        "BSA73",
        "threaded",
        73.0,
        _BSA_MINOR,
        40.0,
        (_BSA_MAJOR, _BSA_PITCH, True),
        '1.370" x 24 TPI (BSC), drive side LH',
        "Park Tool; Sheldon Brown bbsize",
    ),
    "T47-68": BBShellStandard(
        "T47-68",
        "threaded",
        68.0,
        _T47_MINOR,
        52.0,
        (47.0, 1.0, False),
        "M47 x 1.0, both sides RH",
        "Park Tool (T47, ID ~46)",
    ),
    "T47-86": BBShellStandard(
        "T47-86",
        "threaded",
        85.5,
        _T47_MINOR,
        52.0,
        (47.0, 1.0, False),
        "M47 x 1.0, both sides RH",
        "Park Tool (T47, ID ~46); Chris King T47 85.5 internal",
    ),
    "BB86": BBShellStandard(
        "BB86",
        "press-fit",
        86.5,
        41.0,
        46.0,
        None,
        "",
        "Park Tool (PF41); Shimano SM-BB71",
    ),
    "BB92": BBShellStandard(
        "BB92",
        "press-fit",
        89.5,
        41.0,
        46.0,
        None,
        "",
        "Park Tool (PF41); Shimano SM-BB71-41",
    ),
    "PF30-68": BBShellStandard(
        "PF30-68",
        "press-fit",
        68.0,
        46.0,
        51.0,
        None,
        "",
        "Park Tool (PF46, PF30 68-73 wide)",
    ),
    "PF30-73": BBShellStandard(
        "PF30-73",
        "press-fit",
        73.0,
        46.0,
        51.0,
        None,
        "",
        "Park Tool (PF46, PF30 68-73 wide)",
    ),
}


def bb_shell(key: str) -> BBShellStandard:
    return lookup(BB_SHELLS, key, "BB shell")  # type: ignore[return-value]


# --------------------------------------------------------------------------- #
# Head tubes (SHIS)
# --------------------------------------------------------------------------- #

# SHIS bore codes -> (bore modelled = mid of the published range, cup/bearing seat depth)
# depth: Estimated (press depth of an EC cup / ZS cup shoulder).
_BORES: Dict[str, Tuple[float, float]] = {
    "EC34": (33.875, 10.0),
    "EC44": (43.925, 10.0),
    "EC49": (49.575, 10.0),
    "ZS44": (43.925, 12.0),
    "ZS56": (55.925, 13.0),
}

# lower-cup code -> crown-race codes it takes (SHIS lower assemblies EC34/30,
# ZS44/30, EC44/30 + EC44/40, EC49/40, ZS56/40 (+ /30 with a reducer race)).
LOWER_CUPS: Dict[str, Tuple[str, ...]] = {
    "EC34": ("30",),
    "ZS44": ("30",),
    "EC44": ("30", "40"),
    "EC49": ("40",),
    "ZS56": ("40", "30"),
}

# stack heights of the headset cups (upper incl. top cover, lower incl. race):
# Estimated, typical Cane Creek 40-series / FSA Orbit values.
_STACK = {
    "EC34": (13.0, 11.5),
    "EC44": (13.0, 12.5),
    "EC49": (13.0, 11.0),
    "ZS44": (8.0, 1.5),
    "ZS56": (8.0, 1.5),
}

CROWN_RACES: Dict[str, Dict[str, float]] = {
    "30": {"seat": 30.1, "race_id": 30.0, "steerer_lower": 28.6},  # SHIS table 5
    "40": {"seat": 39.8, "race_id": 39.7, "steerer_lower": 38.1},
}


@dataclass(frozen=True)
class HeadTubeStandard:
    """A head tube: SHIS upper / lower bore codes and the tube it is made of.

    ``od_top`` / ``od_bottom``: outside diameter at each end (tapered head
    tubes are conical) — *Estimated* typical steel / Ti head tube stock
    (36 mm for EC34, 50 mm for 44 mm head tubes, 55 mm at an EC49 lower,
    62 mm at a ZS56 lower). ``inner``: mid-section bore (*Estimated*; a ZS
    head tube steps down to it to make the bearing shoulder).
    """

    key: str
    upper: str
    lower: str
    od_top: float
    od_bottom: float
    inner: float
    steerer: str  # "1-1/8" / "1-1/8-1.5"
    source: str = "SHIS via Park Tool"

    @property
    def upper_bore(self) -> float:
        return _BORES[self.upper][0]

    @property
    def lower_bore(self) -> float:
        return _BORES[self.lower][0]

    @property
    def upper_depth(self) -> float:
        return _BORES[self.upper][1]

    @property
    def lower_depth(self) -> float:
        return _BORES[self.lower][1]

    @property
    def upper_stack(self) -> float:
        return _STACK[self.upper][0]

    @property
    def lower_stack(self) -> float:
        return _STACK[self.lower][1]

    @property
    def crown_races(self) -> Tuple[str, ...]:
        return LOWER_CUPS[self.lower]

    @property
    def tapered(self) -> bool:
        return "40" in self.crown_races and self.steerer != "1-1/8"

    def shis(self, crown_race: str) -> str:
        """SHIS code of the headset this head tube takes, e.g. ``ZS44/28.6 | ZS56/40``."""
        return f"{self.upper}/28.6 | {self.lower}/{crown_race}"


HEAD_TUBES: Dict[str, HeadTubeStandard] = {
    "EC34/EC34": HeadTubeStandard(
        "EC34/EC34", "EC34", "EC34", 36.0, 36.0, 33.875, "1-1/8"
    ),
    "ZS44/ZS44": HeadTubeStandard(
        "ZS44/ZS44", "ZS44", "ZS44", 50.0, 50.0, 41.0, "1-1/8"
    ),
    "ZS44/EC44": HeadTubeStandard(
        "ZS44/EC44", "ZS44", "EC44", 50.0, 50.0, 41.0, "1-1/8-1.5"
    ),
    "ZS44/EC49": HeadTubeStandard(
        "ZS44/EC49", "ZS44", "EC49", 50.0, 55.0, 41.0, "1-1/8-1.5"
    ),
    "ZS44/ZS56": HeadTubeStandard(
        "ZS44/ZS56", "ZS44", "ZS56", 50.0, 62.0, 41.0, "1-1/8-1.5"
    ),
}


def head_tube_standard(key: str) -> HeadTubeStandard:
    return lookup(HEAD_TUBES, key, "head tube")  # type: ignore[return-value]


def check_fork_fits(head_tube: HeadTubeStandard, steerer: str) -> str:
    """The crown race code a fork with ``steerer`` ("1-1/8" or "1-1/8-1.5")
    uses in ``head_tube``; ``IncompatibleStandard`` when it does not fit."""
    race = "30" if steerer == "1-1/8" else "40"
    if steerer not in ("1-1/8", "1-1/8-1.5"):
        raise UnknownStandard("steerer", steerer, ("1-1/8", "1-1/8-1.5"))
    if race not in head_tube.crown_races:
        raise IncompatibleStandard(
            f'a {steerer}" steerer needs a {race} crown race, but the {head_tube.lower} '
            f"lower cup of a {head_tube.key} head tube takes {'/'.join(head_tube.crown_races)}; "
            "use a tapered head tube (ZS44/ZS56, ZS44/EC49, ZS44/EC44) or a straight fork"
        )
    return race


# --------------------------------------------------------------------------- #
# Axles / dropouts
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class AxleStandard:
    """An axle standard. ``spacing``: O.L.D. = inside distance between the
    dropout faces. ``axle``: axle diameter; ``slot``: open-slot width for QR /
    track ends (None for a thru-axle bore); ``thread``: drive-side thread of a
    thru axle. ``plate``: dropout thickness (*Estimated*). ``flanges``:
    hub flange (left, right) distance from the hub centre and flange
    diameters (*Estimated*, typical hubs). ``rotor_face``: disc rotor
    mounting face, mm inboard of the left locknut face (*Estimated*)."""

    key: str
    kind: str  # "qr" / "thru" / "track"
    spacing: float
    axle: float
    slot: Optional[float]
    thread: Optional[str]
    plate: float
    flanges: Tuple[
        float, float, float, float
    ]  # left, right offset; left, right diameter
    rotor_face: float = 15.0
    source: str = ""


REAR_AXLES: Dict[str, AxleStandard] = {
    "QR130": AxleStandard(
        "QR130",
        "qr",
        130.0,
        10.0,
        10.2,
        None,
        6.0,
        (38.0, 19.0, 45.0, 45.0),
        source="Sheldon Brown frame-spacing (road 130, 10 mm axle)",
    ),
    "QR135": AxleStandard(
        "QR135",
        "qr",
        135.0,
        10.0,
        10.2,
        None,
        6.0,
        (33.0, 21.0, 58.0, 58.0),
        source="Sheldon Brown frame-spacing (MTB / disc 135)",
    ),
    "12x142": AxleStandard(
        "12x142",
        "thru",
        142.0,
        12.0,
        None,
        "M12x1.5",
        10.0,
        (34.5, 22.0, 58.0, 58.0),
        source="12x142 thru axle; Shimano E-THRU M12x1.5",
    ),
    "12x148": AxleStandard(
        "12x148",
        "thru",
        148.0,
        12.0,
        None,
        "M12x1.5",
        10.0,
        (37.5, 25.0, 58.0, 58.0),
        source="Boost 148: flanges 3 mm wider per side than 142 (SRAM Boost)",
    ),
    "Track120": AxleStandard(
        "Track120",
        "track",
        120.0,
        9.5,
        10.0,
        None,
        6.0,
        (35.0, 26.0, 45.0, 45.0),
        source='Sheldon Brown frame-spacing (track 120, 3/8" axle)',
    ),
}

FRONT_AXLES: Dict[str, AxleStandard] = {
    "QR100": AxleStandard(
        "QR100",
        "qr",
        100.0,
        9.0,
        9.2,
        None,
        5.0,
        (35.0, 35.0, 40.0, 40.0),
        source="Shimano C-076 (QR 9 mm, O.L.D. 100)",
    ),
    "12x100": AxleStandard(
        "12x100",
        "thru",
        100.0,
        12.0,
        None,
        "M12x1.5",
        8.0,
        (32.0, 35.0, 45.0, 40.0),
        source="Shimano C-076 (12 mm E-THRU, O.L.D. 100)",
    ),
    "15x110": AxleStandard(
        "15x110",
        "thru",
        110.0,
        15.0,
        None,
        "M15x1.5",
        9.0,
        (30.0, 40.0, 50.0, 44.0),
        source="Shimano C-076 (15 mm E-THRU, O.L.D. 110, Boost)",
    ),
}


def rear_axle(key: str) -> AxleStandard:
    return lookup(REAR_AXLES, key, "rear axle")  # type: ignore[return-value]


def front_axle(key: str) -> AxleStandard:
    return lookup(FRONT_AXLES, key, "front axle")  # type: ignore[return-value]


# --------------------------------------------------------------------------- #
# Seat posts
# --------------------------------------------------------------------------- #

# post diameter -> (seat tube OD it is usually paired with, seat clamp size)
# Pairings: 27.2 in a 28.6 OD tube (0.7 mm top wall, steel / Ti), 30.9 and
# 31.6 in 34.9 OD tubes (MTB, droppers). Clamp sizes 28.6 / 34.9 — Park
# Tool "Seat Post Sizing" (Estimated pairing, the post sizes are standard).
SEATPOSTS: Dict[str, Tuple[float, float, float]] = {
    "27.2": (27.2, 28.6, 28.6),
    "30.9": (30.9, 34.9, 34.9),
    "31.6": (31.6, 34.9, 34.9),
}
MIN_SEAT_TUBE_WALL = 0.6  # Estimated: thinnest reamed seat-tube top wall


def seat_tube_for_post(post: str, seat_tube_od: float) -> float:
    """Seat-tube top bore for ``post`` (post + 0.05 mm reamed clearance,
    Estimated). ``IncompatibleStandard`` when the seat tube is too small or
    the wall would be thinner than 0.6 mm."""
    d = lookup(SEATPOSTS, post, "seat post")[0]  # type: ignore[index]
    bore = d + 0.05
    wall = (seat_tube_od - bore) / 2.0
    if wall < MIN_SEAT_TUBE_WALL - 1e-9:
        raise IncompatibleStandard(
            f"a {post} mm seat post needs a seat tube of at least "
            f"{bore + 2 * MIN_SEAT_TUBE_WALL:.1f} mm OD (0.6 mm wall); this one is "
            f"{seat_tube_od:g} mm — use a {lookup(SEATPOSTS, post, 'seat post')[1]:g} mm seat tube"  # type: ignore[index]
        )
    return bore


# --------------------------------------------------------------------------- #
# Disc-brake mounts
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class BrakeMountStandard:
    """``spacing``: between the two bolt centres; ``thread``: frame thread
    (flat mount frames take clearance holes for M5 bolts from below);
    ``axle_offset``: rotor size -> (along, normal) position of the mount's
    first bolt from the axle (*Estimated* except the flat-mount dimension
    B from SRAM: 36.5 mm for 140, 45 mm for 160)."""

    key: str
    spacing: float
    bolt: str
    tapped: bool
    rotors: Tuple[int, ...]
    axle_offset: Dict[int, Tuple[float, float]] = field(default_factory=dict)
    boss_thickness: float = 10.0
    source: str = ""


BRAKE_MOUNTS: Dict[str, BrakeMountStandard] = {
    "flat": BrakeMountStandard(
        "flat",
        34.0,
        "M5",
        False,
        (140, 160),
        {140: (36.5, 8.0), 160: (45.0, 8.0)},
        10.0,
        "SRAM GEN.0000000005232 Rev V (34 mm, dim. B); Shimano C-080 (M5, 10-35 mm boss)",
    ),
    "post": BrakeMountStandard(
        "post",
        74.0,
        "M6",
        True,
        (140, 160, 180),
        {140: (35.0, 52.0), 160: (45.0, 60.0), 180: (55.0, 68.0)},
        14.0,
        "SRAM GEN.0000000005232 Rev V (74 mm); Shimano C-074 (74.2 +/- 0.1, M6)",
    ),
    "IS": BrakeMountStandard(
        "IS",
        51.0,
        "M6",
        True,
        (160,),
        {160: (40.0, 50.0)},
        12.0,
        "SRAM GEN.0000000005232 Rev V (IS 51 mm)",
    ),
}


def brake_mount(key: str) -> BrakeMountStandard:
    return lookup(BRAKE_MOUNTS, key, "brake mount")  # type: ignore[return-value]


# --------------------------------------------------------------------------- #
# Wheels (ETRTO / ISO 5775)
# --------------------------------------------------------------------------- #

WHEEL_SIZES: Dict[str, int] = {"622": 622, "584": 584, "559": 559}
WHEEL_NAMES = {622: '700C / 29"', 584: '650B / 27.5"', 559: '26"'}


def tyre_outer_radius(bsd: float, width: float, aspect: float = 1.0) -> float:
    """Outer radius of a ``width``-BSD tyre: BSD / 2 + section height, with
    the height taken as ``aspect`` x width (Estimated: ~1.0 for a tyre on a
    rim of ~0.6 x its width; ETRTO gives only the width and the BSD)."""
    return float(bsd) / 2.0 + aspect * float(width)
