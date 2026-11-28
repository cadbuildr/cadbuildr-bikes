"""Rigid steel fork: steerer, crown, raked blades and fork ends.

Fork coordinates: origin at the crown-race seat, +Z up the steering axis,
+X forward (the offset direction, perpendicular to the steering axis), +Y
to the left. The axle sits at ``(offset, 0, -sqrt(A^2 - offset^2))`` for an
axle-to-crown ``A`` (measured crown-race seat to axle, straight).

Blades run parallel to the steering axis from the crown sockets, then bend
forward on a radius ``bend_radius`` through the angle beta that gives the
offset, and finish with a straight tip of ``tip_length`` into the dropout:
``offset = Rb (1 - cos beta) + Lt sin beta`` (solved by bisection). Blade
section: 28 mm round tapering to 14 mm (``tubes._FORK_STEEL``; real road
blades are oval 28 x 19 at the crown — *simplification*: round, an oval
needs a lofted section). Estimated: 24 mm crown height, 1.6 mm crown wall
around the sockets, 250 mm bend radius, 40 mm tip, steerer = head tube +
headset stacks + 30 mm spacers + 40 mm stem.

The crown race seat is turned on the crown top to the SHIS race code (30:
30.1 mm 1-1/8"; 40: 39.8 mm 1.5"). ``CrownRace(race, steerer)`` on
``crown_race`` mates a head tube's ``SteeringSeat`` (revolute).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import numpy as np

from cadbuildr.foundation import (
    Assembly,
    BoolParameter,
    Part,
    RigidJoint,
    StringParameter,
    make_anchor,
)
from cadbuildr.foundation.library import Num, OneOf, assembly

from . import _geom as G
from .errors import GeometryError, UnknownStandard
from .interfaces import CrownRace
from .materials import tube_material
from .parts.brakes import BrakeMountBoss
from .parts.dropouts import Dropout
from .standards import CROWN_RACES, FRONT_AXLES, front_axle
from .tubes import FrameTube, TubeSpec, TUBESETS

__all__ = [
    "ForkBlade",
    "ForkCrown",
    "ForkLayout",
    "RigidFork",
    "add_fork",
    "fork_layout",
]

STEERERS = {
    "1-1/8": TubeSpec(28.6, (2.0, 1.6, 1.6), (60.0, 0.0), 30.0, name="1-1/8 steerer"),
    "1-1/8-1.5": TubeSpec(
        38.1,
        (2.0, 1.6, 1.6),
        (60.0, 0.0),
        30.0,
        28.6,
        (40.0, 110.0),
        "tapered 1-1/8-1.5 steerer",
    ),
}
GAP = 0.05
TIP_SETBACK = 18.0  # blade end to axle centre, Estimated


@dataclass
class ForkLayout:
    fork_length: float
    offset: float
    along: float
    crown_height: float
    blade_y: float
    beta: float  # rad
    bend_radius: float
    tip_length: float
    straight: float  # blade straight length (from the socket top)
    socket_top: float  # z of the blade start (inside the crown)
    axle: Tuple[float, float, float]
    tip_dir: Tuple[float, float, float]

    @property
    def bend_start(self) -> Tuple[float, float, float]:
        return (0.0, 0.0, self.socket_top - self.straight)


def fork_layout(
    fork_length: float = 370.0,
    offset: float = 45.0,
    axle: str = "QR100",
    crown_height: float = 24.0,
    bend_radius: float = 250.0,
    tip_length: float = 40.0,
) -> ForkLayout:
    """Solve the blade bend angle for ``offset`` (see the module docstring)."""
    if offset >= fork_length:
        raise GeometryError(
            f"fork offset {offset} must be shorter than the fork {fork_length}"
        )
    std = front_axle(axle)
    along = math.sqrt(fork_length**2 - offset**2)

    def off(b: float) -> float:
        return bend_radius * (1 - math.cos(b)) + tip_length * math.sin(b)

    if off(math.radians(60)) < offset:
        raise GeometryError(
            f"offset {offset} mm needs more than a 60 deg blade bend; raise bend_radius"
        )
    lo, hi = 0.0, math.radians(60)
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if off(mid) < offset else (lo, mid)
    beta = 0.5 * (lo + hi)
    socket_top = -0.25 * crown_height
    drop = bend_radius * math.sin(beta) + tip_length * math.cos(beta)
    straight = along + socket_top - drop
    if straight < 50.0:
        raise GeometryError(
            f"fork_length {fork_length} is too short for a {crown_height} mm crown and the blade bend"
        )
    return ForkLayout(
        fork_length,
        offset,
        along,
        crown_height,
        std.spacing / 2.0 + std.plate / 2.0,
        beta,
        bend_radius,
        tip_length,
        straight,
        socket_top,
        (offset, 0.0, -along),
        (math.sin(beta), 0.0, -math.cos(beta)),
    )


class ForkCrown(Part):
    """Fork crown (fork coordinates): a stadium block with the steerer bore,
    two blind blade sockets and the crown-race seat on top."""

    def __init__(
        self,
        lay: ForkLayout,
        steerer: str = "1-1/8",
        blade_od: float = 28.0,
        material: str = "4130",
    ):
        super().__init__()
        self.name = StringParameter(value="fork_crown")
        race = "30" if steerer == "1-1/8" else "40"
        seat = CROWN_RACES[race]["seat"]
        st_od = STEERERS[steerer].od
        Hc = lay.crown_height
        rb = blade_od / 2.0 + GAP
        r = rb + 1.6
        yb = lay.blade_y
        pts = G.arc_points(0.0, yb, r, 0, 180, 12) + G.arc_points(
            0.0, -yb, r, 180, 360, 12
        )
        # stadium in the fork's X-Y plane, extruded down from z = -3 (seat ring above)
        G.extrude_polygon(
            self,
            (0, 0, -3.0),
            (0, 0, -1),
            (1, 0, 0),
            [(x, -y) for x, y in pts],
            0.0,
            Hc - 3.0,
        )
        G.lathe(
            self,
            (0, 0, 0),
            (0, 0, 1),
            [
                (st_od / 2 + GAP, -3.5),
                (seat / 2, -3.5),
                (seat / 2, 0.0),
                (st_od / 2 + GAP, 0.0),
            ],
            radial=(1, 0, 0),
        )
        G.extrude_circle(
            self, (0, 0, -Hc - 1), (0, 0, 1), st_od / 2 + GAP, 0.0, Hc + 2, cut=True
        )
        for y in (yb, -yb):
            G.extrude_circle(
                self,
                (0, y, -Hc - 1),
                (0, 0, 1),
                rb,
                0.0,
                Hc + 1 + lay.socket_top,
                cut=True,
            )
        self.material_key = material
        self.volume = (
            G.poly_area(pts) * (Hc - 3.0)
            - math.pi * ((st_od / 2) ** 2 + 2 * rb**2 * 0.75) * Hc
        )
        self.add_anchor(make_anchor("fork_origin", (0, 0, 0)))
        a = self.add_anchor(make_anchor("crown_race", (0, 0, 0)))
        self.add_interface(CrownRace(race=race, steerer=steerer), a)
        self.paint(tube_material(material).color)


class ForkBlade(Part):
    """One raked fork blade (fork coordinates): tapered straight section, a
    bend of ``bend_radius`` through beta, straight tip — hollow throughout."""

    def __init__(
        self,
        lay: ForkLayout,
        side: int = 1,
        spec: Optional[TubeSpec] = None,
        material: str = "4130",
    ):
        super().__init__()
        self.name = StringParameter(
            value=f"fork_blade_{'left' if side > 0 else 'right'}"
        )
        spec = spec or TUBESETS["steel_oversize"]["fork_blade"]
        y = side * lay.blade_y
        z0 = lay.socket_top
        L = lay.straight
        prof = spec.profile(L, 0.0)
        G.lathe(self, (0, y, z0), (0, 0, -1), prof, radial=(1, 0, 0))
        ro = spec.od_at(L, L) / 2.0
        ri = ro - spec.wall_at(L, L)
        zb = z0 - L
        Rb, beta = lay.bend_radius, lay.beta
        # bend: annulus swept about the axis through (Rb, y, zb) along -Y
        circ = lambda r: [
            (
                Rb + r * math.cos(2 * math.pi * i / 32),
                r * math.sin(2 * math.pi * i / 32),
            )
            for i in range(32)
        ]  # noqa: E731
        G.lathe(
            self,
            (Rb, y, zb),
            (0, -1, 0),
            circ(ro),
            radial=(-1, 0, 0),
            angle=math.degrees(beta),
        )
        G.lathe(
            self,
            (Rb, y, zb),
            (0, -1, 0),
            circ(ri),
            radial=(-1, 0, 0),
            angle=math.degrees(beta) + 0.5,
            cut=True,
        )
        start = np.array([Rb - Rb * math.cos(beta), y, zb - Rb * math.sin(beta)])
        tip = np.asarray(lay.tip_dir)
        tip_len = lay.tip_length - TIP_SETBACK  # the blade stops inside the dropout tab
        G.lathe(self, start, tip, [(ri, 0.0), (ro, 0.0), (ro, tip_len), (ri, tip_len)])
        self.material_key = material
        self.volume = spec.volume(L) + math.pi * (ro**2 - ri**2) * (Rb * beta + tip_len)
        self.add_anchor(make_anchor("fork_origin", (0, 0, 0)))
        self.add_anchor(
            make_anchor(
                "tip",
                tuple(float(v) for v in start + tip * tip_len),
                z_axis=tuple(float(v) for v in tip),
            )
        )
        self.paint(tube_material(material).color)

    def __bom__(self) -> dict:
        m = tube_material(self.material_key)
        return {
            "procurement": "make",
            "material": m.name,
            "mass_kg": round(m.mass_kg(self.volume), 4),
            "volume_mm3": round(self.volume),
            "mass_source": "computed",
            "extra": {"role": "fork blade"},
        }


def _stack_anchor(part: Part, name: str, pos, z=(0, 0, 1), x=None) -> None:
    part.add_anchor(
        make_anchor(
            name,
            tuple(float(v) for v in pos),
            z_axis=tuple(float(v) for v in z),
            x_axis=tuple(float(v) for v in x) if x is not None else None,
        )
    )


def add_fork(
    asm: Assembly,
    lay: ForkLayout,
    steerer: str = "1-1/8",
    steerer_length: float = 250.0,
    axle: str = "QR100",
    brake: str = "none",
    rotor: int = 160,
    material: str = "4130",
    crown_parent: Optional[object] = None,
) -> Dict[str, Part]:
    """Build the fork parts into ``asm``: the crown is grounded at the fork
    origin, or ``connect``-ed to ``crown_parent`` (a head tube's
    ``SteeringSeat`` interface) when given; every other part is rigidly
    jointed to the crown by its ``fork_origin`` anchor."""
    if steerer not in STEERERS:
        raise UnknownStandard("steerer", steerer, STEERERS)
    crown = ForkCrown(lay, steerer, 28.0, material)
    if crown_parent is None:
        asm.ground(crown.anchor("fork_origin"), at=[0.0, 0.0, 0.0])
    else:
        asm.connect(crown.interface("crown_race"), crown_parent)
    parts: Dict[str, Part] = {"crown": crown}
    st = FrameTube(
        STEERERS[steerer],
        steerer_length,
        z0=-lay.crown_height,
        role="steerer",
        material=material,
    )
    _stack_anchor(st, "fork_origin", (0, 0, 0))
    parts["steerer"] = st
    for side, name in ((1, "blade_left"), (-1, "blade_right")):
        parts[name] = ForkBlade(lay, side, material=material)
    tip_angle = math.degrees(math.atan2(-lay.tip_dir[2], -lay.tip_dir[0]))
    slot = math.degrees(math.atan2(lay.tip_dir[2], lay.tip_dir[0]))
    for side, name, label in (
        (1, "dropout_left", "non-drive"),
        (-1, "dropout_right", "drive"),
    ):
        d = Dropout(
            axle=axle,
            side=label,
            chainstay_angle=tip_angle,
            seatstay_angle=tip_angle,
            tab_length=30.0,
            material=material,
            stay_radii=(7.0, 7.0),
            slot_angle=slot,
        )
        # dropout local = fork axes translated to the axle (plate centred on the blade)
        ax = np.array(lay.axle) + np.array([0.0, side * lay.blade_y, 0.0])
        _stack_anchor(d, "fork_origin", -ax)
        parts[name] = d
    if brake in ("post", "flat", "IS"):
        boss = BrakeMountBoss(standard=brake, rotor=rotor, material=material)
        # caliper behind the left blade, perpendicular to the steering axis at the
        # rotor edge, bolts parallel to the steering axis (Estimated placement)
        back = np.array([-1.0, 0.0, 0.0])
        tip = np.array([0.0, 0.0, -1.0])
        rr = rotor / 2.0 + 10.0
        mid = np.array(lay.axle) + back * rr + np.array([0.0, lay.blade_y, 0.0])
        spacing = {"post": 74.0, "flat": 34.0, "IS": 51.0}[brake]
        first = mid - (-tip) * spacing / 2.0
        b = G.basis(-back, -tip)  # posts face the rotor centre
        # the boss's local origin (bolt_0) must land at ``first``: fork_origin in its coords
        rel = b @ (np.zeros(3) - first)
        _stack_anchor(
            boss,
            "fork_origin",
            rel,
            z=b @ np.array([0, 0, 1.0]),
            x=b @ np.array([1.0, 0, 0]),
        )
        parts["brake_mount"] = boss
    for key, p in parts.items():
        if key == "crown":
            continue
        asm.add_joint(
            RigidJoint(
                parent_anchor=crown.anchor("fork_origin"),
                child_anchor=p.anchor("fork_origin"),
                flip=BoolParameter(value=False),
            )
        )
    return parts


@assembly(
    category="Bikes/Forks",
    name="Rigid steel fork",
    configurations={
        "Road 370 / 45, QR100": dict(
            fork_length=370, offset=45, steerer="1-1/8", axle="QR100", brake="none"
        ),
        "Gravel 395 / 50, 12x100, flat mount": dict(
            fork_length=395,
            offset=50,
            steerer="1-1/8-1.5",
            axle="12x100",
            brake="flat",
            rotor=160,
        ),
        "MTB 505 / 44, 15x110 Boost, post mount": dict(
            fork_length=505,
            offset=44,
            steerer="1-1/8-1.5",
            axle="15x110",
            brake="post",
            rotor=180,
        ),
    },
)
class RigidFork(Assembly):
    """Rigid steel fork: steerer, lugged crown, raked blades, fork ends.

    Args:
        fork_length: axle-to-crown (crown race seat to axle).
        offset: rake, perpendicular to the steering axis.
        steerer: 1-1/8 straight or 1-1/8-1.5 tapered.
        steerer_length: from the crown race seat up.
        axle: front axle standard.
        brake: none (rim / no brake), post, flat or IS mount.
        rotor: rotor diameter the mount is positioned for.
    """

    def __init__(
        self,
        fork_length: Num(min=300, max=600, step=1) = 370.0,
        offset: Num(min=20, max=70, step=0.5) = 45.0,
        steerer: OneOf[list(STEERERS)] = "1-1/8",
        steerer_length: Num(min=150, max=350, step=1) = 250.0,
        axle: OneOf[list(FRONT_AXLES)] = "QR100",
        brake: OneOf[["none", "post", "flat", "IS"]] = "none",
        rotor: OneOf[[140, 160, 180]] = 160,
    ):
        super().__init__()
        self.layout = fork_layout(fork_length, offset, axle)
        self.parts = add_fork(
            self, self.layout, steerer, steerer_length, axle, brake, int(rotor)
        )
        self.crown = self.parts["crown"]
