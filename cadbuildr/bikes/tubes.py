"""Frame tubes: straight-gauge, butted and tapered round tubes with real
stepped / tapered walls, and true saddle (fishmouth) mitres.

A tube is a ``Lathe`` of its wall section: the outer line (constant OD, or
a conical taper for stays and blades) and the inner line, which steps from
the butt wall to the centre wall over a ``taper`` length (a double-butted
tube 0.8/0.5/0.8 is 0.8 mm thick for ``butts[0]`` mm at end A, tapers to
0.5 mm, and back to 0.8 mm for ``butts[1]`` mm at end B) — so the solid is
actually hollow with the real wall changes, not a uniform pipe.

Mitres: a tube that meets another (the *host*) ends at the host's axis and
the host's outer solid (cylinder or cone) is cut from it — the exact saddle
cut a tube notcher or a printed mitre template gives, including mitres on
tubes whose axes do not intersect (seat stays on the seat tube's sides,
chainstays on the BB shell). :func:`cope_curve` computes the same cut
analytically for the cut list (long point / short point, mitre angle,
mitre phase between the two ends).

Tube sets (``TUBESETS``): per-material sets of OD / wall / butt length for
the top, down, seat, chain and seat stays. ODs follow the oversize
standards (steel 25.4 / 28.6 / 31.8 / 34.9 mm top / down tubes, 22.2 mm
chainstays, 16 / 19 mm seat stays). *Estimated*: the wall gauges and butt
lengths are typical of the current Reynolds 725 / 853, Columbus Zona /
Spirit, True Temper OX Platinum, and Ti 3Al-2.5V / 6061 straight-gauge
catalogues — check the actual tube's data sheet before building.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.interfaces import PlaneFace, Shaft
from cadbuildr.foundation.library import Num, OneOf, part

from . import _geom as G
from .errors import ButtingError, MitreError, UnknownStandard
from .materials import TUBE_MATERIALS, tube_material

__all__ = [
    "TUBESETS",
    "ButtedTube",
    "Cope",
    "FrameTube",
    "TubeSet",
    "TubeSpec",
    "cope_curve",
    "tubeset",
]


@dataclass(frozen=True)
class TubeSpec:
    """One tube: ``od`` at end A (``od_b`` at end B for a taper), walls
    ``(butt_a, centre, butt_b)``, butt lengths ``(a, b)`` from each cut end,
    wall ``taper`` length, optional OD taper ``(start from end A, length)``."""

    od: float
    walls: Tuple[float, float, float]
    butts: Tuple[float, float] = (0.0, 0.0)
    taper: float = 25.0
    od_b: Optional[float] = None
    od_taper: Optional[Tuple[float, float]] = None
    name: str = ""

    @property
    def kind(self) -> str:
        a, c, b = self.walls
        if self.butts == (0.0, 0.0) or a == c == b:
            return "straight-gauge" if self.od_b is None else "tapered straight-gauge"
        if self.butts[0] > 0 and self.butts[1] > 0:
            return "double-butted"
        return "single-butted"

    def gauge(self) -> str:
        a, c, b = self.walls
        if self.kind.startswith("straight") or self.kind.startswith("tapered"):
            return f"{a:g}"
        return "/".join(
            f"{w:g}"
            for w in (
                (a, c, b)
                if self.butts[0] and self.butts[1]
                else (a, c) if self.butts[0] else (c, b)
            )
        )

    def designation(self) -> str:
        od = (
            f"{self.od:g}"
            if self.od_b is None
            else f"{round(self.od, 1):g}-{round(self.od_b, 1):g}"
        )
        return f"{od} x {self.gauge()}"

    def _breaks(self, length: float) -> List[float]:
        ba, bb = self.butts
        t = self.taper
        pts = {0.0, length}
        if ba > 0:
            pts |= {ba, ba + t}
        if bb > 0:
            pts |= {length - bb - t, length - bb}
        if self.od_b is not None:
            s0, sl = self.od_taper or (0.0, length)
            pts |= {max(0.0, s0), min(length, s0 + sl)}
        return sorted(p for p in pts if -1e-9 <= p <= length + 1e-9)

    def check_length(self, length: float) -> None:
        ba, bb = self.butts
        need = (ba + self.taper if ba > 0 else 0.0) + (
            bb + self.taper if bb > 0 else 0.0
        )
        if need > length + 1e-6:
            raise ButtingError(
                f"{self.designation()} tube: butts {ba:g} + {bb:g} mm and tapers need "
                f"{need:g} mm but the tube is {length:.1f} mm long; use shorter butts "
                "or a straight-gauge tube"
            )

    def od_at(self, t: float, length: float) -> float:
        if self.od_b is None:
            return self.od
        s0, sl = self.od_taper or (0.0, length)
        f = min(1.0, max(0.0, (t - s0) / sl)) if sl > 0 else 1.0
        return self.od + (self.od_b - self.od) * f

    def wall_at(self, t: float, length: float) -> float:
        a, c, b = self.walls
        ba, bb = self.butts
        tp = self.taper
        w = c
        if ba > 0 and t <= ba + tp:
            w = a if t <= ba else a + (c - a) * (t - ba) / tp
        if bb > 0 and t >= length - bb - tp:
            w = b if t >= length - bb else c + (b - c) * (t - (length - bb - tp)) / tp
        if ba <= 0 and bb <= 0:
            w = a
        return w

    def stations(self, length: float) -> List[Tuple[float, float, float]]:
        """``(t, r_outer, r_inner)`` along the tube (t from end A)."""
        self.check_length(length)
        out = []
        for t in self._breaks(length):
            ro = self.od_at(t, length) / 2.0
            out.append((t, ro, ro - self.wall_at(t, length)))
        return out

    def profile(self, length: float, t0: float = 0.0) -> List[Tuple[float, float]]:
        """Closed (r, z) wall section from z = t0 to t0 + length."""
        st = self.stations(length)
        outer = [(ro, t0 + t) for t, ro, _ in st]
        inner = [(ri, t0 + t) for t, _, ri in reversed(st)]
        return outer + inner

    def volume(self, length: float) -> float:
        """Material volume (mm3) of an uncut ``length`` of this tube."""
        return G.revolved_volume(self.profile(length))

    def mass_kg(self, length: float, material: str = "4130") -> float:
        return tube_material(material).mass_kg(self.volume(length))


@dataclass(frozen=True)
class TubeSet:
    """A frame tube set (one material). Roles: ``top``, ``down``, ``seat``,
    ``chainstay``, ``seatstay``, ``bridge``; ``fork_blade``, ``steerer``."""

    key: str
    name: str
    material: str
    tubes: Dict[str, TubeSpec]
    lugged: bool = False  # lug sets exist for these diameters
    source: str = "Estimated (typical catalogue gauges)"

    def __getitem__(self, role: str) -> TubeSpec:
        if role not in self.tubes:
            raise UnknownStandard(f"{self.key} tube role", role, self.tubes)
        return self.tubes[role]


def _db(od, a, c, b, ba=120.0, bb=120.0, taper=25.0, name=""):
    return TubeSpec(
        float(od),
        (float(a), float(c), float(b)),
        (float(ba), float(bb)),
        taper,
        name=name,
    )


def _st(od, w, od_b=None, od_taper=None, name=""):
    return TubeSpec(float(od), (float(w),) * 3, (0.0, 0.0), 25.0, od_b, od_taper, name)


_FORK_STEEL = {
    "fork_blade": TubeSpec(
        28.0, (1.0, 0.7, 0.7), (110.0, 0.0), 40.0, 14.0, (120.0, 200.0), "fork blade"
    ),
    "steerer": TubeSpec(28.6, (2.0, 1.6, 1.6), (60.0, 0.0), 30.0, name="1-1/8 steerer"),
    "bridge": _st(12.7, 0.8, name="brake bridge"),
}

TUBESETS: Dict[str, TubeSet] = {
    "steel_standard": TubeSet(
        "steel_standard",
        "Steel standard diameter (25.4/28.6/28.6)",
        "4130",
        {
            "top": _db(25.4, 0.8, 0.5, 0.8, 120, 120, name="top"),
            "down": _db(28.6, 0.8, 0.5, 0.8, 120, 140, name="down"),
            "seat": _db(28.6, 0.8, 0.5, 0.7, 140, 160, name="seat"),
            "chainstay": TubeSpec(
                22.2, (0.8,) * 3, (0, 0), 25.0, 16.0, (20.0, 240.0), "chainstay"
            ),
            "seatstay": TubeSpec(
                16.0, (0.7,) * 3, (0, 0), 25.0, 12.5, (80.0, 300.0), "seatstay"
            ),
            **_FORK_STEEL,
        },
        lugged=True,
    ),
    "steel_oversize": TubeSet(
        "steel_oversize",
        "Steel oversize (28.6/31.8/28.6)",
        "4130",
        {
            "top": _db(28.6, 0.8, 0.5, 0.8, 120, 120, name="top"),
            "down": _db(31.8, 0.8, 0.5, 0.8, 120, 140, name="down"),
            "seat": _db(28.6, 0.8, 0.5, 0.7, 140, 160, name="seat"),
            "chainstay": TubeSpec(
                22.2, (0.8,) * 3, (0, 0), 25.0, 16.0, (20.0, 240.0), "chainstay"
            ),
            "seatstay": TubeSpec(
                16.0, (0.7,) * 3, (0, 0), 25.0, 12.5, (80.0, 300.0), "seatstay"
            ),
            **_FORK_STEEL,
        },
        lugged=True,
    ),
    "steel_xl": TubeSet(
        "steel_xl",
        "Steel extra oversize (31.8/34.9/31.8)",
        "4130",
        {
            "top": _db(31.8, 0.7, 0.45, 0.7, 110, 110, name="top"),
            "down": _db(34.9, 0.7, 0.45, 0.7, 110, 130, name="down"),
            "seat": _db(31.8, 0.7, 0.45, 0.7, 140, 160, name="seat"),
            "chainstay": TubeSpec(
                22.2, (0.8,) * 3, (0, 0), 25.0, 16.0, (20.0, 240.0), "chainstay"
            ),
            "seatstay": TubeSpec(
                16.0, (0.7,) * 3, (0, 0), 25.0, 12.5, (80.0, 300.0), "seatstay"
            ),
            **_FORK_STEEL,
        },
    ),
    "steel_mtb": TubeSet(
        "steel_mtb",
        "Steel MTB (31.8/34.9/34.9)",
        "4130",
        {
            "top": _db(31.8, 0.9, 0.6, 0.9, 120, 120, name="top"),
            "down": _db(34.9, 0.9, 0.6, 0.9, 120, 150, name="down"),
            "seat": _db(34.9, 0.9, 0.6, 0.9, 150, 200, name="seat"),
            "chainstay": TubeSpec(
                22.2, (0.9,) * 3, (0, 0), 25.0, 16.0, (20.0, 260.0), "chainstay"
            ),
            "seatstay": TubeSpec(
                19.0, (0.8,) * 3, (0, 0), 25.0, 14.0, (80.0, 320.0), "seatstay"
            ),
            **_FORK_STEEL,
        },
    ),
    "ti_3al25v": TubeSet(
        "ti_3al25v",
        "Titanium 3Al-2.5V straight gauge (31.8/38.1/31.8)",
        "ti3al25v",
        {
            "top": _st(31.8, 0.9, name="top"),
            "down": _st(38.1, 0.9, name="down"),
            "seat": _st(31.8, 0.9, name="seat"),
            "chainstay": TubeSpec(
                22.2, (0.9,) * 3, (0, 0), 25.0, 16.0, (20.0, 240.0), "chainstay"
            ),
            "seatstay": TubeSpec(
                16.0, (0.9,) * 3, (0, 0), 25.0, 12.7, (80.0, 300.0), "seatstay"
            ),
            "fork_blade": _FORK_STEEL["fork_blade"],
            "steerer": _FORK_STEEL["steerer"],
            "bridge": _st(12.7, 0.9, name="brake bridge"),
        },
    ),
    "al_6061": TubeSet(
        "al_6061",
        "Aluminium 6061-T6 (34.9/38.1/34.9)",
        "al6061",
        {
            "top": _db(34.9, 1.4, 1.0, 1.4, 110, 110, name="top"),
            "down": _db(38.1, 1.4, 1.0, 1.4, 110, 130, name="down"),
            "seat": _st(34.9, 1.65, name="seat"),
            "chainstay": TubeSpec(
                22.2, (1.2,) * 3, (0, 0), 25.0, 16.0, (20.0, 240.0), "chainstay"
            ),
            "seatstay": TubeSpec(
                19.0, (1.2,) * 3, (0, 0), 25.0, 14.0, (80.0, 300.0), "seatstay"
            ),
            "fork_blade": _FORK_STEEL["fork_blade"],
            "steerer": _FORK_STEEL["steerer"],
            "bridge": _st(12.7, 1.2, name="brake bridge"),
        },
    ),
}


def tubeset(key: str) -> TubeSet:
    if key not in TUBESETS:
        raise UnknownStandard("tube set", key, TUBESETS)
    return TUBESETS[key]


TOUCH = 0.05  # mm: equal-diameter tubes meet tangentially at the sides

# --------------------------------------------------------------------------- #
# Mitres
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class Cope:
    """The host a tube end is mitred to, in the tube's local coordinates:
    host axis ``point`` + unit ``direction``, outer radius ``profile`` =
    [(t, r)] along the host axis (t from ``point``), and a name."""

    point: Tuple[float, float, float]
    direction: Tuple[float, float, float]
    profile: Tuple[Tuple[float, float], ...]
    host: str = "host"

    def radius_at(self, t: float) -> float:
        ts = [p[0] for p in self.profile]
        rs = [p[1] for p in self.profile]
        if t <= ts[0] or t >= ts[-1]:
            return 0.0
        return float(np.interp(t, ts, rs))

    def inside(self, p: np.ndarray) -> float:
        """Signed distance-ish: < 0 inside the host solid."""
        c, h = np.asarray(self.point), np.asarray(self.direction)
        rel = p - c
        t = float(np.dot(rel, h))
        dist = float(np.linalg.norm(rel - t * h))
        r = self.radius_at(t)
        return dist - r if r > 0 else 1e9

    def inside_many(self, pts: np.ndarray) -> np.ndarray:
        c, h = np.asarray(self.point), np.asarray(self.direction)
        rel = pts - c
        t = rel @ h
        dist = np.linalg.norm(rel - np.outer(t, h), axis=1)
        ts = [p[0] for p in self.profile]
        rs = [p[1] for p in self.profile]
        r = np.interp(t, ts, rs)
        out = dist - r
        out[(t <= ts[0]) | (t >= ts[-1])] = 1e9
        return out

    def angle_deg(self) -> float:
        """Mitre angle: the included angle between the tube axis (+Z) and the host axis."""
        c = abs(float(self.direction[2]))
        return math.degrees(math.acos(min(1.0, c)))

    def offset(self) -> float:
        """Distance between the tube axis and the host axis (0 = intersecting)."""
        c, h = np.asarray(self.point), np.asarray(self.direction)
        z = np.array([0.0, 0.0, 1.0])
        n = np.cross(z, h)
        if np.linalg.norm(n) < 1e-9:
            return float(np.linalg.norm(c - z * c[2]))
        return abs(float(np.dot(c, n / np.linalg.norm(n))))


def cope_curve(
    radius: float,
    cope: Cope,
    z_end: float,
    going_up: bool = True,
    n: int = 72,
    z_from: Optional[float] = None,
    touch: float = 0.0,
) -> List[Tuple[float, float]]:
    """``[(phi_deg, z)]``: where the tube's outer surface line at angle phi
    (from local +X) first enters the host, marching toward the tube end at
    ``z_end`` (``going_up``: the end is at the +Z side)."""
    sgn = 1.0 if going_up else -1.0
    start = (
        z_from
        if z_from is not None
        else z_end
        - sgn
        * 4.0
        * (radius + max(r for _, r in cope.profile))
        / max(0.2, math.sin(math.radians(cope.angle_deg())))
    )
    out = []
    zs = np.linspace(start, z_end, 600)
    for i in range(n):
        phi = 2 * math.pi * i / n
        x, y = radius * math.cos(phi), radius * math.sin(phi)
        pts = np.column_stack([np.full_like(zs, x), np.full_like(zs, y), zs])
        f = cope.inside_many(pts)
        idx = np.nonzero(f < touch)[0]
        if len(idx) == 0:
            hit = z_end
        elif idx[0] == 0:
            hit = float(zs[0])
        else:
            lo, hi = float(zs[idx[0] - 1]), float(zs[idx[0]])
            for _ in range(30):
                mid = 0.5 * (lo + hi)
                if cope.inside(np.array([x, y, mid])) < touch:
                    hi = mid
                else:
                    lo = mid
            hit = 0.5 * (lo + hi)
        out.append((math.degrees(phi), float(hit)))
    return out


# --------------------------------------------------------------------------- #
# Parts
# --------------------------------------------------------------------------- #

STEEL_PAINT = "#28507a"


class FrameTube(Part):
    """One frame tube in its own coordinates: the axis is +Z, ``node_a`` at
    z = 0, ``node_b`` at z = ``length`` (centre-line length between the frame
    nodes). The material runs from ``z0`` to ``z1`` (an end mitred to a host
    usually stops at the node, a stay at a dropout stops short of it);
    ``copes`` = {"a": Cope, "b": Cope} cut the hosts' outer solids from the
    ends (true saddle cuts).

    Anchors: ``node_a`` / ``node_b`` (+Z along the tube), ``end_a`` / ``end_b``
    (material ends, +Z outward, ``PlaneFace``), ``axis`` (``Shaft(d=OD at
    end A)``: clamps, bottle-cage bands, front-derailleur clamps).
    """

    def __init__(
        self,
        spec: TubeSpec,
        length: float,
        z0: float = 0.0,
        z1: Optional[float] = None,
        copes: Optional[Dict[str, Cope]] = None,
        role: str = "tube",
        material: str = "4130",
        color: Optional[str] = STEEL_PAINT,
        inner_bore: Optional[Tuple[float, float, float]] = None,
        trims: Optional[
            Dict[str, Tuple[Tuple[float, float, float], Tuple[float, float, float]]]
        ] = None,
    ):
        super().__init__()
        from cadbuildr.foundation import StringParameter

        z1 = float(length if z1 is None else z1)
        z0 = float(z0)
        span = z1 - z0
        if span <= 1.0:
            raise ButtingError(f"{role}: the tube has no length ({span:.1f} mm)")
        self.spec, self.role, self.material_key = spec, role, material
        self.length, self.z0, self.z1 = float(length), z0, z1
        self.copes = dict(copes or {})
        self.trims = dict(
            trims or {}
        )  # {"a"/"b": (point, outward normal)}: mitred elbows
        self.name = StringParameter(value=role)
        prof = spec.profile(span, z0)
        self.wall_profile = prof
        if inner_bore is not None:
            # (bore, from z, to z): a reamed / sleeved seat-tube top (seat post)
            bore, za, zb = inner_bore
            prof = _with_bore(prof, bore / 2.0, za, zb)
            self.wall_profile = prof
        G.lathe(self, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), prof, radial=(1.0, 0.0, 0.0))
        for which, cope in self.copes.items():
            self._check_end(which, cope)
            G.lathe(
                self,
                cope.point,
                cope.direction,
                [(0.0, cope.profile[0][0])]
                + [(r, t) for t, r in cope.profile]
                + [(0.0, cope.profile[-1][0])],
                cut=True,
            )
        for which, (pt, nrm) in self.trims.items():
            n = G.unit(nrm)
            side = 4.0 * spec.od + 40.0
            G.extrude_polygon(
                self,
                pt,
                n,
                G.perp(n),
                [(-side, -side), (side, -side), (side, side), (-side, side)],
                0.0,
                2.0 * spec.od + 20.0,
                cut=True,
            )
        r_a = spec.od_at(0.0, span) / 2.0
        self.add_anchor(make_anchor("node_a", (0.0, 0.0, 0.0)))
        self.add_anchor(make_anchor("node_b", (0.0, 0.0, self.length)))
        ea = self.add_anchor(make_anchor("end_a", (0.0, 0.0, z0), z_down=True))
        eb = self.add_anchor(make_anchor("end_b", (0.0, 0.0, z1)))
        self.add_interface(PlaneFace(name="tube_end"), ea)
        self.add_interface(PlaneFace(name="tube_end"), eb)
        ax = self.add_anchor(make_anchor("axis", (0.0, 0.0, z0)))
        self.add_interface(Shaft(d=round(2 * r_a, 3)), ax)
        if color:
            self.paint(color)

    # ------------------------------------------------------------- analysis
    def _check_end(self, which: str, cope: Cope) -> None:
        z = self.z1 if which == "b" else self.z0
        span = self.z1 - self.z0
        r = self.spec.od_at(span if which == "b" else 0.0, span) / 2.0
        mid = 0.5 * (self.z0 + self.z1)
        for _, zc in cope_curve(
            r, cope, z, which == "b", n=24, z_from=mid, touch=TOUCH
        ):
            if abs(zc - z) < 1e-6:
                raise MitreError(
                    f"{self.role}: part of its saddle misses the {cope.host} (the junction is "
                    f"too close to the {cope.host}'s end); move the junction or lengthen the {cope.host}"
                )
        for i in range(24):
            phi = 2 * math.pi * i / 24
            for rr in (r, 0.5 * r):
                p = np.array([rr * math.cos(phi), rr * math.sin(phi), z])
                if cope.inside(p) > 1e-6:
                    raise MitreError(
                        f"{self.role}: its end does not sit inside the {cope.host} it is mitred "
                        f"to (a {2 * r:g} mm tube on a host of radius "
                        f"{max(rr for _, rr in cope.profile):g} mm): use a smaller tube or a "
                        "larger host / move the junction"
                    )

    def cope_points(self, which: str) -> List[Tuple[float, float]]:
        cope = self.copes.get(which)
        span = self.z1 - self.z0
        if which in self.trims:
            pt, nrm = (np.asarray(v, float) for v in self.trims[which])
            r = self.spec.od_at(span if which == "b" else 0.0, span) / 2.0
            out = []
            for phi in range(0, 360, 5):
                x, y = r * math.cos(math.radians(phi)), r * math.sin(math.radians(phi))
                z = (float(np.dot(pt, nrm)) - x * nrm[0] - y * nrm[1]) / nrm[2]
                out.append((float(phi), float(z)))
            return out
        if cope is None:
            z = self.z1 if which == "b" else self.z0
            return [(phi, z) for phi in range(0, 360, 5)]
        r = self.spec.od_at(span if which == "b" else 0.0, span) / 2.0
        mid = 0.5 * (self.z0 + self.z1)
        return cope_curve(
            r, cope, self.z1 if which == "b" else self.z0, which == "b", z_from=mid
        )

    def _mitre(self, which: str) -> Optional[float]:
        """Mitre angle at an end: tube-to-host included angle, or for an elbow
        the angle between the tube axis and the cut plane's normal."""
        if which in self.copes:
            return round(self.copes[which].angle_deg(), 1)
        if which in self.trims:
            n = G.unit(self.trims[which][1])
            return round(math.degrees(math.acos(min(1.0, abs(float(n[2]))))), 1)
        return None

    def cut_data(self) -> Dict[str, Any]:
        """Cut-list row: lengths, mitre angles and phase, mass."""
        pa, pb = self.cope_points("a"), self.cope_points("b")
        za = [z for _, z in pa]
        zb = [z for _, z in pb]
        long_a, short_a = min(za), max(za)
        long_b, short_b = max(zb), min(zb)
        phase_a = pa[za.index(long_a)][0]
        phase_b = pb[zb.index(long_b)][0]
        span = self.z1 - self.z0
        mat = tube_material(self.material_key)
        vol = self.spec.volume(span)
        for which, pts, zend in (("a", pa, self.z0), ("b", pb, self.z1)):
            if which in self.copes or which in self.trims:
                st = self.spec.stations(span)
                ro, ri = (
                    (st[0][1], st[0][2]) if which == "a" else (st[-1][1], st[-1][2])
                )
                depth = float(np.mean([abs(zend - z) for _, z in pts]))
                vol -= math.pi * (ro**2 - ri**2) * depth
        return {
            "role": self.role,
            "tube": self.spec.designation(),
            "kind": self.spec.kind,
            "butts": tuple(self.spec.butts),
            "material": mat.name,
            "centreline": round(self.length, 1),
            "cut_length": round(long_b - long_a, 1),
            "short_point_length": round(short_b - short_a, 1),
            "mitre_a": self._mitre("a"),
            "mitre_b": self._mitre("b"),
            "host_a": (
                self.copes["a"].host
                if "a" in self.copes
                else "elbow" if "a" in self.trims else "dropout / free"
            ),
            "host_b": (
                self.copes["b"].host
                if "b" in self.copes
                else "elbow" if "b" in self.trims else "dropout / free"
            ),
            "offset_a": (
                round(self.copes["a"].offset(), 2) if "a" in self.copes else None
            ),
            "offset_b": (
                round(self.copes["b"].offset(), 2) if "b" in self.copes else None
            ),
            "mitre_phase": (
                round((phase_b - phase_a) % 360.0, 1)
                if (self.copes or self.trims)
                else None
            ),
            "volume_mm3": round(vol, 0),
            "mass_kg": round(mat.mass_kg(vol), 4),
        }

    def __bom__(self) -> dict:
        d = self.cut_data()
        return {
            "procurement": "make",
            "material": d["material"],
            "mass_kg": d["mass_kg"],
            "volume_mm3": d["volume_mm3"],
            "mass_source": "computed",
            "extra": {
                k: v
                for k, v in d.items()
                if k not in ("material", "mass_kg", "volume_mm3")
            },
        }


def _with_bore(prof, r_bore: float, za: float, zb: float):
    """Replace the inner line between ``za`` and ``zb`` by ``r_bore``."""
    n = len(prof) // 2
    outer = prof[:n]
    zs = [z for _, z in outer]
    inner = list(reversed(prof[n:]))  # increasing z
    ri = lambda z: float(
        np.interp(z, [p[1] for p in inner], [p[0] for p in inner])
    )  # noqa: E731
    pts = sorted(set(zs) | {za, zb})
    new_inner = []
    for z in pts:
        if za - 1e-9 <= z <= zb + 1e-9:
            if abs(z - za) < 1e-9 and za > zs[0] + 1e-9:
                new_inner.append((ri(z), z))
            new_inner.append((r_bore, z))
            if abs(z - zb) < 1e-9 and zb < zs[-1] - 1e-9:
                new_inner.append((ri(z), z))
        else:
            new_inner.append((ri(z), z))
    return outer + list(reversed(new_inner))


@part(
    category="Bikes/Tubes",
    name="Butted frame tube",
    configurations={
        "Steel 28.6 x 0.8/0.5/0.8 (top tube)": dict(
            od=28.6, butt_wall=0.8, centre_wall=0.5, length=560, butt_a=120, butt_b=120
        ),
        "Steel 31.8 x 0.8/0.5/0.8 (down tube)": dict(
            od=31.8, butt_wall=0.8, centre_wall=0.5, length=650, butt_a=120, butt_b=140
        ),
        "Ti 31.8 x 0.9 straight": dict(
            od=31.8,
            butt_wall=0.9,
            centre_wall=0.9,
            length=600,
            butt_a=0,
            butt_b=0,
            material="ti3al25v",
        ),
        "Steel 34.9 x 0.9/0.6/0.9 (MTB down tube)": dict(
            od=34.9, butt_wall=0.9, centre_wall=0.6, length=700, butt_a=120, butt_b=150
        ),
    },
    bom={
        "procurement": "buy",
        "material": "{material}",
        "part_number": "tube-{od:g}x{butt_wall:g}-{centre_wall:g}-{length:g}",
    },
)
class ButtedTube(FrameTube):
    """A round frame tube with real butted walls: ``butt_wall`` for ``butt_a``
    / ``butt_b`` mm from each end, ``centre_wall`` between, ``taper`` mm wall
    transitions (``butt_a = butt_b = 0`` or equal walls = straight gauge).
    Square-cut ends; frames mitre their tubes (:class:`BikeFrame`).

    Standards: OD per the steel oversize sizes 25.4 / 28.6 / 31.8 / 34.9 /
    38.1 mm (1", 1-1/8", 1-1/4", 1-3/8", 1-1/2"). Estimated: walls and butt
    lengths typical of the Reynolds / Columbus / True Temper catalogues.

    Args:
        od: outside diameter.
        butt_wall: wall at the butts.
        centre_wall: wall between the butts.
        length: tube length.
        butt_a: butt length at end A (0 = none).
        butt_b: butt length at end B (0 = none).
        taper: wall transition length.
        material: 4130 steel, Ti-3Al-2.5V or 6061-T6 (mass).
    """

    def __init__(
        self,
        od: Num(min=10, max=60, step=0.1) = 28.6,
        butt_wall: Num(min=0.3, max=4, step=0.05) = 0.8,
        centre_wall: Num(min=0.3, max=4, step=0.05) = 0.5,
        length: Num(min=50, max=1200, step=1) = 560.0,
        butt_a: Num(min=0, max=400, step=5) = 120.0,
        butt_b: Num(min=0, max=400, step=5) = 120.0,
        taper: Num(min=5, max=80, step=1) = 25.0,
        material: OneOf[list(TUBE_MATERIALS)] = "4130",
    ):
        if centre_wall > butt_wall + 1e-9:
            raise ButtingError(
                f"centre wall {centre_wall} mm is thicker than the butts {butt_wall} mm; swap them"
            )
        if butt_wall >= od / 2.0:
            raise ButtingError(f"a {butt_wall} mm wall closes a {od} mm tube")
        spec = TubeSpec(
            float(od),
            (float(butt_wall), float(centre_wall), float(butt_wall)),
            (float(butt_a), float(butt_b)),
            float(taper),
        )
        super().__init__(
            spec,
            float(length),
            role="tube",
            material=material,
            color=tube_material(material).color,
        )
        self.od = float(od)
