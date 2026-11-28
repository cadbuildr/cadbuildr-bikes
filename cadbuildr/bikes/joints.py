"""Joint construction: lugs (brazed sleeves) and fillet-brazed beads.

A frame junction is a host tube (head tube, seat tube, BB shell) and the
branch tubes mitred onto it. Both joint kinds are built in the frame's
coordinates from the same :class:`Junction` data.

* :class:`Lug` — a real sleeve: a hollow sleeve around the host over the
  lug's span and a socket around each branch, bored to the tube ODs plus a
  braze gap (0.05 mm radial), each free end tapered to a thin edge over
  ``point`` mm (the lug "points"), with the window where each branch
  enters the host. *Simplification*: points are rotationally symmetric
  tapers, not the cut spear / heart shoreline of a cast lug (that is a
  2D outline wrapped onto the sleeve: needs a wrap / project-onto-surface
  cut). Estimated: 1.2 mm lug wall, 35 mm sockets, 14 mm points (typical
  investment-cast lugs, e.g. Long Shen / Henry James).
* :class:`FilletBead` — the brass fillet of a fillet-brazed joint: a
  lathed flare of concave radius ``radius`` around the branch, starting
  where the saddle is farthest from the host and filled down to it, then
  trimmed by the host's outer surface and the branch's. *Simplification*:
  a true fillet's section varies around the saddle (it is a rolling-ball
  blend between the two tube surfaces); a lathe gives the right radius at
  the long point and a fuller bead toward the short point. Exact would
  need a kernel fillet across two bodies (``Fillet`` on the intersection
  edge of the tubes fused in one part). The braze mass in the BOM uses the
  analytic fillet section ``r^2 (1 - pi/4)`` x the saddle length.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Tuple

import numpy as np

from cadbuildr.foundation import Part, StringParameter, make_anchor

from . import _geom as G
from .materials import FILLERS, tube_material

__all__ = ["Branch", "FilletBead", "Junction", "Lug", "fillet_section_area"]

BRAZE_GAP = 0.05  # radial, Estimated (0.05-0.1 mm for brass / silver)
BRASS = "#b5a642"


@dataclass
class Branch:
    """A tube entering a junction: ``node`` on the host axis (frame coords),
    unit ``direction`` pointing away from the junction along the tube, its
    ``od`` there and the saddle's (nearest, farthest) distance from the node
    along the tube."""

    name: str
    node: Tuple[float, float, float]
    direction: Tuple[float, float, float]
    od: float
    saddle: Tuple[float, float] = (0.0, 0.0)
    perimeter: float = 0.0  # length of the saddle (intersection) curve; 0 = pi * od


@dataclass
class Junction:
    """A host (axis ``point`` + unit ``direction``, outer radius ``radius``,
    lug span ``(t0, t1)`` along the axis, which ends get a lug point) and
    the branches mitred onto it."""

    name: str
    host: str
    point: Tuple[float, float, float]
    direction: Tuple[float, float, float]
    radius: float
    span: Tuple[float, float]
    branches: List[Branch] = field(default_factory=list)
    points: Tuple[bool, bool] = (True, True)
    sleeve: bool = True


def fillet_section_area(radius: float) -> float:
    """Cross-section of a concave fillet of ``radius`` between two
    perpendicular faces: r^2 (1 - pi / 4)."""
    return radius**2 * (1.0 - math.pi / 4.0)


class Lug(Part):
    """A brazing lug around one junction (see the module docstring).

    Anchors: ``host_axis`` on the host axis at the junction (+Z along the
    host); the lug is built in frame coordinates (origin = BB centre).
    """

    def __init__(
        self,
        junction: Junction,
        wall: float = 1.2,
        socket: float = 35.0,
        point: float = 14.0,
        material: str = "4130",
    ):
        super().__init__()
        self.name = StringParameter(value=f"lug_{junction.name}")
        j = junction
        c, h = np.asarray(j.point, float), G.unit(j.direction)
        r_host = j.radius + BRAZE_GAP
        vol = 0.0
        t0, t1 = j.span
        if j.sleeve:
            pa, pb = j.points
            prof = [(r_host, t0)]
            prof += (
                [(r_host + 0.3, t0), (r_host + wall, t0 + point)]
                if pa
                else [(r_host + wall, t0)]
            )
            prof += (
                [(r_host + wall, t1 - point), (r_host + 0.3, t1)]
                if pb
                else [(r_host + wall, t1)]
            )
            prof += [(r_host, t1)]
            G.lathe(self, c, h, prof)
            vol += G.revolved_volume(prof)
        for b in j.branches:
            rb = b.od / 2.0 + BRAZE_GAP
            L = max(socket, b.saddle[1] + socket * 0.6)
            prof = [
                (rb, 0.0),
                (rb + wall, 0.0),
                (rb + wall, L - point),
                (rb + 0.3, L),
                (rb, L),
            ]
            G.lathe(self, b.node, b.direction, prof)
            vol += G.revolved_volume(prof) - math.pi * (
                (rb + wall) ** 2 - rb**2
            ) * 0.5 * (b.saddle[0] + b.saddle[1])
        # bores: the host tube and each branch tube (windows into the host sleeve)
        lo, hi = t0 - 1.0, t1 + 1.0
        G.lathe(
            self, c, h, [(0.0, lo), (r_host, lo), (r_host, hi), (0.0, hi)], cut=True
        )
        for b in j.branches:
            rb = b.od / 2.0 + BRAZE_GAP
            L = max(socket, b.saddle[1] + socket * 0.6) + 1.0
            G.lathe(
                self,
                b.node,
                b.direction,
                [(0.0, 0.0), (rb, 0.0), (rb, L), (0.0, L)],
                cut=True,
            )
        self.junction, self.wall, self.material_key = j, wall, material
        self.volume = max(vol, 0.0)
        self.add_anchor(
            make_anchor(
                "host_axis",
                tuple(float(v) for v in c),
                z_axis=tuple(float(v) for v in h),
            )
        )
        self.paint("#8c96a0")

    def __bom__(self) -> dict:
        m = tube_material(self.material_key)
        return {
            "procurement": "buy",
            "material": m.name + " (investment cast lug)",
            "mass_kg": round(m.mass_kg(self.volume), 4),
            "volume_mm3": round(self.volume),
            "mass_source": "estimate",
            "extra": {"junction": self.junction.name},
        }


class FilletBead(Part):
    """The brazed fillet of one branch at one junction (see the module docstring)."""

    def __init__(
        self,
        junction: Junction,
        branch: Branch,
        radius: float = 6.0,
        filler: str = "brass",
    ):
        super().__init__()
        self.name = StringParameter(value=f"fillet_{junction.name}_{branch.name}")
        rb = branch.od / 2.0
        rf = float(radius)
        t_hi = branch.saddle[1] + rf
        prof = [(rb, 0.0), (rb + rf, 0.0)]
        prof += G.arc_points(rb + rf, t_hi, rf, 270.0, 180.0, 10)
        G.lathe(self, branch.node, branch.direction, prof)
        c, h = np.asarray(junction.point, float), G.unit(junction.direction)
        reach = 4.0 * (rb + rf + junction.radius)
        G.lathe(
            self,
            c,
            h,
            [
                (0.0, -reach),
                (junction.radius, -reach),
                (junction.radius, reach),
                (0.0, reach),
            ],
            cut=True,
        )
        self.radius, self.filler = rf, filler
        # analytic bead: fillet section x saddle length (~ the branch circumference)
        mean_t = 0.5 * (branch.saddle[0] + branch.saddle[1])
        self.saddle_length = branch.perimeter or 2.0 * math.pi * rb
        self.volume = fillet_section_area(rf) * self.saddle_length
        self.mean_depth = mean_t
        self.add_anchor(
            make_anchor(
                "branch_axis",
                tuple(float(v) for v in branch.node),
                z_axis=tuple(float(v) for v in branch.direction),
            )
        )
        self.paint(BRASS)

    def __bom__(self) -> dict:
        rho = FILLERS.get(self.filler, FILLERS["brass"])
        return {
            "procurement": "consumable",
            "material": f"{self.filler} brazing filler",
            "mass_kg": round(self.volume * 1e-9 * rho, 4),
            "volume_mm3": round(self.volume),
            "mass_source": "estimate",
            "extra": {"fillet_radius": self.radius},
        }
