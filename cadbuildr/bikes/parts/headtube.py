"""Head tubes per SHIS: straight 1-1/8" (EC34/EC34, ZS44/ZS44) and tapered
1-1/8" - 1.5" (ZS44/EC44, ZS44/EC49, ZS44/ZS56).

Local coordinates: the steering axis is +Z, pointing **up**, ``base`` (z =
0) at the bottom face, ``top`` at z = length. The bore is machined to the
SHIS bore at each end for the cup depth, then steps to the mid-section
bore (the shoulder a ZS cup / bearing stops on); a tapered head tube is
conical outside. Anchors: ``base``, ``top`` (+Z up), ``bottom_face``
(-Z), ``steering`` at the crown-race seat (``lower_stack`` below the bottom
face, +Z up: ``SteeringSeat``, the fork's ``CrownRace`` mates).

Estimated: tube ODs (36 / 50 / 55 / 62 mm), the mid bore, the cup depths
and the headset stack heights (typical Cane Creek 40 / FSA values);
bores are the middle of the SHIS published ranges.
"""

from __future__ import annotations

from typing import List, Tuple

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.interfaces import PlaneFace, Shaft
from cadbuildr.foundation.library import Num, OneOf, part

from .. import _geom as G
from ..errors import BikeError
from ..interfaces import SteeringSeat
from ..materials import TUBE_MATERIALS, tube_material
from ..standards import HEAD_TUBES, head_tube_standard

__all__ = ["HeadTube", "head_tube_profile"]

MID_WALL = 1.6  # Estimated minimum machined mid-section wall


def head_tube_profile(
    key: str, length: float
) -> Tuple[List[Tuple[float, float]], List[Tuple[float, float]]]:
    """(outer [(t, r)], closed wall section [(r, t)]) of a head tube."""
    s = head_tube_standard(key)
    L = float(length)
    if L < s.lower_depth + s.upper_depth + 30.0:
        raise BikeError(
            f"a {key} head tube needs at least {s.lower_depth + s.upper_depth + 30:.0f} mm "
            f"(cup depths + 30); got {L:.1f}"
        )
    rb_lo, rb_up = s.lower_bore / 2.0, s.upper_bore / 2.0
    ro_lo, ro_up = s.od_bottom / 2.0, s.od_top / 2.0

    def ro(t: float) -> float:
        return ro_lo + (ro_up - ro_lo) * t / L

    z1, z2 = s.lower_depth, L - s.upper_depth
    # shoulders: a ZS cup needs a 3 mm ring below its bore to stop on (bore - 1 mm);
    # an EC cup has its own flange. Between them the wall is MID_WALL thick.
    sh_lo = rb_lo - 1.0 if s.lower.startswith("ZS") else rb_lo
    sh_up = min(rb_up - 1.0, s.inner / 2.0) if s.upper.startswith("ZS") else rb_up

    def mid(t: float, sh: float) -> float:
        return max(ro(t) - MID_WALL, min(sh, ro(t) - 0.8))

    outer = [(0.0, ro_lo), (L, ro_up)]
    za, zb = z1 + 3.0, z2 - 3.0
    wall = [
        (ro_lo, 0.0),
        (ro_up, L),
        (rb_up, L),
        (rb_up, z2),
        (sh_up, z2),
        (sh_up, zb),
        (mid(zb - 3.0, sh_up), zb - 3.0),
        (mid(za + 3.0, sh_lo), za + 3.0),
        (sh_lo, za),
        (sh_lo, z1),
        (rb_lo, z1),
        (rb_lo, 0.0),
    ]
    for r, t in wall[2:]:
        if r >= ro(t) - 0.5:
            raise BikeError(
                f"{key}: bore {2 * r:.1f} leaves no wall in a {2 * ro(t):.1f} mm tube"
            )
    return outer, wall


@part(
    category="Bikes/Head tubes",
    name="Head tube (SHIS)",
    standard="SHIS (Standardized Headset Identification System)",
    configurations={
        "Straight 1-1/8 external cups (EC34/EC34)": dict(
            standard="EC34/EC34", length=150
        ),
        "Straight 44 mm (ZS44/ZS44)": dict(standard="ZS44/ZS44", length=130),
        "Tapered ZS44/ZS56": dict(standard="ZS44/ZS56", length=120),
        "Tapered ZS44/EC49": dict(standard="ZS44/EC49", length=120),
        "Tapered ZS44/EC44": dict(standard="ZS44/EC44", length=120),
    },
    bom={
        "procurement": "buy",
        "material": "{material}",
        "part_number": "head-tube-{standard}-{length:g}",
    },
)
class HeadTube(Part):
    """A head tube machined for a SHIS headset.

    Args:
        standard: SHIS upper / lower bore codes.
        length: head tube length.
        material: tube material.
    """

    def __init__(
        self,
        standard: OneOf[list(HEAD_TUBES)] = "EC34/EC34",
        length: Num(min=60, max=260, step=1) = 150.0,
        material: OneOf[list(TUBE_MATERIALS)] = "4130",
    ):
        s = head_tube_standard(standard)
        outer, wall = head_tube_profile(standard, length)
        G.lathe(self, (0, 0, 0), (0, 0, 1), wall, radial=(1, 0, 0))
        self.standard, self.length = standard, float(length)
        self.spec = s
        self.outer = outer
        self.material_key = material
        self.volume = G.revolved_volume(wall)
        self.lower_stack, self.upper_stack = s.lower_stack, s.upper_stack
        self.add_anchor(make_anchor("base", (0, 0, 0)))
        top = self.add_anchor(make_anchor("top", (0, 0, length)))
        self.add_interface(PlaneFace(name="headset_top"), top)
        bf = self.add_anchor(make_anchor("bottom_face", (0, 0, 0), z_down=True))
        self.add_interface(PlaneFace(name="headset_bottom"), bf)
        st = self.add_anchor(make_anchor("steering", (0, 0, -s.lower_stack)))
        self.add_interface(SteeringSeat(lower=s.lower, races=list(s.crown_races)), st)
        ax = self.add_anchor(make_anchor("axis", (0, 0, 0)))
        self.add_interface(Shaft(d=s.od_bottom), ax)
        self.paint(tube_material(material).color)

    def shis(self, race: str = "30") -> str:
        return self.spec.shis(race)

    def __bom__(self) -> dict:
        m = tube_material(self.material_key)
        return {
            "procurement": "buy",
            "material": m.name,
            "mass_kg": round(m.mass_kg(self.volume), 4),
            "volume_mm3": round(self.volume),
            "mass_source": "computed",
            "extra": {
                "standard": self.standard,
                "shis": self.spec.shis(self.spec.crown_races[0]),
            },
        }
