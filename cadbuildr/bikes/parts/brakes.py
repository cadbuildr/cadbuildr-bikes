"""Disc-brake mounts: flat mount (2 x M5 bolts from below, 34 mm frame
spacing) and post mount (2 x M6 tapped posts, 74 mm) / IS (51 mm).

SRAM "Disc Brake Caliper Mounting Specifications" GEN.0000000005232 Rev V:
frame flat mount 34 mm, post mount 74 mm, IS 51 mm between bolt centres;
flat-mount bolts need 5-7 mm engagement, post-mount 9-13 mm. Shimano C-080:
flat-mount rear boss 10-35 mm thick, fixing bolt = boss + 13.2 mm. Hole
sizes: M5 clearance 5.5 mm (ISO 273 normal, ``cadbuildr.stdlib``), M6
tapped holes modelled at the internal thread minor diameter (cosmetic,
ISO 965 / stdlib ``thread("M6").minor_internal``).

Local coordinates: the mount face is the XY plane at z = 0, +Z out of the
face (toward the caliper), the bolt centres at x = 0 and x = spacing.
Anchors ``bolt_0`` / ``bolt_1`` (+Z out of the face, ``ScrewHole``),
``face`` (``BrakeMount(standard, rotor)``: calipers mate).
Estimated: the boss outline (bolt boss radius 7 / 8 mm, 10 mm thick flat-mount
boss, 14 mm post-mount posts).
"""

from __future__ import annotations

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.interfaces import ScrewHole
from cadbuildr.foundation.library import Num, OneOf, part

from .. import _geom as G
from ..errors import IncompatibleStandard
from ..interfaces import BrakeMount
from ..materials import TUBE_MATERIALS, tube_material
from ..standards import BRAKE_MOUNTS, brake_mount

__all__ = ["BrakeMountBoss"]


@part(
    category="Bikes/Brake mounts",
    name="Disc brake mount",
    standard="Flat mount 34 mm / post mount 74 mm / IS 51 mm (SRAM, Shimano frame specs)",
    configurations={
        "Flat mount 140": dict(standard="flat", rotor=140),
        "Flat mount 160": dict(standard="flat", rotor=160),
        "Post mount 160": dict(standard="post", rotor=160),
        "Post mount 180": dict(standard="post", rotor=180),
        "IS 160": dict(standard="IS", rotor=160),
    },
    bom={
        "procurement": "make",
        "material": "{material}",
        "part_number": "brake-mount-{standard}-{rotor}",
    },
)
class BrakeMountBoss(Part):
    """A frame-side disc-brake caliper mount (boss with two bolt holes).

    Args:
        standard: flat, post or IS.
        rotor: rotor diameter the mount is positioned for.
        thickness: boss thickness (flat mount: 10-35 mm per Shimano).
        material: boss material.
    """

    def __init__(
        self,
        standard: OneOf[list(BRAKE_MOUNTS)] = "flat",
        rotor: OneOf[[140, 160, 180]] = 160,
        thickness: Num(min=5, max=35, step=1) = 12.0,
        material: OneOf[list(TUBE_MATERIALS)] = "4130",
    ):
        from cadbuildr.stdlib.standards import clearance_diameter, thread

        std = brake_mount(standard)
        rotor = int(rotor)
        if rotor not in std.rotors:
            raise IncompatibleStandard(
                f"a {standard} mount is specified for {'/'.join(map(str, std.rotors))} mm rotors, not {rotor}"
            )
        t = float(thickness)
        s = std.spacing
        r = 7.0 if std.bolt == "M5" else 8.0
        pts = G.arc_points(s, 0.0, r, -90, 90, 10) + G.arc_points(
            0.0, 0.0, r, 90, 270, 10
        )
        G.extrude_polygon(self, (0, 0, -t), (0, 0, 1), (1, 0, 0), pts, 0.0, t)
        if std.tapped:
            hole = thread(std.bolt).minor_internal
        else:
            hole = clearance_diameter(std.bolt, "normal")
        for i, x in enumerate((0.0, s)):
            G.extrude_circle(
                self, (x, 0.0, -t), (0, 0, 1), hole / 2.0, -1.0, t + 1.0, cut=True
            )
            a = self.add_anchor(make_anchor(f"bolt_{i}", (x, 0.0, 0.0)))
            self.add_interface(
                ScrewHole(size=std.bolt, depth=t, thread=bool(std.tapped)),
                a,
                group="bolts",
            )
        face = self.add_anchor(make_anchor("face", (s / 2.0, 0.0, 0.0)))
        self.add_interface(BrakeMount(standard=standard, rotor=rotor), face)
        self.standard, self.rotor, self.thickness, self.hole = standard, rotor, t, hole
        self.material_key = material
        self.volume = G.poly_area(pts) * t - 2 * 3.14159265 * (hole / 2) ** 2 * t
        self.paint(tube_material(material).color)

    def __bom__(self) -> dict:
        m = tube_material(self.material_key)
        return {
            "procurement": "make",
            "material": m.name,
            "mass_kg": round(m.mass_kg(self.volume), 4),
            "volume_mm3": round(self.volume),
            "mass_source": "computed",
            "extra": {"standard": self.standard, "rotor": self.rotor},
        }
