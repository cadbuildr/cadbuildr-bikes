"""Bottom-bracket shells: BSA 68 / 73 (1.370" x 24 TPI), T47 (M47 x 1),
BB86 / BB92 (41 mm press fit) and PF30 (46 mm press fit).

Local coordinates: the shell axis is +Z, pointing to the **drive side**,
the shell centred on z = 0. Anchors: ``centre`` (``BBShellBore``),
``face_drive`` / ``face_nondrive`` (``PlaneFace``, +Z out of the face).

Threads: ``thread="cosmetic"`` (default) bores the shell at the internal
thread's minor diameter (BSA 33.65 mm = 34.80 - 1.0825 x 1.058, T47
45.92 mm) and records the thread; ``"modelled"`` bores at the major
diameter and adds real 60-degree helical thread ridges (``Thread``) for
``thread_length`` mm from each face, left-hand on the BSA drive side.
Estimated: shell OD (BSA 40, T47 52, BB86 / BB92 46, PF30 51 mm), the 0.5 mm
x 45 degree face chamfer and the 17 mm thread length per side.
"""

from __future__ import annotations

import math

from cadbuildr.foundation import Part, Point3D, Sketch, Thread, make_anchor
from cadbuildr.foundation.interfaces import PlaneFace
from cadbuildr.foundation.library import Num, OneOf, part

from .. import _geom as G
from ..errors import BikeError
from ..interfaces import BBShellBore
from ..materials import TUBE_MATERIALS, tube_material
from ..standards import BB_SHELLS, bb_shell

__all__ = ["BottomBracketShell", "internal_thread"]

CHAMFER = 0.5


def internal_thread(
    part, major: float, pitch: float, z0: float, length: float, lefthand: bool = False
) -> None:
    """Helical 60-degree internal thread ridges inside a bore of ``major``
    diameter from ``z0`` for ``length`` along +Z (ISO 68-1 basic profile,
    5/8 H deep, as ``cadbuildr.stdlib`` builds nut threads)."""
    from cadbuildr.stdlib.common import iso_thread_profile

    H = pitch * math.sqrt(3) / 2.0
    profile = iso_thread_profile(Sketch(part.xz()), pitch, external=False)
    part.add_operation(
        Thread(
            profile=profile,
            pitch=pitch,
            height=length - pitch,
            radius=major / 2.0 + H / 4.0,
            center=Point3D(0, 0, z0 + pitch / 2.0),
            dir=Point3D(0, 0, 1),
            lefthand=lefthand,
        )
    )


@part(
    category="Bikes/Bottom brackets",
    name="Bottom-bracket shell",
    standard='BSA (BSC 1.370" x 24), T47, Shimano BB86/BB92, PF30',
    configurations={k: dict(standard=k) for k in BB_SHELLS},
    bom={
        "procurement": "buy",
        "material": "{material}",
        "part_number": "bb-shell-{standard}",
    },
)
class BottomBracketShell(Part):
    """A bicycle bottom-bracket shell with its real bore and faces.

    Args:
        standard: BSA68, BSA73, T47-68, T47-86, BB86, BB92, PF30-68, PF30-73.
        thread: cosmetic (bore at the thread minor diameter) or modelled (helical thread).
        thread_length: threaded length per side (modelled threads).
        material: shell material.
    """

    def __init__(
        self,
        standard: OneOf[list(BB_SHELLS)] = "BSA68",
        thread: OneOf[["cosmetic", "modelled"]] = "cosmetic",
        thread_length: Num(min=8, max=30, step=1) = 17.0,
        material: OneOf[list(TUBE_MATERIALS)] = "4130",
    ):
        std = bb_shell(standard)
        if thread not in ("cosmetic", "modelled"):
            raise BikeError(f"thread must be 'cosmetic' or 'modelled', got {thread!r}")
        w, ro = std.width, std.od / 2.0
        modelled = thread == "modelled" and std.thread is not None
        rb = (std.thread_major if modelled else std.bore) / 2.0  # type: ignore[operator]
        if modelled and 2 * thread_length > w:
            raise BikeError(
                f"thread_length {thread_length} x 2 is longer than the {w} mm shell"
            )
        c = CHAMFER
        prof = [
            (rb + c, -w / 2),
            (ro, -w / 2),
            (ro, w / 2),
            (rb + c, w / 2),
            (rb, w / 2 - c),
            (rb, -w / 2 + c),
        ]
        G.lathe(self, (0, 0, 0), (0, 0, 1), prof, radial=(1, 0, 0))
        if modelled:
            major, pitch, lh_drive = std.thread  # type: ignore[misc]
            internal_thread(self, major, pitch, -w / 2, thread_length, lefthand=False)
            internal_thread(
                self,
                major,
                pitch,
                w / 2 - thread_length,
                thread_length,
                lefthand=lh_drive,
            )
        self.standard, self.width, self.bore, self.od = standard, w, 2 * rb, std.od
        self.thread_spec = std.thread_name
        self.material_key = material
        self.volume = G.revolved_volume(prof)
        a = self.add_anchor(make_anchor("centre", (0, 0, 0)))
        self.add_interface(BBShellBore(standard=standard, width=w), a)
        fd = self.add_anchor(make_anchor("face_drive", (0, 0, w / 2)))
        fn = self.add_anchor(make_anchor("face_nondrive", (0, 0, -w / 2), z_down=True))
        self.add_interface(PlaneFace(name="bb_face"), fd)
        self.add_interface(PlaneFace(name="bb_face"), fn)
        self.paint(tube_material(material).color)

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
                "thread": self.thread_spec or "press-fit",
            },
        }
