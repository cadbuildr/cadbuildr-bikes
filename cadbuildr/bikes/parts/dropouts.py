"""Dropouts: rear quick-release 130 / 135 (vertical slot), thru-axle 12x142
/ 12x148 Boost (axle bore, threaded on the drive side), track ends (120,
horizontal slot), and front QR 100 / 12x100 / 15x110 fork ends.

A dropout is a plate in the bike's side plane. Local coordinates: origin
at the axle centre on the plate's mid-plane, +X forward, +Z up, +Y to the
bike's left (the plate is ``plate`` mm thick along Y). The outline is the
convex hull of a boss around the axle and the two stay tabs, so it covers
the stay ends whatever the stay angles; the slot / bore is cut through.

Anchors: ``axle`` (plate centre at the axle, +Z along +Y), ``inner_face``
(PlaneFace, toward the hub), ``hub_centre`` on the left (non-drive)
dropout = the axle centre on the bike's mid-plane with ``AxleMount(axle,
spacing)`` (+Z = +Y): wheels ``connect`` there. Drive-side rear dropouts
carry a derailleur hanger tab with an M10 x 1 hole (``hanger``, the common
hanger thread, cosmetic minor bore) unless ``kind == "track"``.

Estimated: plate thickness (QR 6, thru 10, front 5 / 8 / 9 mm), boss and tab
radii, hanger outline.
"""

from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple


from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.interfaces import PlaneFace
from cadbuildr.foundation.library import Num, OneOf, part

from .. import _geom as G
from ..errors import BikeError
from ..interfaces import AxleMount
from ..materials import TUBE_MATERIALS, tube_material
from ..standards import FRONT_AXLES, REAR_AXLES, AxleStandard, front_axle, rear_axle

__all__ = ["Dropout", "dropout_outline"]


def _hull(points: Sequence[Tuple[float, float]]) -> list:
    pts = sorted(set((round(x, 6), round(y, 6)) for x, y in points))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def _circle(cx, cy, r, n=16):
    return [
        (cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n))
        for i in range(n)
    ]


def dropout_outline(tabs: Sequence[Tuple[float, float, float]], boss: float) -> list:
    """Convex outline (x, z) around a boss of radius ``boss`` at the axle and
    ``tabs`` = [(x, z, r)] stay tabs."""
    pts = _circle(0.0, 0.0, boss, 24)
    for x, z, r in tabs:
        pts += _circle(x, z, r, 16)
    return _hull(pts)


@part(
    category="Bikes/Dropouts",
    name="Dropout",
    standard="QR 130/135 (10 mm), 12x142, 12x148 Boost, track 120, front QR 100 / 12x100 / 15x110",
    configurations={
        "Rear QR 130 (drive)": dict(axle="QR130", side="drive"),
        "Rear 12x142 thru (drive)": dict(axle="12x142", side="drive"),
        "Rear 12x148 Boost (non-drive)": dict(axle="12x148", side="non-drive"),
        "Track end 120": dict(axle="Track120", side="drive"),
        "Front QR 100": dict(axle="QR100", side="non-drive"),
        "Front 15x110 Boost": dict(axle="15x110", side="non-drive"),
    },
    bom={
        "procurement": "buy",
        "material": "{material}",
        "part_number": "dropout-{axle}-{side}",
    },
)
class Dropout(Part):
    """One dropout plate with its real axle slot or bore.

    Args:
        axle: axle standard (rear QR130 / QR135 / 12x142 / 12x148 / Track120,
            front QR100 / 12x100 / 15x110).
        side: drive (right, hanger / threaded TA side) or non-drive (left, AxleMount).
        chainstay_angle: direction to the chainstay tab, degrees in the side
            plane (0 = forward, 90 = up).
        seatstay_angle: direction to the seat-stay (or fork-blade) tab.
        tab_length: axle centre to the stay tab centres.
        material: plate material.
    """

    def __init__(
        self,
        axle: OneOf[list(REAR_AXLES) + list(FRONT_AXLES)] = "QR130",
        side: OneOf[["drive", "non-drive"]] = "drive",
        chainstay_angle: Num(min=-30, max=60, step=0.5, unit="deg") = 9.0,
        seatstay_angle: Num(min=30, max=120, step=0.5, unit="deg") = 62.0,
        tab_length: Num(min=15, max=60, step=1) = 30.0,
        material: OneOf[list(TUBE_MATERIALS)] = "4130",
        stay_radii: Optional[Tuple[float, float]] = None,
        slot_angle: Optional[float] = None,
    ):
        front = axle in FRONT_AXLES
        std: AxleStandard = front_axle(axle) if front else rear_axle(axle)
        if side not in ("drive", "non-drive"):
            raise BikeError(f"side must be 'drive' or 'non-drive', got {side!r}")
        t = std.plate
        r_cs, r_ss = stay_radii or (9.0, 7.0)
        tabs = []
        for ang, r in ((chainstay_angle, r_cs), (seatstay_angle, r_ss)):
            a = math.radians(ang)
            tabs.append((tab_length * math.cos(a), tab_length * math.sin(a), r + 2.0))
            tabs.append(
                (
                    0.55 * tab_length * math.cos(a),
                    0.55 * tab_length * math.sin(a),
                    r + 2.0,
                )
            )
        boss = std.axle / 2.0 + 7.0
        outline = dropout_outline(tabs, boss)
        hanger = side == "drive" and not front and std.kind != "track"
        if hanger:
            # hanger tab below / behind the axle, M10 x 1 derailleur thread
            outline = _hull(outline + _circle(-8.0, -26.0, 9.0, 16))
        # plate in the X-Z plane, thickness along Y: sketch normal -Y, x = X => sketch (x, y) = (X, Z)
        G.extrude_polygon(
            self, (0, 0, 0), (0, -1, 0), (1, 0, 0), outline, -t / 2, t / 2
        )
        if std.kind == "thru":
            if side == "drive" and std.thread:
                d, p = (float(v) for v in std.thread[1:].split("x"))
                bore = d - 1.0825 * p  # cosmetic internal thread minor diameter
            else:
                bore = std.axle + 0.1
            G.extrude_circle(self, (0, 0, 0), (0, 1, 0), bore / 2.0, -t, t, cut=True)
        else:
            w = float(std.slot or std.axle)
            # slot from the axle centre out of the plate edge
            ang = (
                slot_angle
                if slot_angle is not None
                else (-80.0 if std.kind == "qr" else 180.0)
            )
            a = math.radians(ang)
            L = 4.0 * boss + 20.0
            ux, uz = math.cos(a), math.sin(a)
            nx, nz = -uz, ux
            hw = w / 2.0
            # arc from +n to -n around the back of the slot, then out along the slot
            arc = G.arc_points(
                0.0,
                0.0,
                hw,
                math.degrees(math.atan2(nz, nx)),
                math.degrees(math.atan2(nz, nx)) + 180.0,
                10,
            )
            slot = arc + [
                (-nx * hw + ux * L, -nz * hw + uz * L),
                (nx * hw + ux * L, nz * hw + uz * L),
            ]
            G.extrude_polygon(
                self, (0, 0, 0), (0, -1, 0), (1, 0, 0), slot, -t, t, cut=True
            )
        if hanger:
            G.extrude_circle(
                self,
                (-8.0, 0.0, -26.0),
                (0, 1, 0),
                (10.0 - 1.0825) / 2.0,
                -t,
                t,
                cut=True,
            )
            self.add_anchor(
                make_anchor("hanger", (-8.0, -t / 2.0, -26.0), z_axis=(0, -1, 0))
            )
        self.axle_std, self.side, self.plate = std, side, t
        self.axle_key = axle
        self.material_key = material
        self.area = G.poly_area(outline)
        self.volume = self.area * t
        self.add_anchor(make_anchor("axle", (0, 0, 0), z_axis=(0, 1, 0)))
        sgn = 1.0 if side == "non-drive" else -1.0  # inner face looks toward the hub
        fi = self.add_anchor(
            make_anchor("inner_face", (0, -sgn * t / 2.0, 0), z_axis=(0, -sgn, 0))
        )
        self.add_interface(PlaneFace(name="dropout_face"), fi)
        if side == "non-drive":
            hub = self.add_anchor(
                make_anchor(
                    "hub_centre", (0, -(std.spacing + t) / 2.0, 0), z_axis=(0, 1, 0)
                )
            )
            self.add_interface(AxleMount(axle=axle, spacing=std.spacing), hub)
        self.paint(tube_material(material).color)

    def __bom__(self) -> dict:
        m = tube_material(self.material_key)
        return {
            "procurement": "buy",
            "material": m.name,
            "mass_kg": round(m.mass_kg(self.volume), 4),
            "volume_mm3": round(self.volume),
            "mass_source": "computed",
            "extra": {"axle": self.axle_key, "side": self.side},
        }
