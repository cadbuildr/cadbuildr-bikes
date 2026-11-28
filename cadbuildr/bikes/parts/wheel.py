"""Wheel envelopes: ETRTO tyre (torus section) on its rim, the hub with its
flanges at their real spacing, and an optional disc-rotor band.

This is a keep-out **envelope** (named so): spokes and tread are not
modelled, the tyre is a solid torus. It is what frame / fork clearance
checks use. Sizes: ETRTO / ISO 5775-1 bead seat diameters 622 (700C / 29"),
584 (650B / 27.5"), 559 (26"); a ``width``-``bsd`` tyre's section is taken
as a circle of diameter ``width`` standing on the bead seat (height =
width — Estimated; real tyres are 0.85-1.0 x width tall depending on the
rim). Rim: internal width (*Estimated* by tyre width: 19 / 21 / 25 / 30 mm),
6 mm hook height (*Estimated*, ISO 5775-2 hook rims), 22 mm deep
(*Estimated*), hollow box section with 1.2 mm walls. Hub: the axle
standard's O.L.D., flange offsets and diameters (``standards.REAR_AXLES``
/ ``FRONT_AXLES``, flange data *Estimated*). Rotor: 1.8 mm thick
(typical Shimano / SRAM rotors), the band's inner edge 16 mm inside the
rotor radius (*Estimated*), on the hub's left side ``rotor_face`` mm
inboard of the locknut face (*Estimated*).

Local coordinates: hub axis +Z (to the bike's left), origin at the hub
centre. Anchors: ``hub_centre`` (``HubAxle(axle, spacing)``),
``locknut_left`` / ``locknut_right`` (``PlaneFace``), ``rotor`` (rotor
mid-plane at the axis).
"""

from __future__ import annotations

import math

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.interfaces import PlaneFace
from cadbuildr.foundation.library import Num, OneOf, part

from .. import _geom as G
from ..errors import BikeError
from ..interfaces import HubAxle
from ..standards import (
    FRONT_AXLES,
    REAR_AXLES,
    WHEEL_SIZES,
    front_axle,
    rear_axle,
    tyre_outer_radius,
)

__all__ = ["WheelEnvelope", "rim_inner_width"]

ROTOR_T = 1.8


def rim_inner_width(tyre_width: float) -> float:
    """Estimated rim internal width for a tyre (ETRTO recommends roughly
    1.4-2.2 x the inner width for a tyre width)."""
    w = float(tyre_width)
    return 19.0 if w < 28 else 21.0 if w < 35 else 25.0 if w < 50 else 30.0


@part(
    category="Bikes/Wheels",
    name="Wheel envelope (ETRTO)",
    standard="ETRTO / ISO 5775-1 (622, 584, 559)",
    configurations={
        "700 x 28 road (QR130)": dict(bsd="622", tyre_width=28, axle="QR130"),
        "700 x 40 gravel (12x142)": dict(
            bsd="622", tyre_width=40, axle="12x142", rotor=160
        ),
        "29 x 2.25 MTB (12x148)": dict(
            bsd="622", tyre_width=57, axle="12x148", rotor=180
        ),
        "27.5 x 2.3 MTB front (15x110)": dict(
            bsd="584", tyre_width=58, axle="15x110", rotor=180
        ),
        "26 x 2.1 (QR135)": dict(bsd="559", tyre_width=53, axle="QR135", rotor=160),
        "700 x 28 front (QR100)": dict(bsd="622", tyre_width=28, axle="QR100"),
    },
)
class WheelEnvelope(Part):
    """A wheel keep-out envelope: tyre torus, hollow rim, hub and rotor band.

    Args:
        bsd: ETRTO bead seat diameter.
        tyre_width: ETRTO tyre width.
        axle: hub / axle standard.
        rotor: disc rotor diameter (0 = rim brake, no rotor).
    """

    def __init__(
        self,
        bsd: OneOf[list(WHEEL_SIZES)] = "622",
        tyre_width: Num(min=18, max=80, step=1) = 28.0,
        axle: OneOf[list(REAR_AXLES) + list(FRONT_AXLES)] = "QR130",
        rotor: OneOf[[0, 140, 160, 180, 203]] = 0,
    ):
        b = float(WHEEL_SIZES[str(bsd)]) if str(bsd) in WHEEL_SIZES else None
        if b is None:
            raise BikeError(f"bsd must be one of {list(WHEEL_SIZES)}, got {bsd!r}")
        std = front_axle(axle) if axle in FRONT_AXLES else rear_axle(axle)
        w = float(tyre_width)
        R = tyre_outer_radius(b, w)
        rb = b / 2.0
        # tyre: circle of diameter w standing on the bead seat
        rc = R - w / 2.0
        tyre = [
            (
                rc + (w / 2) * math.cos(2 * math.pi * i / 48),
                (w / 2) * math.sin(2 * math.pi * i / 48),
            )
            for i in range(48)
        ]
        G.lathe(self, (0, 0, 0), (0, 0, 1), tyre, radial=(1, 0, 0))
        # rim: hollow box section, hooks 6 mm above the bead seat
        wi = rim_inner_width(w)
        wo, wall, depth, hook = wi + 2 * 2.2, 1.2, 22.0, 6.0
        outer = [
            (rb + hook, -wo / 2),
            (rb + hook, -wi / 2),
            (rb, -wi / 2),
            (rb, wi / 2),
            (rb + hook, wi / 2),
            (rb + hook, wo / 2),
            (rb - depth, wo / 2 - 3),
            (rb - depth, -wo / 2 + 3),
        ]
        G.lathe(self, (0, 0, 0), (0, 0, 1), outer, radial=(1, 0, 0))
        inner = [
            (rb - wall, -wo / 2 + wall),
            (rb - wall, wo / 2 - wall),
            (rb - depth + wall, wo / 2 - 3 - wall),
            (rb - depth + wall, -wo / 2 + 3 + wall),
        ]
        G.lathe(self, (0, 0, 0), (0, 0, 1), inner, radial=(1, 0, 0), cut=True)
        # hub: barrel + flanges + axle end caps to the locknut faces
        half = std.spacing / 2.0
        fl, fr, dl, dr = std.flanges
        if fl >= half or fr >= half:
            raise BikeError(
                f"{axle}: flange offsets {fl}/{fr} outside the {std.spacing} mm O.L.D."
            )
        ra = std.axle / 2.0
        hub = [
            (ra + 0.2, -half),
            (ra + 5.5, -half),
            (ra + 5.5, -fl - 6),
            (13.0, -fl - 6),
            (13.0, -fl - 1.5),
            (dl / 2, -fl - 1.5),
            (dl / 2, -fl + 1.5),
            (12.0, -fl + 1.5),
            (12.0, fr - 1.5),
            (dr / 2, fr - 1.5),
            (dr / 2, fr + 1.5),
            (13.0, fr + 1.5),
            (13.0, fr + 6),
            (ra + 5.5, fr + 6),
            (ra + 5.5, half),
            (ra + 0.2, half),
        ]
        # local +Z is the bike's left: the left flange is at +fl
        hub = [(r, -t) for r, t in hub]
        G.lathe(self, (0, 0, 0), (0, 0, 1), hub, radial=(1, 0, 0))
        self.rotor = int(rotor)
        rotor_z = None
        if self.rotor:
            rr = self.rotor / 2.0
            rotor_z = half - std.rotor_face - ROTOR_T / 2.0
            band = [
                (rr - 16.0, rotor_z - ROTOR_T / 2),
                (rr, rotor_z - ROTOR_T / 2),
                (rr, rotor_z + ROTOR_T / 2),
                (rr - 16.0, rotor_z + ROTOR_T / 2),
            ]
            G.lathe(self, (0, 0, 0), (0, 0, 1), band, radial=(1, 0, 0))
            spider = [
                (14.0, rotor_z - 1.5),
                (rr - 15.0, rotor_z - 1.5),
                (rr - 15.0, rotor_z + 1.5),
                (14.0, rotor_z + 1.5),
            ]
            G.lathe(self, (0, 0, 0), (0, 0, 1), spider, radial=(1, 0, 0))
        self.bsd, self.tyre_width, self.radius, self.axle_key = int(b), w, R, axle
        self.rim_inner, self.rotor_plane, self.spacing = wi, rotor_z, std.spacing
        self.flanges = (fl, fr)
        self.tyre_name = f"{w:g}-{int(b)}"
        h = self.add_anchor(make_anchor("hub_centre", (0, 0, 0)))
        self.add_interface(HubAxle(axle=axle, spacing=std.spacing), h)
        ll = self.add_anchor(make_anchor("locknut_left", (0, 0, half)))
        lr = self.add_anchor(make_anchor("locknut_right", (0, 0, -half), z_down=True))
        self.add_interface(PlaneFace(name="locknut"), ll)
        self.add_interface(PlaneFace(name="locknut"), lr)
        if rotor_z is not None:
            self.add_anchor(make_anchor("rotor", (0, 0, rotor_z)))
        self.paint("#2b2b2b")
