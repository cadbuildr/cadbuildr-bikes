"""Demo frames.

* :class:`LuggedSteelRoadFrame` — a classic lugged steel road frame:
  oversize 4130 tubes (28.6 / 31.8 / 28.6, 0.8/0.5/0.8 butted) in cast
  lugs, BSA 68 shell, straight 1-1/8" EC34 head tube, 130 mm QR dropouts,
  rim-brake bridge, 27.2 mm post, 700 x 25 tyres, rigid steel fork.
* :class:`HardtailMTBFrame` — a steel 29" hardtail: 4130 MTB tubes (31.8 /
  34.9 / 34.9), tapered ZS44/ZS56 head tube and tapered steerer, BSA 73
  shell, 12 x 148 Boost thru-axle dropouts, post-mount 180 brakes, 31.6 mm
  dropper-size post, 29 x 2.25 tyres, a suspension-corrected rigid fork
  (505 mm axle-to-crown, 15 x 110 Boost). Bent (kinked) stays clear the tyre.
"""

from __future__ import annotations

from cadbuildr.foundation.library import Num, OneOf, assembly

from .frame import BikeFrame, frame_configurations

__all__ = ["HardtailMTBFrame", "LuggedSteelRoadFrame"]


@assembly(category="Bikes/Demos", name="Lugged steel road frame")
class LuggedSteelRoadFrame(BikeFrame):
    """Classic lugged steel road frame (see the module docstring).

    Args:
        tyre_width: 700C tyre width.
        wheels: add the wheel envelopes.
    """

    def __init__(
        self, tyre_width: Num(min=20, max=30, step=1) = 25.0, wheels: bool = True
    ):
        cfg = dict(frame_configurations()["road"])
        cfg.update(
            tubeset="steel_oversize",
            construction="lugged",
            bb="BSA68",
            head_tube="EC34/EC34",
            rear_axle="QR130",
            front_axle="QR100",
            brake="rim",
            seatpost="27.2",
            tyre_width=float(tyre_width),
            wheels=wheels,
            top_tube_slope=0.0,
        )
        super().__init__(**cfg)


@assembly(category="Bikes/Demos", name="Steel hardtail MTB frame (Boost)")
class HardtailMTBFrame(BikeFrame):
    """Steel 29" hardtail, Boost 148, tapered head tube (see the module docstring).

    Args:
        tyre_width: 29" tyre width.
        brake: post (180 mm rotor) or IS (160 mm) mount.
        wheels: add the wheel envelopes.
    """

    def __init__(
        self,
        tyre_width: Num(min=45, max=66, step=1) = 57.0,
        brake: OneOf[["post", "IS"]] = "post",
        wheels: bool = True,
    ):
        cfg = dict(frame_configurations()["mtb_hardtail"])
        cfg.update(
            tubeset="steel_mtb",
            construction="tig",
            bb="BSA73",
            head_tube="ZS44/ZS56",
            rear_axle="12x148",
            front_axle="15x110",
            brake=brake,
            rotor=180 if brake == "post" else 160,
            seatpost="31.6",
            tyre_width=float(tyre_width),
            wheels=wheels,
        )
        super().__init__(**cfg)
