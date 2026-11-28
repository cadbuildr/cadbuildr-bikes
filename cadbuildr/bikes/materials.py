"""Frame tube materials: density, stiffness and strength for mass and BOM.

Sources:

* AISI 4130 chromoly (normalised): density 7.85 g/cm3, E 205 GPa, yield
  460 MPa, UTS 560 MPa — ASM Aerospace Specification Metals datasheet
  "AISI 4130 Steel, normalized at 870 C" (asm.matweb.com). Reynolds quotes
  7.78 g/cm3 for its heat-treated 4130 (725) tubing.
* Ti-3Al-2.5V (ASTM B338 Grade 9) cold-worked stress-relieved tubing:
  density 4.48 g/cm3, E 100 GPa, yield 725 MPa, UTS 860 MPa — ASM
  datasheet "Titanium Ti-3Al-2.5V (Grade 9), CWSR" (asm.matweb.com).
* Aluminium 6061-T6: density 2.70 g/cm3, E 68.9 GPa, yield 276 MPa, UTS
  310 MPa — taken from ``cadbuildr.stdlib.standards.material("6061_t6")``
  (ASM datasheet "Aluminum 6061-T6").
* Brass brazing filler (CuZn40, e.g. EN ISO 17672 CuZn40SnSi / "bronze"
  rod): density 8.4 g/cm3 — Estimated (typical of 60/40 brass).
* Silver braze (Ag 56 %, EN ISO 17672 Ag156): 9.5 g/cm3 — Estimated.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict

from .errors import UnknownStandard

__all__ = ["TUBE_MATERIALS", "FILLERS", "TubeMaterial", "tube_material"]


@dataclass(frozen=True)
class TubeMaterial:
    """A frame tube alloy. Units: density kg/m3, E GPa, strengths MPa."""

    key: str
    name: str
    density: float
    E: float
    yield_mpa: float
    uts_mpa: float
    color: str
    source: str

    def mass_kg(self, volume_mm3: float) -> float:
        return float(volume_mm3) * 1e-9 * self.density


def _al6061() -> TubeMaterial:
    from cadbuildr.stdlib.standards import material

    m = material("6061_t6")
    return TubeMaterial(
        "al6061",
        "Aluminium 6061-T6",
        m.density,
        m.E,
        m.yield_mpa,
        m.uts_mpa,
        "#c7ccd1",
        "cadbuildr.stdlib.standards.material('6061_t6') (ASM 6061-T6)",
    )


TUBE_MATERIALS: Dict[str, TubeMaterial] = {
    "4130": TubeMaterial(
        "4130",
        "AISI 4130 chromoly steel",
        7850.0,
        205.0,
        460.0,
        560.0,
        "#5b6770",
        "ASM AISI 4130 normalised datasheet",
    ),
    "ti3al25v": TubeMaterial(
        "ti3al25v",
        "Titanium Ti-3Al-2.5V (Grade 9, CWSR)",
        4480.0,
        100.0,
        725.0,
        860.0,
        "#9a9ea3",
        "ASM Ti-3Al-2.5V Grade 9 CWSR datasheet; ASTM B338",
    ),
    "al6061": _al6061(),
}

FILLERS: Dict[str, float] = {"brass": 8400.0, "silver": 9500.0}  # kg/m3, Estimated


def tube_material(key: str) -> TubeMaterial:
    """``"4130"``, ``"ti3al25v"`` or ``"al6061"`` (aliases: steel, titanium, aluminium)."""
    aliases = {
        "steel": "4130",
        "chromoly": "4130",
        "crmo": "4130",
        "titanium": "ti3al25v",
        "ti": "ti3al25v",
        "3al2.5v": "ti3al25v",
        "aluminium": "al6061",
        "aluminum": "al6061",
        "6061": "al6061",
    }
    k = aliases.get(str(key).lower(), str(key).lower())
    if k not in TUBE_MATERIALS:
        raise UnknownStandard("tube material", key, TUBE_MATERIALS)
    return TUBE_MATERIALS[k]
