# Changelog

All notable changes to `cadbuildr-bikes` are listed here (Keep a Changelog
style, semantic versioning).

## [0.1.0] - 2026-11-28

### Added

- Frame geometry solver (`geometry.py`): stack, reach, head / seat angles,
  BB drop, chainstay, head-tube length (or solved for level axles), fork
  axle-to-crown and offset -> every frame node; trail, mechanical trail,
  wheel flop, wheelbase, front / rear centre, effective top tube, BB height,
  standover, ISO 4210-2 toe clearance and toe overlap. Presets: road,
  gravel, MTB hardtail, track, city.
- Tubes (`tubes.py`): straight-gauge, single / double-butted and tapered
  tubes with real stepped / tapered walls, true saddle mitres (also on
  non-intersecting axes), mitred elbows for bent stays; tube sets for 4130,
  Ti-3Al-2.5V and 6061-T6; `ButtedTube` catalogue item.
- Standard interface parts: `BottomBracketShell` (BSA 68 / 73 with
  cosmetic or modelled 1.370" x 24 thread, T47, BB86, BB92, PF30),
  `HeadTube` (SHIS EC34, ZS44, ZS44/EC44, ZS44/EC49, ZS44/ZS56), `Dropout`
  (QR 130 / 135, 12x142, 12x148 Boost, track 120, front QR 100 / 12x100 /
  15x110), `BrakeMountBoss` (flat 34 mm, post 74 mm, IS 51 mm),
  `WheelEnvelope` (ETRTO 622 / 584 / 559).
- Joints: `Lug` sleeves and `FilletBead` fillet-brazed beads.
- `RigidFork` (steerer, crown with SHIS crown-race seat, raked blades, fork
  ends, brake mounts).
- `BikeFrame` assembly: placement by anchors and interfaces (fork on a
  revolute `SteeringSeat`, wheels on `AxleMount`), `__checks__` clearance
  checks (tyre to chainstay >= 6 mm, seat stays, seat tube, bridge, down
  tube, crown, toe, heel), cut list with mitre angles / phase, BOM and mass.
- Demos: `LuggedSteelRoadFrame`, `HardtailMTBFrame` (Boost, tapered head tube).
