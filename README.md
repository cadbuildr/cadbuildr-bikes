# cadbuildr-bikes

## Summary

Bicycle frames and components as code: a stack/reach geometry solver, butted
tube sets with true saddle mitres, BB shells, SHIS head tubes, dropouts, brake
mounts, lugs, a rigid fork, ETRTO wheel envelopes, clearance checks and a cut list.

## Contents

`pip install cadbuildr-bikes`, `import cadbuildr.bikes`, library id `bikes`.
Give it the numbers a frame builder works from — stack, reach, head and seat
angles, BB drop, chainstay, fork axle-to-crown and offset — and it solves
every frame node, builds the mitred tubes and the standard interfaces around
them, and checks that the tyres, toes and heels clear.

- **Geometry solver** (`geometry.py`): nodes and derived values — trail
  `(R cos h - offset) / sin h`, mechanical trail, wheel flop, wheelbase,
  front / rear centre, effective top tube, BB height, standover, ISO 4210-2
  toe clearance; the head tube is solved for level axles unless you give
  it. `FORMULAS` lists every formula. Presets `road`, `gravel`,
  `mtb_hardtail`, `track`, `city`.
- **Tubes** (`tubes.py`): straight-gauge, butted (wall steps over a taper)
  and tapered tubes, hollow, mitred with true saddle cuts (the host's outer
  solid is cut from the branch, as a notcher does); bent stays are mitred
  elbows. Tube sets: steel 25.4 / 28.6 / 31.8 / 34.9 oversize sizes, Ti
  3Al-2.5V, 6061-T6.
- **Standard interfaces**, each a separate part: `BottomBracketShell`
  (BSA 68 / 73 1.370" x 24 cosmetic or modelled thread, T47, BB86 / BB92,
  PF30), `HeadTube` (SHIS EC34/EC34, ZS44/ZS44, tapered ZS44/ZS56,
  ZS44/EC49, ZS44/EC44), `Dropout` (QR 130 / 135, 12x142, 12x148 Boost,
  track 120, front QR 100 / 12x100 / 15x110), seat tube bores for 27.2 /
  30.9 / 31.6 posts, `BrakeMountBoss` (flat 34 mm, post 74 mm, IS 51 mm).
- **Joints**: `Lug` (real sleeves with points and windows) and
  `FilletBead` (brass fillet, trimmed by the tubes); TIG = plain mitres.
- **Fork**: `RigidFork` — tapered or straight steerer, crown with the SHIS
  crown-race seat, raked blades (bend solved for the offset), fork ends,
  brake mount.
- **Wheels**: `WheelEnvelope` — ETRTO 622 / 584 / 559 tyre torus, hollow rim,
  hub flanges at their spacing, rotor band (a keep-out envelope).
- **Frame**: `BikeFrame` puts it together by anchors and interfaces (fork
  on the head tube's `SteeringSeat`, wheels on the dropouts' `AxleMount`),
  `__checks__` reports tyre-to-chainstay < 6 mm, other tyre gaps, toe and
  heel clearance; `cut_list()` (lengths, mitre angles and phase per joint),
  `bom()`, `mass()` from the real walls and densities (4130 7.85, Ti
  4.48, 6061 2.70 g/cm3).
- **Demos**: `LuggedSteelRoadFrame`, `HardtailMTBFrame`.

```python
from cadbuildr.foundation import show
from cadbuildr.bikes import BikeFrame, HardtailMTBFrame, frame_geometry

print(frame_geometry("road").solve().report())     # trail, wheelbase, front centre, standover...
frame = HardtailMTBFrame()                           # Boost 148, ZS44/ZS56, post mount, 29 x 2.25
assert [i for i in frame.check() if i["severity"] == "error"] == []
print(frame.cut_list_table()); print(frame.mass())
show(frame)
```

```bash
python -m cadbuildr.foundation.library manifest cadbuildr.bikes
echo '{"item": "bikes:BikeFrame", "inputs": {"head_angle": 71, "tyre_width": 35}}' | python -m cadbuildr.foundation.library eval
```

Standards and sources are cited in each module's docstring
(`standards.py` has the table): Park Tool BB and SHIS references, Sheldon
Brown BB / spacing pages, SRAM GEN.0000000005232 and Shimano disc-brake
mounting standards, ETRTO / ISO 5775-1, ISO 4210-2 4.13.2.2, ASM material
datasheets. Values marked *Estimated* (tube gauges and butt lengths, shell
and head-tube ODs, plate thicknesses, hub flanges, lug and fillet sizes)
are typical practice, not a standard.

Simplifications (what would fix them): lug points are rotational tapers,
not cut shorelines (needs a wrap / project-onto-surface cut); the fillet
bead is a lathed flare, not a rolling-ball blend (needs a kernel fillet
across two bodies); stays and blades are round, not ovalised (needs lofted
sections); bent stays are mitred elbows, not smooth bends; tube walls are
not vented / drilled where a branch enters the host; the tyre height is
taken equal to its width; brake-mount positions other than the flat-mount
dimension B are estimated.

Agent recipes: [`SKILL.md`](SKILL.md) (mirror:
`threepointo/skills/libraries/cadbuildr_bikes.md`). Content plan:
`docs/specs/plan_library-content_00003/packages/bikes.md`.

## Tags

cad, python, library, bicycle, frame-building, geometry, tubing, lugs, headset, bottom-bracket

## Status

yellow

## Guidelines

- Every dimension comes from `standards.py` (cited) or is marked Estimated in its docstring.
- Place parts by anchors and interfaces (`ground` at solved nodes, `connect`), never transforms.
- Checks live in `__checks__` (never override `check()`), computed from the solved geometry.
- Fail with named errors (GeometryError, MitreError, ButtingError, IncompatibleStandard).
- Stay self-contained (foundation, stdlib, numpy only) so the package can move to its own repo.

## Dependencies

### Upstream

- `cadbuildr-foundation` (configurables, interfaces, anchors, checks, ops)
- `cadbuildr-stdlib` (materials, M5 / M6 thread and clearance sizes, ISO thread profile)

### Downstream

- None yet (planned: cargo / e-bike frames, racks, component envelopes).
