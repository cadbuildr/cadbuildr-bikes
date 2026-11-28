---
name: cadbuildr-bikes
description: Design bicycle frames with cadbuildr.bikes — a stack/reach geometry solver (trail, wheelbase, front centre, standover, toe clearance) with road / gravel / MTB hardtail / track / city presets, butted and tapered tube sets (4130, Ti 3Al-2.5V, 6061) with true saddle mitres, BB shells (BSA 68/73, T47, BB86, BB92, PF30), SHIS head tubes (EC34, ZS44, tapered ZS44/ZS56, ZS44/EC49), QR / thru-axle / Boost dropouts, flat / post / IS brake mounts, lugged and fillet-brazed joints, a rigid steel fork, ETRTO wheel envelopes, tyre / toe / heel clearance checks and a cut list / BOM.
---

# cadbuildr-bikes

Use it for anything with a **bicycle frame or fork**. Never place frame tubes
by hand, never guess a head-tube bore or a dropout spacing: the library
solves the nodes from the geometry and builds every interface from its
standard. Needs `cadbuildr-foundation`, `cadbuildr-stdlib`.

```python
from cadbuildr.foundation import show
from cadbuildr.bikes import BikeFrame, frame_configurations

frame = BikeFrame(**frame_configurations()["gravel"])     # or road / mtb_hardtail / track / city
print([i for i in frame.check() if i["severity"] != "info"])   # [] = clears and fits
show(frame)
```

## Geometry first

```python
from cadbuildr.bikes import frame_geometry, FrameGeometry, FORMULAS
g = frame_geometry("road", head_angle=73, tyre_width=30)   # preset + overrides
s = g.solve(lower_stack=11.5)       # lower headset cup stack (BikeFrame takes it from the head tube)
s.nodes["front_axle"], s.derived["trail"], s.derived["standover"], s.head_tube_length
print(s.report()); FORMULAS["trail"]
```

`head_tube_length=None` (BikeFrame: `0`) solves it so both axles are level;
a given length that pitches the frame is reported as `bikes.geometry.level`.

## BikeFrame inputs

Geometry: `stack, reach, head_angle, seat_angle, bb_drop, chainstay,
head_tube_length, fork_length (axle-to-crown), fork_offset, top_tube_slope,
seat_tube_length, wheel ("622"/"584"/"559"), tyre_width, crank_length`.
Standards: `tubeset` (`steel_standard`, `steel_oversize`, `steel_xl`,
`steel_mtb`, `ti_3al25v`, `al_6061`), `construction` (`tig` / `lugged` /
`fillet`), `bb` (`BSA68`, `BSA73`, `T47-68`, `T47-86`, `BB86`, `BB92`,
`PF30-68`, `PF30-73`), `head_tube` (`EC34/EC34`, `ZS44/ZS44`, `ZS44/EC44`,
`ZS44/EC49`, `ZS44/ZS56`), `rear_axle` (`QR130`, `QR135`, `12x142`,
`12x148`, `Track120`), `front_axle` (`QR100`, `12x100`, `15x110`), `brake`
(`rim`, `none`, `flat`, `post`, `IS`), `rotor`, `seatpost` (`27.2`, `30.9`,
`31.6`), `fork`, `wheels`, `stay_bend`.

Tapered head tubes give a tapered steerer automatically; a tapered fork in a
straight head tube raises `IncompatibleStandard`. A tube bigger than the
tube it meets raises `MitreError` (e.g. a 38.1 mm 6061 down tube on an EC34
head tube: use a 44 mm head tube).

## Results

```python
frame.solved.derived              # trail, wheelbase, front_centre, standover, toe_clearance...
frame.clearances()                # tyre_chainstay (>= 6 mm), tyre_seatstay, tyre_crown, toe, heel...
frame.cut_list()                  # per tube: designation, butts, centreline, cut_length, mitre_a/b, mitre_phase, mass
print(frame.cut_list_table())
frame.bom(); frame.mass()         # {"frame": kg, "fork": kg, "total": kg}
frame.tubes["top_tube"], frame.head_tube, frame.shell, frame.dropouts["left"], frame.fork_parts["crown"]
```

Checks (`frame.check()`, `show_dag(frame)["checks"]`): `bikes.clearance.tyre_chainstay`
(error < 6 mm), `tyre_seatstay` / `tyre_seat_tube` / `tyre_bridge` /
`tyre_down_tube` / `tyre_crown` (warning < 6 mm), `toe` (warning < 89 mm,
ISO 4210-2 4.13.2.2), `toe_overlap` (info), `heel` (warning).
`stay_bend=True` (default) kinks a stay outward with a mitred elbow when a
straight one would pass within 7 mm of the tyre.

## Parts on their own

```python
from cadbuildr.bikes import (BottomBracketShell, HeadTube, Dropout, BrakeMountBoss,
                             WheelEnvelope, ButtedTube, RigidFork)
BottomBracketShell("BSA68", thread="modelled")    # 1.370" x 24, LH drive side; "cosmetic" = bore at minor
HeadTube("ZS44/ZS56", length=120)                 # anchor "steering" carries SteeringSeat
Dropout("12x148", side="non-drive")               # "hub_centre" carries AxleMount(axle, spacing)
BrakeMountBoss("post", rotor=180)                 # bolt_0/bolt_1 74 mm apart, "face" = BrakeMount
WheelEnvelope("622", 57, "12x148", rotor=180)     # "hub_centre" = HubAxle
ButtedTube(od=31.8, butt_wall=0.8, centre_wall=0.5, length=650, butt_a=120, butt_b=140)
RigidFork(fork_length=395, offset=50, steerer="1-1/8-1.5", axle="12x100", brake="flat")
```

Mate by interface: `asm.connect(wheel.interface("hub_centre"), dropout.interface("hub_centre"))`
(revolute, same axle standard), `asm.connect(crown.interface("crown_race"),
head_tube.interface("steering"))` (revolute steering; the crown race code must
fit the lower cup).

## Joints

`construction="lugged"` adds a `Lug` per junction (head top / bottom, seat,
BB: sleeves bored to the tube ODs + 0.05 mm braze gap, tapered points);
`"fillet"` adds a `FilletBead` (6 mm brass fillet) per tube end;
`"tig"` leaves plain mitres. Lug points are rotational tapers and fillet
beads lathed flares — say so if the user needs exact shorelines.
