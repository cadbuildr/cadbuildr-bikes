"""cadbuildr-bikes: bicycle frames and components as code.

* :mod:`.geometry` — the frame geometry solver (stack / reach / angles /
  BB drop / chainstay / fork -> every frame node, trail, wheelbase, front
  centre, standover, toe clearance) and presets for road, gravel, MTB
  hardtail, track and city frames;
* :mod:`.tubes` — straight-gauge, butted and tapered tubes with real
  stepped / tapered walls, true saddle mitres, tube sets for 4130 steel,
  Ti-3Al-2.5V and 6061-T6;
* :mod:`.parts` — standard interfaces as parts: BB shells (BSA 68 / 73, T47,
  BB86 / BB92, PF30), SHIS head tubes (EC34, ZS44, ZS44/ZS56, ZS44/EC49,
  ZS44/EC44), dropouts (QR 130 / 135, 12x142, 12x148 Boost, track, front),
  flat / post / IS brake mounts, ETRTO wheel envelopes;
* :mod:`.joints` — lugs (real sleeves) and fillet-brazed beads;
* :mod:`.fork` — a rigid steel fork (steerer, crown, raked blades, ends);
* :class:`BikeFrame` — all of it assembled, with clearance checks in
  ``__checks__`` and the cut list / BOM / mass.

Mates use the bike interfaces of :mod:`.interfaces` (``SteeringSeat`` /
``CrownRace``, ``AxleMount`` / ``HubAxle``, ``BBShellBore``,
``SeatpostBore``, ``BrakeMount``).
"""

from . import interfaces  # noqa: F401  (registers the bike mate rules)
from .demos import HardtailMTBFrame, LuggedSteelRoadFrame
from .errors import (
    BikeError,
    ButtingError,
    GeometryError,
    IncompatibleStandard,
    MitreError,
    UnknownStandard,
)
from .fork import ForkBlade, ForkCrown, RigidFork, add_fork, fork_layout
from .frame import CONSTRUCTIONS, MIN_TYRE_CLEARANCE, BikeFrame, frame_configurations
from .geometry import (
    FORMULAS,
    PRESETS,
    FrameGeometry,
    SolvedGeometry,
    frame_geometry,
    solve,
)
from .interfaces import (
    AxleMount,
    BBShellBore,
    BottomBracket,
    BrakeCaliper,
    BrakeMount,
    CrownRace,
    HubAxle,
    Seatpost,
    SeatpostBore,
    SteeringSeat,
)
from .joints import Branch, FilletBead, Junction, Lug, fillet_section_area
from .materials import TUBE_MATERIALS, TubeMaterial, tube_material
from .parts import BottomBracketShell, BrakeMountBoss, Dropout, HeadTube, WheelEnvelope
from .standards import (
    BB_SHELLS,
    BRAKE_MOUNTS,
    FRONT_AXLES,
    HEAD_TUBES,
    REAR_AXLES,
    SEATPOSTS,
    WHEEL_SIZES,
    check_fork_fits,
    tyre_outer_radius,
)
from .tubes import (
    TUBESETS,
    ButtedTube,
    Cope,
    FrameTube,
    TubeSet,
    TubeSpec,
    cope_curve,
    tubeset,
)

LIBRARY_ID = "bikes"
LIBRARY_NAME = "Bikes"
LIBRARY_TAB = "Bikes"

TOOLBAR = {
    "tab": LIBRARY_TAB,
    "sections": [
        {
            "id": "frames",
            "label": "Frames",
            "items": ["BikeFrame", "LuggedSteelRoadFrame", "HardtailMTBFrame"],
        },
        {"id": "forks", "label": "Forks", "items": ["RigidFork"]},
        {
            "id": "interfaces",
            "label": "Standard interfaces",
            "items": ["BottomBracketShell", "HeadTube", "Dropout", "BrakeMountBoss"],
        },
        {
            "id": "tubes",
            "label": "Tubes and wheels",
            "items": ["ButtedTube", "WheelEnvelope"],
        },
    ],
}

__all__ = [
    "AxleMount",
    "BBShellBore",
    "BB_SHELLS",
    "BRAKE_MOUNTS",
    "BikeError",
    "BikeFrame",
    "BottomBracket",
    "BottomBracketShell",
    "BrakeCaliper",
    "BrakeMount",
    "BrakeMountBoss",
    "Branch",
    "ButtedTube",
    "ButtingError",
    "CONSTRUCTIONS",
    "Cope",
    "CrownRace",
    "Dropout",
    "FORMULAS",
    "FRONT_AXLES",
    "FilletBead",
    "ForkBlade",
    "ForkCrown",
    "FrameGeometry",
    "FrameTube",
    "GeometryError",
    "HEAD_TUBES",
    "HardtailMTBFrame",
    "HeadTube",
    "HubAxle",
    "IncompatibleStandard",
    "Junction",
    "Lug",
    "LuggedSteelRoadFrame",
    "MIN_TYRE_CLEARANCE",
    "MitreError",
    "PRESETS",
    "REAR_AXLES",
    "RigidFork",
    "SEATPOSTS",
    "Seatpost",
    "SeatpostBore",
    "SolvedGeometry",
    "SteeringSeat",
    "TUBESETS",
    "TUBE_MATERIALS",
    "TubeMaterial",
    "TubeSet",
    "TubeSpec",
    "UnknownStandard",
    "WHEEL_SIZES",
    "WheelEnvelope",
    "add_fork",
    "check_fork_fits",
    "cope_curve",
    "fillet_section_area",
    "fork_layout",
    "frame_configurations",
    "frame_geometry",
    "solve",
    "tube_material",
    "tubeset",
    "tyre_outer_radius",
]
