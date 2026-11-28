"""Frame geometry solver: stack / reach / angles -> every frame node and the
derived numbers riders compare (trail, wheelbase, front centre, standover).

Coordinates (the frame's own): origin at the bottom-bracket centre, +X
forward, +Y to the rider's left, +Z up, the frame's mid-plane is Y = 0,
the bike stands level (both axles at the BB-drop height above the BB, so
the ground is at ``bb_drop - rear tyre radius``).

Definitions and formulas (side view, h = head angle, a = seat angle, both
from the horizontal; d = (cos h, -sin h) is the steering axis pointing
down, n = (sin h, cos h) its forward normal):

* head-tube top centre ``HT_top = (reach, stack)`` (stack / reach as
  defined by Cervelo / the industry: from the BB centre to the top centre
  of the head tube, vertical / horizontal);
* ``HT_bottom = HT_top + L_ht d``; crown race seat ``C = HT_bottom +
  lower_stack d`` (the lower headset cup's stack);
* fork: axle-to-crown ``A`` is the straight distance crown-race seat to
  axle and the offset ``o`` is perpendicular to the steering axis, so
  ``front_axle = C + sqrt(A^2 - o^2) d + o n``;
* rear axle ``(-sqrt(cs^2 - drop^2), drop)`` (chainstay length is
  BB centre to rear axle, straight);
* trail ``T = (R cos h - o) / sin h`` with R the front tyre outer radius
  (Wikipedia, "Bicycle and motorcycle geometry", section Trail; Wilson &
  Papadopoulos, *Bicycling Science*, 3rd ed., ch. 8); mechanical trail
  ``T sin h``; wheel flop ``T sin h cos h``;
* wheelbase = front axle X - rear axle X; front centre = front axle X
  (horizontal, BB to front axle), rear centre = -rear axle X;
* effective (horizontal) top tube ``ETT = reach + stack / tan a``;
* BB height = R_rear - drop; standover = height of the top of the top
  tube above the ground at the top tube's mid point;
* toe clearance: ISO 4210-2:2023 clause 4.13.2.2 method — forward and
  parallel to the bike's axis from the pedal-axle centre (crank forward,
  horizontal) to the arc swept by the front tyre (taken straight ahead in
  side view; the standard asks for any steering angle). Requirement 100 mm
  without foot retention, 89 mm with (values as tabulated by BikeCAD's ISO
  toe-clearance tool, bikecad.ca/iso_toe_clearance).

When ``head_tube_length`` is None it is solved so the front axle is level
with the rear one; when it is given and the axles are not level the
solution reports the pitch as an issue.

Presets (``PRESETS``) are representative sizes, *Estimated* from
published geometry of current production frames of each type (a 56 cm
road endurance frame, a 56 cm gravel frame, a size-L 29" hardtail with a
100 mm-travel-corrected rigid fork, a 55 cm track frame, a size-M city
bike); they are starting points, not a manufacturer's chart.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field, replace
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from .errors import GeometryError, UnknownStandard
from .standards import tyre_outer_radius

__all__ = [
    "FORMULAS",
    "PRESETS",
    "FrameGeometry",
    "SolvedGeometry",
    "frame_geometry",
    "solve",
]

Vec = Tuple[float, float, float]

FORMULAS: Dict[str, str] = {
    "trail": "(R_front*cos(h) - offset) / sin(h)  [Wikipedia: Bicycle and motorcycle geometry]",
    "mechanical_trail": "trail * sin(h)",
    "wheel_flop": "trail * sin(h) * cos(h)",
    "wheelbase": "front_axle.x - rear_axle.x",
    "front_centre": "front_axle.x - bb.x (horizontal)",
    "front_centre_direct": "|front_axle - bb|",
    "rear_centre": "bb.x - rear_axle.x (horizontal)",
    "effective_top_tube": "reach + stack / tan(a)",
    "bb_height": "R_rear - bb_drop",
    "standover": "z(top of top tube at its mid point) - z(ground)",
    "toe_clearance": "x(front tyre arc at pedal height) - crank  [ISO 4210-2 4.13.2.2]",
    "head_tube_length (solved)": "(stack - drop + offset*cos(h)) / sin(h) - lower_stack - sqrt(A^2 - offset^2)",
}


@dataclass(frozen=True)
class FrameGeometry:
    """The designer's inputs (mm, degrees).

    Args:
        stack, reach: BB centre to head-tube top centre, vertical / horizontal.
        head_angle, seat_angle: from the horizontal.
        bb_drop: rear-axle height above the BB centre.
        chainstay: BB centre to rear axle, straight.
        head_tube_length: along the steering axis; None = solve for level axles.
        fork_length: axle-to-crown (crown race seat to axle, straight).
        fork_offset: rake, perpendicular to the steering axis.
        seat_tube_length: BB centre to the top of the seat tube along it
            (centre-to-top); None = top-tube junction + 20 mm.
        top_tube_slope: degrees the top tube drops from the head tube to the
            seat tube (0 = horizontal).
        lower_stack: headset lower cup stack; None = from the head tube
            standard (default EC34: 11.5 mm).
        wheel / tyre_width: ETRTO bead seat diameter and tyre width (front =
            rear).
        crank_length, toe_reach: for toe clearance / overlap (toe_reach = how
            far the shoe toe sits ahead of the pedal axle, Estimated 95 mm).
        tt_head_offset: top-tube centre line below the head-tube top.
        dt_head_offset: down-tube centre line above the head-tube bottom.
        ss_offset: seat-stay junction below the top-tube junction.
    """

    stack: float = 570.0
    reach: float = 385.0
    head_angle: float = 72.5
    seat_angle: float = 73.5
    bb_drop: float = 72.0
    chainstay: float = 410.0
    head_tube_length: Optional[float] = None
    fork_length: float = 370.0
    fork_offset: float = 45.0
    seat_tube_length: Optional[float] = None
    top_tube_slope: float = 6.0
    lower_stack: Optional[float] = None
    wheel: int = 622
    tyre_width: float = 28.0
    crank_length: float = 172.5
    toe_reach: float = 95.0
    tt_head_offset: float = 18.0
    dt_head_offset: float = 22.0
    ss_offset: float = 18.0

    def with_(self, **changes: Any) -> "FrameGeometry":
        return replace(self, **changes)

    def solve(self, lower_stack: float = 11.5) -> "SolvedGeometry":
        return solve(self, lower_stack)

    def as_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class SolvedGeometry:
    """Frame nodes (``nodes[name] -> (x, y, z)``, Y = 0 mid-plane), the
    derived numbers (``derived``), the formulas used and the issues found."""

    geometry: FrameGeometry
    nodes: Dict[str, Vec]
    derived: Dict[str, float]
    head_tube_length: float
    lower_stack: float
    issues: List[Dict[str, Any]] = field(default_factory=list)
    formulas: Dict[str, str] = field(default_factory=lambda: dict(FORMULAS))

    def node(self, name: str) -> np.ndarray:
        return np.array(self.nodes[name], dtype=float)

    @property
    def steering_axis(self) -> np.ndarray:
        """Unit vector down the steering axis."""
        h = math.radians(self.geometry.head_angle)
        return np.array([math.cos(h), 0.0, -math.sin(h)])

    @property
    def seat_axis(self) -> np.ndarray:
        """Unit vector up the seat tube."""
        a = math.radians(self.geometry.seat_angle)
        return np.array([-math.cos(a), 0.0, math.sin(a)])

    def report(self) -> str:
        rows = [f"{k:24s} {v:9.1f}" for k, v in self.derived.items()]
        return "\n".join(rows)


def _v(*xs: float) -> Vec:
    return tuple(float(x) for x in xs)  # type: ignore[return-value]


def _line_intersect(p, u, q, v) -> Tuple[float, float]:
    """t, s with p + t u = q + s v (2D, X/Z)."""
    A = np.array([[u[0], -v[0]], [u[2], -v[2]]], dtype=float)
    b = np.array([q[0] - p[0], q[2] - p[2]], dtype=float)
    if abs(np.linalg.det(A)) < 1e-9:
        raise GeometryError(
            "top tube is parallel to the seat tube; change top_tube_slope"
        )
    t, s = np.linalg.solve(A, b)
    return float(t), float(s)


def solve(g: FrameGeometry, lower_stack: float = 11.5) -> SolvedGeometry:
    """Solve every node of ``g`` (see the module docstring for the formulas).

    ``lower_stack`` is used when ``g.lower_stack`` is None (it comes from the
    head tube's lower headset cup). Raises ``GeometryError`` for inputs that
    describe no frame.
    """
    ls = float(g.lower_stack if g.lower_stack is not None else lower_stack)
    if not 55.0 <= g.head_angle <= 80.0:
        raise GeometryError(f"head_angle {g.head_angle} deg outside 55-80")
    if not 60.0 <= g.seat_angle <= 85.0:
        raise GeometryError(f"seat_angle {g.seat_angle} deg outside 60-85")
    if g.chainstay <= abs(g.bb_drop) + 50:
        raise GeometryError(
            f"chainstay {g.chainstay} mm is not longer than the BB drop {g.bb_drop} mm + 50"
        )
    if g.fork_offset >= g.fork_length:
        raise GeometryError(
            f"fork_offset {g.fork_offset} must be shorter than fork_length {g.fork_length}"
        )
    if g.stack <= 0 or g.reach <= 0:
        raise GeometryError("stack and reach must be positive")
    h, a = math.radians(g.head_angle), math.radians(g.seat_angle)
    d = np.array([math.cos(h), 0.0, -math.sin(h)])
    n = np.array([math.sin(h), 0.0, math.cos(h)])
    s_dir = np.array([-math.cos(a), 0.0, math.sin(a)])
    along = math.sqrt(g.fork_length**2 - g.fork_offset**2)

    issues: List[Dict[str, Any]] = []
    if g.head_tube_length is None:
        htl = (
            (g.stack - g.bb_drop + g.fork_offset * math.cos(h)) / math.sin(h)
            - ls
            - along
        )
        if htl < 60.0:
            raise GeometryError(
                f"solved head tube length {htl:.1f} mm < 60 mm: the fork is too long for "
                "this stack; lower fork_length or raise stack"
            )
    else:
        htl = float(g.head_tube_length)
        if htl <= 40:
            raise GeometryError(f"head_tube_length {htl} mm is too short (> 40 mm)")

    bb = np.zeros(3)
    ht_top = np.array([g.reach, 0.0, g.stack])
    ht_bottom = ht_top + htl * d
    crown = ht_bottom + ls * d
    front_axle = crown + along * d + g.fork_offset * n
    rear_x = -math.sqrt(g.chainstay**2 - g.bb_drop**2)
    rear_axle = np.array([rear_x, 0.0, g.bb_drop])

    tt_head = ht_top + g.tt_head_offset * d
    slope = math.radians(g.top_tube_slope)
    tt_dir = np.array([-math.cos(slope), 0.0, -math.sin(slope)])
    t, u = _line_intersect(tt_head, tt_dir, bb, s_dir)
    if t <= 0 or u <= 0:
        raise GeometryError(
            "the top tube does not meet the seat tube behind the head tube; check "
            "reach, seat_angle and top_tube_slope"
        )
    tt_seat = tt_head + t * tt_dir
    st_len = float(g.seat_tube_length) if g.seat_tube_length is not None else u + 20.0
    if st_len < u + 5.0:
        raise GeometryError(
            f"seat_tube_length {st_len:.0f} mm ends below the top-tube junction "
            f"({u:.0f} mm up the seat tube); use at least {u + 5:.0f}"
        )
    st_top = st_len * s_dir
    ss_seat = tt_seat - g.ss_offset * s_dir
    dt_head = ht_bottom - g.dt_head_offset * d
    if g.dt_head_offset + g.tt_head_offset > htl - 20.0:
        raise GeometryError(
            f"head tube {htl:.0f} mm is too short for the top and down tubes "
            f"({g.tt_head_offset}+{g.dt_head_offset} mm from its ends + 20 mm between)"
        )

    R = tyre_outer_radius(g.wheel, g.tyre_width)
    front_level = float(front_axle[2] - rear_axle[2])
    wheelbase = float(front_axle[0] - rear_axle[0])
    if abs(front_level) > 2.0:
        pitch = math.degrees(math.atan2(front_level, wheelbase))
        issues.append(
            {
                "severity": "warning",
                "code": "bikes.geometry.level",
                "message": (
                    f"the front axle sits {front_level:+.1f} mm from the rear axle height: "
                    f"the frame pitches {pitch:+.2f} deg and the stack / reach are not "
                    "as specified once the bike stands on the ground"
                ),
                "fix": "set head_tube_length=None to solve it, or change fork_length",
                "delta": {"front_axle_dz": front_level},
            }
        )
    trail = (R * math.cos(h) - g.fork_offset) / math.sin(h)
    ground_z = g.bb_drop - R
    tt_mid = (tt_head + tt_seat) / 2.0
    pedal = np.array([g.crank_length, 0.0, 0.0])
    dz = pedal[2] - front_axle[2]
    toe = float(front_axle[0] - math.sqrt(max(R**2 - dz**2, 0.0)) - pedal[0])
    derived = {
        "head_tube_length": htl,
        "trail": trail,
        "mechanical_trail": trail * math.sin(h),
        "wheel_flop": trail * math.sin(h) * math.cos(h),
        "wheelbase": wheelbase,
        "front_centre": float(front_axle[0]),
        "front_centre_direct": float(np.linalg.norm(front_axle)),
        "rear_centre": -rear_x,
        "effective_top_tube": g.reach + g.stack / math.tan(a),
        "bb_height": R - g.bb_drop,
        "standover": float(tt_mid[2] - ground_z),  # + top tube radius, see frame
        "seat_tube_length": st_len,
        "top_tube_length": float(np.linalg.norm(tt_seat - tt_head)),
        "down_tube_length": float(np.linalg.norm(dt_head - bb)),
        "tyre_radius": R,
        "toe_clearance": toe,
        "toe_overlap": max(0.0, g.toe_reach - toe),
        "front_axle_dz": front_level,
    }
    nodes = {
        "bb": _v(*bb),
        "rear_axle": _v(*rear_axle),
        "front_axle": _v(*front_axle),
        "ht_top": _v(*ht_top),
        "ht_bottom": _v(*ht_bottom),
        "crown_race": _v(*crown),
        "tt_head": _v(*tt_head),
        "tt_seat": _v(*tt_seat),
        "dt_head": _v(*dt_head),
        "st_top": _v(*st_top),
        "ss_seat": _v(*ss_seat),
        "ground": _v(0.0, 0.0, ground_z),
    }
    return SolvedGeometry(g, nodes, derived, htl, ls, issues)


# --------------------------------------------------------------------------- #
# Presets
# --------------------------------------------------------------------------- #

PRESETS: Dict[str, FrameGeometry] = {
    "road": FrameGeometry(
        stack=570,
        reach=385,
        head_angle=72.5,
        seat_angle=73.5,
        bb_drop=72,
        chainstay=410,
        head_tube_length=None,
        fork_length=370,
        fork_offset=45,
        top_tube_slope=6.0,
        wheel=622,
        tyre_width=28,
        crank_length=172.5,
    ),
    "gravel": FrameGeometry(
        stack=590,
        reach=385,
        head_angle=71.0,
        seat_angle=73.5,
        bb_drop=75,
        chainstay=425,
        fork_length=395,
        fork_offset=50,
        top_tube_slope=8.0,
        wheel=622,
        tyre_width=40,
        crank_length=172.5,
    ),
    "mtb_hardtail": FrameGeometry(
        stack=630,
        reach=455,
        head_angle=66.5,
        seat_angle=75.0,
        bb_drop=60,
        chainstay=435,
        fork_length=505,
        fork_offset=44,
        top_tube_slope=10.0,
        wheel=622,
        tyre_width=57,
        crank_length=170,
        tt_head_offset=20,
        dt_head_offset=28,
        ss_offset=20,
    ),
    "track": FrameGeometry(
        stack=540,
        reach=395,
        head_angle=74.0,
        seat_angle=74.5,
        bb_drop=58,
        chainstay=390,
        fork_length=365,
        fork_offset=35,
        top_tube_slope=0.0,
        wheel=622,
        tyre_width=23,
        crank_length=165,
    ),
    "city": FrameGeometry(
        stack=620,
        reach=370,
        head_angle=70.0,
        seat_angle=72.0,
        bb_drop=65,
        chainstay=450,
        fork_length=395,
        fork_offset=50,
        top_tube_slope=4.0,
        wheel=622,
        tyre_width=40,
        crank_length=170,
    ),
}


def frame_geometry(preset: str = "road", **overrides: Any) -> FrameGeometry:
    """A preset (``road``, ``gravel``, ``mtb_hardtail``, ``track``, ``city``)
    with ``overrides`` applied."""
    if preset not in PRESETS:
        raise UnknownStandard("geometry preset", preset, PRESETS)
    g = PRESETS[preset]
    return replace(g, **overrides) if overrides else g
