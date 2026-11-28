"""``BikeFrame``: a complete diamond frame from its geometry, tube set and
interface standards — mitred tubes, BB shell, SHIS head tube, dropouts,
brake mount, lugs or fillet-brazed beads — plus the fork and wheel
envelopes, the clearance checks and the cut list / BOM.

Frame coordinates (see :mod:`.geometry`): origin at the BB centre, +X
forward, +Y left, +Z up; the drive side is -Y. Placement: the BB shell,
head tube, tubes, dropouts, lugs and the brake mount are grounded at the
solved nodes by their anchors; the fork ``connect``s to the head tube's
``SteeringSeat`` (revolute steering), the wheels ``connect`` to the
dropouts' ``AxleMount`` (revolute), so ``check()`` proves the fork and
wheel standards match the frame.

``__checks__`` (in ``frame.check()`` and ``show_dag(frame)["checks"]``):

* ``bikes.clearance.tyre_chainstay`` — rear tyre to each chainstay >= 6 mm
  (error below; the tyre is the ETRTO torus of :mod:`.parts.wheel`);
* ``bikes.clearance.tyre_seat_tube`` / ``tyre_seatstay`` / ``tyre_bridge`` /
  ``tyre_down_tube`` / ``tyre_crown`` — the other tyre gaps (warning < 6 mm);
* ``bikes.clearance.toe`` — ISO 4210-2 toe clearance (warning < 89 mm,
  the with-foot-retention value; 100 mm without) and the toe overlap of a
  shoe whose toe is ``toe_reach`` ahead of the pedal axle (info);
* ``bikes.clearance.heel`` — heel to chainstay (warning < 0 mm): the heel's
  inner face at ``q_factor / 2 - 10`` mm (Estimated) and 70 mm behind the
  pedal axle with the crank horizontal back (Estimated);
* ``bikes.geometry.level`` — from the solver, when a given head-tube length
  leaves the axles at different heights.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Tuple

import numpy as np

from cadbuildr.foundation import Assembly
from cadbuildr.foundation.checks import issue
from cadbuildr.foundation.library import Num, OneOf, assembly

from . import _geom as G
from .errors import BikeError, UnknownStandard
from .fork import add_fork, fork_layout
from .geometry import PRESETS, FrameGeometry, solve
from .interfaces import SeatpostBore
from .joints import Branch, FilletBead, Junction, Lug
from .materials import tube_material
from .parts.brakes import BrakeMountBoss
from .parts.dropouts import Dropout
from .parts.headtube import HeadTube
from .parts.shell import BottomBracketShell
from .parts.wheel import WheelEnvelope
from .standards import (
    BB_SHELLS,
    BRAKE_MOUNTS,
    FRONT_AXLES,
    HEAD_TUBES,
    REAR_AXLES,
    SEATPOSTS,
    WHEEL_SIZES,
    bb_shell,
    check_fork_fits,
    front_axle,
    head_tube_standard,
    rear_axle,
    seat_tube_for_post,
)
from .tubes import TUBESETS, Cope, FrameTube, tubeset

__all__ = ["BikeFrame", "CONSTRUCTIONS", "MIN_TYRE_CLEARANCE", "frame_configurations"]

MIN_TYRE_CLEARANCE = 6.0
CONSTRUCTIONS = ("tig", "lugged", "fillet")
STAY_SETBACK = 18.0  # stay end to axle centre (inside the dropout tab), Estimated
CS_MARGIN = 1.0  # chainstay side to the BB shell face, Estimated
POST_INSERTION = 110.0  # reamed seat-post bore length, Estimated (min insertion ~100)
SPACERS_AND_STEM = 70.0  # steerer above the headset, Estimated


def _u(v) -> np.ndarray:
    return G.unit(v)


def _torus_gap(p: np.ndarray, axle: np.ndarray, R: float, w: float) -> float:
    """Distance from ``p`` to the surface of a tyre torus (axis +Y at ``axle``,
    outer radius ``R``, section diameter ``w``); negative inside."""
    rel = p - axle
    rho = math.hypot(rel[0], rel[2])
    rc = R - w / 2.0
    return math.hypot(rho - rc, rel[1]) - w / 2.0


_GEOM_KEYS = (
    "stack",
    "reach",
    "head_angle",
    "seat_angle",
    "bb_drop",
    "chainstay",
    "fork_length",
    "fork_offset",
    "top_tube_slope",
    "tyre_width",
    "crank_length",
)


def frame_configurations() -> Dict[str, Dict[str, Any]]:
    """Preset input sets: geometry from ``PRESETS`` + matching standards."""
    std = {
        "road": dict(
            tubeset="steel_oversize",
            construction="tig",
            bb="BSA68",
            head_tube="EC34/EC34",
            rear_axle="QR130",
            front_axle="QR100",
            brake="rim",
            seatpost="27.2",
        ),
        "gravel": dict(
            tubeset="steel_xl",
            construction="tig",
            bb="T47-68",
            head_tube="ZS44/ZS56",
            rear_axle="12x142",
            front_axle="12x100",
            brake="flat",
            rotor=160,
            seatpost="27.2",
        ),
        "mtb_hardtail": dict(
            tubeset="steel_mtb",
            construction="tig",
            bb="BSA73",
            head_tube="ZS44/ZS56",
            rear_axle="12x148",
            front_axle="15x110",
            brake="post",
            rotor=180,
            seatpost="31.6",
        ),
        "track": dict(
            tubeset="steel_oversize",
            construction="lugged",
            bb="BSA68",
            head_tube="EC34/EC34",
            rear_axle="Track120",
            front_axle="QR100",
            brake="none",
            seatpost="27.2",
        ),
        "city": dict(
            tubeset="steel_oversize",
            construction="fillet",
            bb="BSA68",
            head_tube="EC34/EC34",
            rear_axle="QR135",
            front_axle="QR100",
            brake="post",
            rotor=160,
            seatpost="27.2",
        ),
    }
    out = {}
    for name, g in PRESETS.items():
        vals = {k: getattr(g, k) for k in _GEOM_KEYS}
        vals["wheel"] = str(g.wheel)
        vals.update(std[name])
        out[name] = vals
    return out


@assembly(
    category="Bikes/Frames",
    name="Bicycle frame",
    configurations=frame_configurations(),
)
class BikeFrame(Assembly):
    """A complete bicycle frame (+ fork and wheel envelopes) from geometry.

    Args:
        stack: BB to head-tube top, vertical.
        reach: BB to head-tube top, horizontal.
        head_angle: head-tube angle from horizontal.
        seat_angle: seat-tube angle from horizontal.
        bb_drop: rear-axle height above the BB.
        chainstay: BB to rear axle.
        head_tube_length: 0 = solved so the axles are level.
        fork_length: axle-to-crown.
        fork_offset: fork rake.
        top_tube_slope: top-tube drop toward the seat tube.
        seat_tube_length: centre-to-top; 0 = 20 mm above the top tube.
        wheel: ETRTO bead seat diameter.
        tyre_width: ETRTO tyre width.
        crank_length: for toe clearance.
        tubeset: tube set (diameters, walls, butts, material).
        construction: tig (mitred, welded), lugged or fillet-brazed.
        bb: bottom-bracket shell standard.
        head_tube: SHIS head tube.
        rear_axle: rear dropout / axle standard.
        front_axle: fork dropout / axle standard.
        brake: rim, none, flat, post or IS (disc mounts rear + fork).
        rotor: disc rotor diameter.
        seatpost: seat-post diameter.
        fork: build the rigid fork.
        wheels: add the wheel envelopes.
        stay_bend: bend (kink) a stay outward where a straight stay would
            pass closer than 7 mm to the tyre (a mitred elbow, as yoke /
            bent-stay frames are built).
    """

    def __init__(
        self,
        stack: Num(min=400, max=800, step=1) = 570.0,
        reach: Num(min=300, max=550, step=1) = 385.0,
        head_angle: Num(min=60, max=78, step=0.1, unit="deg") = 72.5,
        seat_angle: Num(min=65, max=80, step=0.1, unit="deg") = 73.5,
        bb_drop: Num(min=0, max=90, step=0.5) = 72.0,
        chainstay: Num(min=360, max=500, step=1) = 410.0,
        head_tube_length: Num(min=0, max=260, step=1) = 0.0,
        fork_length: Num(min=330, max=600, step=1) = 370.0,
        fork_offset: Num(min=20, max=70, step=0.5) = 45.0,
        top_tube_slope: Num(min=-5, max=20, step=0.5, unit="deg") = 6.0,
        seat_tube_length: Num(min=0, max=700, step=1) = 0.0,
        wheel: OneOf[list(WHEEL_SIZES)] = "622",
        tyre_width: Num(min=18, max=70, step=1) = 28.0,
        crank_length: Num(min=150, max=180, step=2.5) = 172.5,
        tubeset: OneOf[list(TUBESETS)] = "steel_oversize",
        construction: OneOf[list(CONSTRUCTIONS)] = "tig",
        bb: OneOf[list(BB_SHELLS)] = "BSA68",
        head_tube: OneOf[list(HEAD_TUBES)] = "EC34/EC34",
        rear_axle: OneOf[list(REAR_AXLES)] = "QR130",
        front_axle: OneOf[list(FRONT_AXLES)] = "QR100",
        brake: OneOf[["rim", "none", "flat", "post", "IS"]] = "rim",
        rotor: OneOf[[140, 160, 180]] = 160,
        seatpost: OneOf[list(SEATPOSTS)] = "27.2",
        fork: bool = True,
        wheels: bool = True,
        stay_bend: bool = True,
    ):
        super().__init__()
        if construction not in CONSTRUCTIONS:
            raise UnknownStandard("construction", construction, CONSTRUCTIONS)
        if brake not in ("rim", "none") and brake not in BRAKE_MOUNTS:
            raise UnknownStandard("brake", brake, ("rim", "none", *BRAKE_MOUNTS))
        ht_std = head_tube_standard(head_tube)
        shell_std = bb_shell(bb)
        rax = rear_axle_lookup(rear_axle)
        fax = front_axle_lookup(front_axle)
        ts = tubeset_lookup(tubeset)
        g = FrameGeometry(
            stack=float(stack),
            reach=float(reach),
            head_angle=float(head_angle),
            seat_angle=float(seat_angle),
            bb_drop=float(bb_drop),
            chainstay=float(chainstay),
            head_tube_length=float(head_tube_length) if head_tube_length else None,
            fork_length=float(fork_length),
            fork_offset=float(fork_offset),
            seat_tube_length=float(seat_tube_length) if seat_tube_length else None,
            top_tube_slope=float(top_tube_slope),
            wheel=int(wheel),
            tyre_width=float(tyre_width),
            crank_length=float(crank_length),
        )
        sol = solve(g, lower_stack=ht_std.lower_stack)
        self.geometry, self.solved = g, sol
        self.tubeset, self.construction, self.material = ts, construction, ts.material
        self.rear_axle_std, self.front_axle_std = rax, fax
        self.brake, self.rotor = brake, int(rotor)
        self.q_factor = 150.0 if rax.spacing <= 135 else 172.0
        mat = ts.material
        N = {k: np.asarray(v, float) for k, v in sol.nodes.items()}
        d_steer = sol.steering_axis  # down
        up = -d_steer
        h = math.radians(g.head_angle)
        fwd_n = np.array([math.sin(h), 0.0, math.cos(h)])

        # ------------------------------------------------------------ shell
        shell = BottomBracketShell(standard=bb, material=mat)
        self.ground(
            shell.anchor("centre"),
            at=[0.0, 0.0, 0.0],
            z_axis=[0.0, -1.0, 0.0],
            x_axis=[1.0, 0.0, 0.0],
        )
        self.shell = shell
        w2, r_shell = shell_std.width / 2.0, shell_std.od / 2.0
        hosts: Dict[str, Tuple[np.ndarray, np.ndarray, List[Tuple[float, float]]]] = {
            "bb_shell": (
                np.zeros(3),
                np.array([0.0, 1.0, 0.0]),
                [(-w2, r_shell), (w2, r_shell)],
            ),
        }

        # --------------------------------------------------------- head tube
        htl = sol.head_tube_length
        ht = HeadTube(standard=head_tube, length=htl, material=mat)
        self.ground(
            ht.anchor("base"),
            at=list(N["ht_bottom"]),
            z_axis=list(up),
            x_axis=list(fwd_n),
        )
        self.head_tube = ht
        hosts["head_tube"] = (N["ht_bottom"], up, [(t, r) for t, r in ht.outer])

        # ------------------------------------------------------------ tubes
        self.tubes: Dict[str, FrameTube] = {}
        self._tube_world: Dict[str, Tuple[np.ndarray, np.ndarray, float]] = {}

        def make(
            role,
            spec_role,
            A,
            B,
            cope_a=None,
            cope_b=None,
            z0=0.0,
            z1=None,
            inner_bore=None,
            x_hint=(0.0, 1.0, 0.0),
            spec=None,
            trims=None,
        ):
            A, B = np.asarray(A, float), np.asarray(B, float)
            L = float(np.linalg.norm(B - A))
            b = G.basis(B - A, x_hint)
            copes = {}
            for which, host in (("a", cope_a), ("b", cope_b)):
                if host is None:
                    continue
                hp, hd, prof = hosts[host]
                copes[which] = Cope(
                    tuple(b @ (hp - A)), tuple(b @ hd), tuple(prof), host
                )
            local_trims = {
                which: (
                    tuple(b @ (np.asarray(pt, float) - A)),
                    tuple(b @ np.asarray(nrm, float)),
                )
                for which, (pt, nrm) in (trims or {}).items()
            }
            tube = FrameTube(
                spec or ts[spec_role],
                L,
                z0=z0,
                z1=z1,
                copes=copes,
                role=role,
                material=mat,
                color=tube_material(mat).color,
                inner_bore=inner_bore,
                trims=local_trims,
            )
            self.ground(
                tube.anchor("node_a"), at=[float(v) for v in A], **G.euler_frame(b)
            )
            self.tubes[role] = tube
            self._tube_world[role] = (A, b, L)
            return tube

        post_bore = seat_tube_for_post(seatpost, ts["seat"].od)
        st_len = sol.derived["seat_tube_length"]
        st = make(
            "seat_tube",
            "seat",
            N["bb"],
            N["st_top"],
            cope_a="bb_shell",
            inner_bore=(post_bore, st_len - POST_INSERTION, st_len),
            x_hint=(0.0, 1.0, 0.0),
        )
        top = st.add_anchor(_anchor("seatpost", (0.0, 0.0, st_len)))
        st.add_interface(SeatpostBore(d=float(seatpost)), top)
        self.seat_tube = st
        s_dir = sol.seat_axis
        hosts["seat_tube"] = (
            N["bb"],
            s_dir,
            [(0.0, ts["seat"].od / 2.0), (st_len, ts["seat"].od / 2.0)],
        )
        make(
            "down_tube",
            "down",
            N["bb"],
            N["dt_head"],
            cope_a="bb_shell",
            cope_b="head_tube",
        )
        make(
            "top_tube",
            "top",
            N["tt_head"],
            N["tt_seat"],
            cope_a="head_tube",
            cope_b="seat_tube",
        )

        cs, ss = ts["chainstay"], ts["seatstay"]
        y_cs = w2 - cs.od / 2.0 - CS_MARGIN
        y_do = (rax.spacing + rax.plate) / 2.0
        y_ss = max(0.0, ts["seat"].od / 2.0 - ss.od / 2.0 - 0.5)
        if y_cs <= 0:
            raise BikeError(
                f"{cs.od} mm chainstays do not fit a {shell_std.width} mm shell"
            )
        self.stays: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
        self.stay_points: Dict[str, List[np.ndarray]] = {}
        self.stay_segments: Dict[str, List[str]] = {}
        R_t, w_t = sol.derived["tyre_radius"], g.tyre_width
        rear = N["rear_axle"]
        for side, sgn in (("left", 1.0), ("right", -1.0)):
            B = rear + np.array([0.0, sgn * y_do, 0.0])
            A = np.array([0.0, sgn * y_cs, 0.0])
            A2 = N["ss_seat"] + np.array([0.0, sgn * y_ss, 0.0])
            for role, spec, start, host in (
                (f"chainstay_{side}", cs, A, "bb_shell"),
                (f"seatstay_{side}", ss, A2, "seat_tube"),
            ):
                K = (
                    _stay_kink(start, B, spec, rear, R_t, w_t, sgn)
                    if stay_bend
                    else None
                )
                self.stays[role] = (start, B)
                if K is None:
                    L = float(np.linalg.norm(B - start))
                    make(
                        role,
                        role.split("_")[0],
                        start,
                        B,
                        cope_a=host,
                        z1=L - STAY_SETBACK,
                        x_hint=(0.0, 0.0, 1.0),
                    )
                    self.stay_points[role] = [start, B]
                    self.stay_segments[role] = [role]
                    continue
                L1, L2 = float(np.linalg.norm(K - start)), float(np.linalg.norm(B - K))
                u1, u2 = _u(K - start), _u(B - K)
                n = _u(u1 + u2)
                r_k = spec.od_at(L1, L1 + L2) / 2.0
                half = 0.5 * math.acos(max(-1.0, min(1.0, float(np.dot(u1, u2)))))
                over = r_k * math.tan(half) + 1.0
                make(
                    role,
                    None,
                    start,
                    K,
                    cope_a=host,
                    z1=L1 + over,
                    x_hint=(0.0, 0.0, 1.0),
                    spec=_sub_spec(spec, L1 + L2, 0.0, L1),
                    trims={"b": (K, n)},
                )
                make(
                    f"{role}_2",
                    None,
                    K,
                    B,
                    z0=-over,
                    z1=L2 - STAY_SETBACK,
                    x_hint=(0.0, 0.0, 1.0),
                    spec=_sub_spec(spec, L1 + L2, L1, L1 + L2),
                    trims={"a": (K, -n)},
                )
                self.stay_points[role] = [start, K, B]
                self.stay_segments[role] = [role, f"{role}_2"]

        # brake bridge for a rim caliper (recessed-nut 6 mm hole, 47 mm reach)
        self.bridge = None
        if brake == "rim":
            reach_c = 47.0  # Estimated: mid of a 39-49 / 47-57 mm caliper reach
            rho = g.wheel / 2.0 + 5.0 + reach_c
            pts = self.stay_points["seatstay_left"]
            hit = None
            for i in range(
                len(pts) - 1, 0, -1
            ):  # from the dropout toward the seat tube
                Q, P = pts[i], pts[i - 1]
                dq = math.hypot(Q[0] - rear[0], Q[2] - rear[2])
                dp = math.hypot(P[0] - rear[0], P[2] - rear[2])
                if dq <= rho <= dp:
                    f = (rho - dq) / (dp - dq)
                    hit = (Q + (P - Q) * f, i - 1)
                    break
            if hit is None:
                raise BikeError(
                    f"no seat-stay point {rho:.0f} mm from the axle for a rim-brake bridge"
                )
            pl, k = hit
            pr = pl * np.array([1.0, -1.0, 1.0])
            for side in ("left", "right"):
                seg_role = self.stay_segments[f"seatstay_{side}"][k]
                tube = self.tubes[seg_role]
                sp = self.stay_points[f"seatstay_{side}"]
                sa, sb = sp[k], sp[k + 1]
                span = tube.z1 - tube.z0
                prof = [(tube.z0 + t, ro) for t, ro, _ in tube.spec.stations(span)]
                hosts[f"seatstay_{side}"] = (sa, _u(sb - sa), prof)
            bridge = make(
                "brake_bridge",
                "bridge",
                pl,
                pr,
                cope_a="seatstay_left",
                cope_b="seatstay_right",
                x_hint=(1.0, 0.0, 0.0),
            )
            Lb = float(np.linalg.norm(pr - pl))
            G.extrude_circle(
                bridge,
                (0.0, 0.0, Lb / 2.0),
                (1.0, 0.0, 0.0),
                3.0,
                -20.0,
                20.0,
                cut=True,
            )
            bridge.add_anchor(
                _anchor("brake_bolt", (0.0, 0.0, Lb / 2.0), z=(1.0, 0.0, 0.0))
            )
            self.bridge = bridge

        # --------------------------------------------------------- dropouts
        self.dropouts: Dict[str, Dropout] = {}
        for side, sgn, label in (("left", 1.0, "non-drive"), ("right", -1.0, "drive")):
            ca, cb = self.stay_points[f"chainstay_{side}"][-2:]
            sa, sb = self.stay_points[f"seatstay_{side}"][-2:]
            ang_cs = math.degrees(math.atan2(ca[2] - cb[2], ca[0] - cb[0]))
            ang_ss = math.degrees(math.atan2(sa[2] - sb[2], sa[0] - sb[0]))
            slot = None
            if rax.kind == "track":
                slot = math.degrees(math.atan2(cb[2] - ca[2], cb[0] - ca[0]))
            d = Dropout(
                axle=rear_axle,
                side=label,
                chainstay_angle=ang_cs,
                seatstay_angle=ang_ss,
                tab_length=STAY_SETBACK + 12.0,
                material=mat,
                stay_radii=((cs.od_b or cs.od) / 2.0, (ss.od_b or ss.od) / 2.0),
                slot_angle=slot,
            )
            at = N["rear_axle"] + np.array([0.0, sgn * y_do, 0.0])
            self.ground(
                d.anchor("axle"),
                at=[float(v) for v in at],
                z_axis=[0.0, 1.0, 0.0],
                x_axis=[1.0, 0.0, 0.0],
            )
            self.dropouts[side] = d

        # ------------------------------------------------------ brake mount
        self.brake_mount = None
        if brake in BRAKE_MOUNTS:
            self.brake_mount = self._add_rear_brake(brake, int(rotor), mat, N, rax)

        # ----------------------------------------------------------- joints
        self.junctions = self._junctions(N, sol, ts, ht, shell_std)
        self.lugs: List[Lug] = []
        self.fillets: List[FilletBead] = []
        if construction == "lugged":
            for j in self.junctions:
                lug = Lug(j, material=mat)
                self.ground(lug, at=[0.0, 0.0, 0.0])
                self.lugs.append(lug)
        elif construction == "fillet":
            for j in self.junctions:
                for b in j.branches:
                    bead = FilletBead(j, b, radius=6.0)
                    self.ground(bead, at=[0.0, 0.0, 0.0])
                    self.fillets.append(bead)

        # ------------------------------------------------------------- fork
        self.fork_parts: Dict[str, Any] = {}
        steerer = "1-1/8-1.5" if ht_std.tapered else "1-1/8"
        check_fork_fits(ht_std, steerer)
        self.steerer = steerer
        if fork:
            lay = fork_layout(g.fork_length, g.fork_offset, front_axle)
            self.fork_layout = lay
            fork_brake = brake if brake in BRAKE_MOUNTS else "none"
            if fork_brake == "flat" and int(rotor) not in BRAKE_MOUNTS["flat"].rotors:
                fork_brake = "none"
            st_len_fork = (
                htl + ht_std.lower_stack + ht_std.upper_stack + SPACERS_AND_STEM
            )
            self.fork_parts = add_fork(
                self,
                lay,
                steerer,
                st_len_fork,
                front_axle,
                fork_brake,
                int(rotor),
                mat,
                crown_parent=ht.interface("steering"),
            )
        # ----------------------------------------------------------- wheels
        self.wheels: Dict[str, WheelEnvelope] = {}
        disc = brake in BRAKE_MOUNTS
        if wheels:
            rw = WheelEnvelope(
                bsd=str(wheel),
                tyre_width=float(tyre_width),
                axle=rear_axle,
                rotor=int(rotor) if disc else 0,
            )
            self.connect(
                rw.interface("hub_centre"),
                self.dropouts["left"].interface("hub_centre"),
            )
            self.wheels["rear"] = rw
            if fork:
                fw = WheelEnvelope(
                    bsd=str(wheel),
                    tyre_width=float(tyre_width),
                    axle=front_axle,
                    rotor=int(rotor) if disc else 0,
                )
                self.connect(
                    fw.interface("hub_centre"),
                    self.fork_parts["dropout_left"].interface("hub_centre"),
                )
                self.wheels["front"] = fw

    # ------------------------------------------------------------------ helpers
    def _add_rear_brake(
        self, brake: str, rotor: int, mat: str, N, rax
    ) -> BrakeMountBoss:
        std = BRAKE_MOUNTS[brake]
        boss = BrakeMountBoss(standard=brake, rotor=rotor, material=mat)
        axle_l = N["rear_axle"] + np.array([0.0, (rax.spacing + rax.plate) / 2.0, 0.0])
        ca, cb = self.stay_points["chainstay_left"][-2:]
        sa, sb = self.stay_points["seatstay_left"][-2:]
        if brake == "flat":
            u = _u(ca - cb)  # along the chainstay toward the BB
            n = _u(np.cross(np.array([0.0, 1.0, 0.0]), u) * -1.0)
            if n[2] < 0:
                n = -n
            B = std.axle_offset[rotor][0]
            seg = self.tubes[self.stay_segments["chainstay_left"][-1]]
            L = float(np.linalg.norm(ca - cb))
            r = seg.spec.od_at(L - B - seg.z0, seg.z1 - seg.z0) / 2.0
            origin = cb + u * B + n * r
            x_dir, z_dir = u, n
        else:
            flat = np.array([1.0, 0.0, 1.0])  # in the side plane
            u1, u2 = _u((ca - cb) * flat), _u((sa - sb) * flat)
            bis = _u(u1 + u2)
            tang = _u(u2 - u1)
            rho = rotor / 2.0 + 10.0
            mid = axle_l + bis * rho
            mid[1] = (rax.spacing / 2.0 - rax.rotor_face) + 10.0
            origin = mid - tang * std.spacing / 2.0
            x_dir, z_dir = tang, -bis  # posts face the rotor centre
        b = G.basis(z_dir, x_dir)
        self.ground(
            boss.anchor("bolt_0"), at=[float(v) for v in origin], **G.euler_frame(b)
        )
        return boss

    def _junctions(self, N, sol, ts, ht, shell_std) -> List[Junction]:
        def br(role: str, end: str) -> Branch:
            tube = self.tubes[role]
            A, b, L = self._tube_world[role]
            pts = tube.cope_points(end)
            if end == "a":
                node, direction = A, b[2]
                dists = [z for _, z in pts]
            else:
                node, direction = A + b[2] * L, -b[2]
                dists = [L - z for _, z in pts]
            span = tube.z1 - tube.z0
            od = tube.spec.od_at(0.0 if end == "a" else span, span)
            r = od / 2.0
            ring = [
                np.array(
                    [r * math.cos(math.radians(p)), r * math.sin(math.radians(p)), z]
                )
                for p, z in pts
            ]
            per = sum(
                float(np.linalg.norm(ring[i] - ring[i - 1])) for i in range(len(ring))
            )
            return Branch(
                role,
                tuple(float(v) for v in node),
                tuple(float(v) for v in direction),
                od,
                (min(dists), max(dists)),
                per,
            )

        up = -sol.steering_axis
        r_ht = (ht.spec.od_top + ht.spec.od_bottom) / 4.0
        htl = sol.head_tube_length
        t_tt = float(np.dot(N["tt_head"] - N["ht_bottom"], up))
        t_dt = float(np.dot(N["dt_head"] - N["ht_bottom"], up))
        s_dir = sol.seat_axis
        st_len = sol.derived["seat_tube_length"]
        t_ts = float(np.dot(N["tt_seat"], s_dir))
        t_ss = float(np.dot(N["ss_seat"], s_dir))
        out = [
            Junction(
                "head_top",
                "head_tube",
                tuple(N["ht_bottom"]),
                tuple(up),
                r_ht,
                (max(t_dt + 30.0, t_tt - 38.0), htl),
                [br("top_tube", "a")],
                (True, False),
            ),
            Junction(
                "head_bottom",
                "head_tube",
                tuple(N["ht_bottom"]),
                tuple(up),
                r_ht,
                (0.0, min(t_dt + 38.0, t_tt - 30.0)),
                [br("down_tube", "b")],
                (False, True),
            ),
            Junction(
                "seat",
                "seat_tube",
                (0.0, 0.0, 0.0),
                tuple(s_dir),
                ts["seat"].od / 2.0,
                (min(t_ss, t_ts) - 40.0, st_len),
                [
                    br("top_tube", "b"),
                    br("seatstay_left", "a"),
                    br("seatstay_right", "a"),
                ],
                (True, False),
            ),
            Junction(
                "bb",
                "bb_shell",
                (0.0, 0.0, 0.0),
                (0.0, 1.0, 0.0),
                shell_std.od / 2.0,
                (-shell_std.width / 2.0, shell_std.width / 2.0),
                [
                    br("seat_tube", "a"),
                    br("down_tube", "a"),
                    br("chainstay_left", "a"),
                    br("chainstay_right", "a"),
                ],
                (False, False),
                sleeve=False,
            ),
        ]
        return out

    # ------------------------------------------------------------ analysis
    def clearances(self) -> Dict[str, float]:
        """Every clearance the checks use (mm)."""
        sol, g = self.solved, self.geometry
        R, w = sol.derived["tyre_radius"], g.tyre_width
        rear, front = sol.node("rear_axle"), sol.node("front_axle")
        out: Dict[str, float] = {}

        def tube_gap(role: str, axle: np.ndarray) -> float:
            tube = self.tubes[role]
            A, b, _ = self._tube_world[role]
            span = tube.z1 - tube.z0
            best = 1e9
            for t in np.linspace(tube.z0, tube.z1, 120):
                p = A + b[2] * t
                r = tube.spec.od_at(t - tube.z0, span) / 2.0
                best = min(best, _torus_gap(p, axle, R, w) - r)
            return best

        out["tyre_chainstay"] = min(
            tube_gap(r, rear)
            for k in ("chainstay_left", "chainstay_right")
            for r in self.stay_segments[k]
        )
        out["tyre_seatstay"] = min(
            tube_gap(r, rear)
            for k in ("seatstay_left", "seatstay_right")
            for r in self.stay_segments[k]
        )
        out["tyre_seat_tube"] = tube_gap("seat_tube", rear)
        out["tyre_down_tube"] = tube_gap("down_tube", front)
        if self.bridge is not None:
            out["tyre_bridge"] = tube_gap("brake_bridge", rear)
        if getattr(self, "fork_layout", None) is not None:
            lay = self.fork_layout
            crown_bottom = sol.node("crown_race") + sol.steering_axis * lay.crown_height
            out["tyre_crown"] = _torus_gap(crown_bottom, front, R, w)
        out["toe_clearance"] = sol.derived["toe_clearance"]
        out["toe_overlap"] = sol.derived["toe_overlap"]
        # heel: crank horizontal back, heel 70 mm behind the pedal axle, inner face q/2 - 10
        x_heel = -(g.crank_length + 70.0)
        pts = self.stay_points["chainstay_left"]
        y_out = -1e9
        for role, (A, B) in zip(
            self.stay_segments["chainstay_left"], zip(pts, pts[1:])
        ):
            if min(A[0], B[0]) - 1e-9 <= x_heel <= max(A[0], B[0]) + 1e-9:
                f = (x_heel - A[0]) / (B[0] - A[0])
                tube = self.tubes[role]
                L = float(np.linalg.norm(B - A))
                y_out = (
                    A[1]
                    + f * (B[1] - A[1])
                    + tube.spec.od_at(f * L - tube.z0, tube.z1 - tube.z0) / 2.0
                )
        out["heel"] = (self.q_factor / 2.0 - 10.0) - y_out
        return out

    def __checks__(self) -> List[Dict[str, Any]]:
        found = list(self.solved.issues)
        c = self.clearances()
        gap = c["tyre_chainstay"]
        if gap < MIN_TYRE_CLEARANCE:
            found.append(
                issue(
                    "error",
                    "bikes.clearance.tyre_chainstay",
                    f"rear tyre {self.geometry.tyre_width:g}-{self.geometry.wheel} is {gap:.1f} mm from the "
                    f"chainstays (needs >= {MIN_TYRE_CLEARANCE:g} mm)",
                    delta={"clearance": round(gap, 2)},
                    fix="narrower tyre, longer chainstays, a wider BB shell, or smaller chainstays",
                )
            )
        for key, what in (
            ("tyre_seatstay", "seat stays"),
            ("tyre_seat_tube", "seat tube"),
            ("tyre_bridge", "brake bridge"),
            ("tyre_down_tube", "down tube"),
            ("tyre_crown", "fork crown"),
        ):
            if key in c and c[key] < MIN_TYRE_CLEARANCE:
                found.append(
                    issue(
                        "warning",
                        f"bikes.clearance.{key}",
                        f"tyre is {c[key]:.1f} mm from the {what} (< {MIN_TYRE_CLEARANCE:g} mm)",
                        delta={"clearance": round(c[key], 2)},
                        fix="narrower tyre or more clearance in the geometry",
                    )
                )
        toe = c["toe_clearance"]
        if toe < 89.0:
            found.append(
                issue(
                    "warning",
                    "bikes.clearance.toe",
                    f"toe clearance {toe:.0f} mm < 89 mm (ISO 4210-2 4.13.2.2 with foot retention; "
                    "100 mm without)",
                    delta={"toe_clearance": round(toe, 1)},
                    fix="longer reach / front centre, slacker head angle, more fork offset or shorter cranks",
                )
            )
        if c["toe_overlap"] > 0:
            found.append(
                issue(
                    "info",
                    "bikes.clearance.toe_overlap",
                    f"toe overlap {c['toe_overlap']:.0f} mm (shoe toe {self.geometry.toe_reach:g} mm ahead of the pedal)",
                    delta={"toe_overlap": round(c["toe_overlap"], 1)},
                )
            )
        if c["heel"] < 0:
            found.append(
                issue(
                    "warning",
                    "bikes.clearance.heel",
                    f"heel hits the chainstay by {-c['heel']:.1f} mm (Q-factor {self.q_factor:g})",
                    delta={"heel": round(c["heel"], 1)},
                    fix="shorter chainstays flare less; or a wider Q-factor crank",
                )
            )
        return found

    # --------------------------------------------------------------- BOM
    def cut_list(self) -> List[Dict[str, Any]]:
        """One row per frame tube: tube, butts, centre-line / long-point
        lengths, mitre angles per end, mitre phase, mass."""
        return [t.cut_data() for t in self.tubes.values()]

    def cut_list_table(self) -> str:
        cols = (
            "role",
            "tube",
            "centreline",
            "cut_length",
            "mitre_a",
            "mitre_b",
            "mitre_phase",
            "mass_kg",
        )
        rows = [cols] + [
            tuple("" if r[c] is None else str(r[c]) for c in cols)
            for r in self.cut_list()
        ]
        widths = [max(len(r[i]) for r in rows) for i in range(len(cols))]
        return "\n".join(
            "  ".join(v.ljust(wd) for v, wd in zip(r, widths)) for r in rows
        )

    def bom(self) -> List[Dict[str, Any]]:
        """Every frame / fork component with its BOM data (``__bom__``)."""
        rows = []
        items: List[Tuple[str, Any]] = [
            ("bb_shell", self.shell),
            ("head_tube", self.head_tube),
        ]
        items += list(self.tubes.items())
        items += [(f"dropout_{k}", v) for k, v in self.dropouts.items()]
        if self.brake_mount is not None:
            items.append(("brake_mount", self.brake_mount))
        items += [(lug.name.value, lug) for lug in self.lugs]
        items += [(b.name.value, b) for b in self.fillets]
        items += [
            (f"fork_{k}", v)
            for k, v in self.fork_parts.items()
            if hasattr(v, "__bom__")
        ]
        for name, p in items:
            d = p.__bom__()
            d["name"] = name
            rows.append(d)
        return rows

    def mass(self) -> Dict[str, float]:
        """Mass in kg: ``frame`` (tubes, shell, head tube, dropouts, mounts,
        lugs, braze), ``fork`` (without the crown block's fillets) and ``total``."""
        frame = fork = 0.0
        for row in self.bom():
            if row["name"].startswith("fork_"):
                fork += row["mass_kg"]
            else:
                frame += row["mass_kg"]
        return {
            "frame": round(frame, 3),
            "fork": round(fork, 3),
            "total": round(frame + fork, 3),
        }


def _sub_spec(spec, total: float, t0: float, t1: float):
    """A straight-gauge stay section from ``t0`` to ``t1`` of a ``total``-long
    stay (its OD taper sampled at both ends)."""
    from .tubes import TubeSpec

    a, b = spec.od_at(t0, total), spec.od_at(t1, total)
    w = spec.wall_at(t0, total)
    return TubeSpec(
        a,
        (w, w, w),
        (0.0, 0.0),
        spec.taper,
        b if abs(b - a) > 1e-6 else None,
        (0.0, t1 - t0) if abs(b - a) > 1e-6 else None,
        spec.name,
    )


def _stay_gap(points, spec, axle, R, w) -> float:
    total = sum(float(np.linalg.norm(q - p)) for p, q in zip(points, points[1:]))
    best, acc = 1e9, 0.0
    for p, q in zip(points, points[1:]):
        L = float(np.linalg.norm(q - p))
        for f in np.linspace(0.0, 1.0, 60):
            t = acc + f * L
            if t > total - STAY_SETBACK:
                break
            x = p + (q - p) * f
            best = min(best, _torus_gap(x, axle, R, w) - spec.od_at(t, total) / 2.0)
        acc += L
    return best


def _stay_kink(A, B, spec, axle, R, w, sgn, target: float = MIN_TYRE_CLEARANCE + 1.0):
    """The kink point that bends a straight stay ``A``->``B`` outward just
    enough to clear the tyre by ``target`` mm, or None when it is straight
    enough already (or no bend under 80 mm helps)."""
    if _stay_gap([A, B], spec, axle, R, w) >= target:
        return None
    total = float(np.linalg.norm(B - A))
    best_s, best = 0.5, 1e9
    for s in np.linspace(0.05, 0.95, 91):
        x = A + (B - A) * s
        gap = _torus_gap(x, axle, R, w) - spec.od_at(s * total, total) / 2.0
        if gap < best:
            best, best_s = gap, float(s)
    K0 = A + (B - A) * best_s
    lo, hi = 0.0, 80.0
    if (
        _stay_gap([A, K0 + np.array([0.0, sgn * hi, 0.0]), B], spec, axle, R, w)
        < target
    ):
        return None
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        K = K0 + np.array([0.0, sgn * mid, 0.0])
        lo, hi = (
            (mid, hi) if _stay_gap([A, K, B], spec, axle, R, w) < target else (lo, mid)
        )
    return K0 + np.array([0.0, sgn * hi, 0.0])


def _anchor(name, pos, z=None):
    from cadbuildr.foundation import make_anchor

    if z is None:
        return make_anchor(name, tuple(float(v) for v in pos))
    return make_anchor(
        name, tuple(float(v) for v in pos), z_axis=tuple(float(v) for v in z)
    )


def rear_axle_lookup(key: str):
    return rear_axle(key)


def front_axle_lookup(key: str):
    return front_axle(key)


def tubeset_lookup(key: str):
    return tubeset(key)
