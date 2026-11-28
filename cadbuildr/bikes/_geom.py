"""Vector helpers and the sketch-plane / lathe helpers the parts share."""

from __future__ import annotations

import itertools
import math
from typing import Any, Iterable, Sequence, Tuple

import numpy as np

from cadbuildr.foundation import (
    Axis,
    BoolParameter,
    Circle,
    Extrusion,
    Frame,
    Lathe,
    Line,
    Plane,
    Point,
    Sketch,
    StringParameter,
)
from cadbuildr.foundation.math_utils import rotation_matrix_to_quaternion

_COUNTER = itertools.count()
Pt = Tuple[float, float]


def unit(v: Sequence[float]) -> np.ndarray:
    a = np.asarray(v, dtype=float)
    n = float(np.linalg.norm(a))
    if n < 1e-12:
        raise ValueError("zero-length direction")
    return a / n


def perp(z: Sequence[float]) -> np.ndarray:
    """A unit vector perpendicular to ``z`` (stable choice)."""
    z = unit(z)
    trial = np.array([0.0, 1.0, 0.0]) if abs(z[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
    return unit(trial - z * float(np.dot(trial, z)))


def basis(z: Sequence[float], x_hint: Sequence[float] | None = None) -> np.ndarray:
    """Rows x, y, z of a right-handed frame with +Z = ``z`` (+X toward ``x_hint``)."""
    z = unit(z)
    if x_hint is None:
        x = perp(z)
    else:
        x = np.asarray(x_hint, dtype=float) - z * float(np.dot(x_hint, z))
        x = unit(x) if np.linalg.norm(x) > 1e-9 else perp(z)
    y = np.cross(z, x)
    return np.array([x, y, z])


def plane(
    part: Any,
    origin: Sequence[float] = (0.0, 0.0, 0.0),
    normal: Sequence[float] = (0.0, 0.0, 1.0),
    x_dir: Sequence[float] | None = None,
    name: str = "bk",
) -> Plane:
    """A sketch plane in ``part``'s frame (origin, normal = +Z, in-plane X)."""
    b = basis(normal, x_dir)
    q = rotation_matrix_to_quaternion(b.T)
    tag = f"{name}_{next(_COUNTER)}"
    frame = Frame(
        top_frame=part.frame,
        name=StringParameter(value=f"frame_{tag}"),
        display=BoolParameter(value=False),
        position=[float(v) for v in origin],
        quaternion=[float(v) for v in q],
    )
    return Plane(
        frame=frame, name=StringParameter(value=tag), display=BoolParameter(value=False)
    )


def dedupe(pts: Sequence[Pt], tol: float = 1e-7) -> list:
    """``pts`` without consecutive duplicates (and without a repeated first
    point at the end): zero-length edges break kernel faces."""
    out: list = []
    for x, y in pts:
        if out and abs(out[-1][0] - x) < tol and abs(out[-1][1] - y) < tol:
            continue
        out.append((float(x), float(y)))
    while (
        len(out) > 1
        and abs(out[0][0] - out[-1][0]) < tol
        and abs(out[0][1] - out[-1][1]) < tol
    ):
        out.pop()
    return out


def polygon(sketch: Sketch, pts: Sequence[Pt]) -> Any:
    pts = dedupe(pts)
    if len(pts) < 3:
        raise ValueError("polygon needs at least 3 distinct points")
    sketch.pencil.move_to(float(pts[0][0]), float(pts[0][1]))
    for x, y in pts[1:]:
        sketch.pencil.line_to(float(x), float(y))
    return sketch.pencil.close()


def lathe(
    part: Any,
    origin: Sequence[float],
    axis: Sequence[float],
    profile: Sequence[Pt],
    cut: bool = False,
    radial: Sequence[float] | None = None,
    angle: float | None = None,
) -> Lathe:
    """Revolve ``profile`` = [(r, t), ...] (r radial, t along ``axis`` from
    ``origin``, part coordinates) about the axis and add it to ``part``."""
    ax = unit(axis)
    r_dir = perp(ax) if radial is None else unit(radial)
    normal = np.cross(r_dir, ax)  # sketch x = radial, y = axis
    pl = plane(part, origin, normal, r_dir)
    sk = Sketch(pl)
    shape = polygon(sk, profile)
    kwargs = {"cut": True} if cut else {}
    if angle is not None:
        kwargs["angle"] = float(angle)
    op = Lathe(shape, Axis(Line(Point(sk, 0.0, 0.0), Point(sk, 0.0, 1.0))), **kwargs)
    part.add_operation(op)
    return op


def extrude_circle(
    part: Any,
    origin: Sequence[float],
    normal: Sequence[float],
    r: float,
    z0: float,
    z1: float,
    cut: bool = False,
    center: Pt = (0.0, 0.0),
) -> Extrusion:
    sk = Sketch(plane(part, origin, normal))
    op = Extrusion(
        Circle(Point(sk, center[0], center[1]), float(r)), float(z0), float(z1), cut=cut
    )
    part.add_operation(op)
    return op


def extrude_polygon(
    part: Any,
    origin: Sequence[float],
    normal: Sequence[float],
    x_dir: Sequence[float],
    pts: Sequence[Pt],
    z0: float,
    z1: float,
    cut: bool = False,
) -> Extrusion:
    sk = Sketch(plane(part, origin, normal, x_dir))
    op = Extrusion(polygon(sk, pts), float(z0), float(z1), cut=cut)
    part.add_operation(op)
    return op


def arc_points(
    cx: float, cy: float, r: float, a0: float, a1: float, n: int = 12
) -> list:
    """Points on an arc (degrees, inclusive)."""
    return [
        (
            cx + r * math.cos(math.radians(a0 + (a1 - a0) * i / n)),
            cy + r * math.sin(math.radians(a0 + (a1 - a0) * i / n)),
        )
        for i in range(n + 1)
    ]


def poly_area(pts: Iterable[Pt]) -> float:
    p = list(pts)
    return 0.5 * abs(
        sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(p, p[1:] + p[:1]))
    )


def revolved_volume(profile: Sequence[Pt]) -> float:
    """Volume of a closed (r, t) profile revolved 360 deg about t (Pappus)."""
    p = list(profile)
    a = 0.0
    m = 0.0
    for (x0, y0), (x1, y1) in zip(p, p[1:] + p[:1]):
        c = x0 * y1 - x1 * y0
        a += c
        m += (x0 + x1) * c
    a *= 0.5
    if abs(a) < 1e-12:
        return 0.0
    cx = m / (6.0 * a)
    return abs(2.0 * math.pi * cx * a)


def euler_frame(b: np.ndarray) -> dict:
    """z_axis / x_axis kwargs for ``ground`` from basis rows."""
    return {"z_axis": [float(v) for v in b[2]], "x_axis": [float(v) for v in b[0]]}
