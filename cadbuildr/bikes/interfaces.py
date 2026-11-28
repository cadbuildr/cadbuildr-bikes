"""Bike interface types and their mate rules.

* ``SteeringSeat(lower, races)`` — the head tube's lower headset cup at the
  crown-race seat, +Z up the steering axis <-> ``CrownRace(race,
  steerer)`` on a fork crown: **revolute** about the steering axis
  (``angle`` = steering angle); the race code (SHIS 30 / 40) must be one
  the lower cup takes.
* ``AxleMount(axle, spacing)`` — the axle centre between a pair of
  dropouts, +Z to the left (non-drive) side <-> ``HubAxle(axle,
  spacing)`` on a wheel hub: **revolute** (``angle`` = wheel rotation),
  same axle standard.
* ``BBShellBore(standard, width)`` — BB shell axis at the shell centre,
  +Z to the drive side <-> ``BottomBracket(standard)`` (cups / bearings):
  rigid, same standard.
* ``SeatpostBore(d)`` — top of the seat tube, +Z out <-> ``Seatpost(d)``
  (insertion mark on a post, +Z down the post): **slider** along the tube
  (``offset`` = extra insertion), same diameter.
* ``BrakeMount(standard, rotor)`` — a disc caliper mount face, +Z out of
  the face <-> ``BrakeCaliper(standard, rotor)``: rigid, same mount
  standard and rotor size.
"""

from __future__ import annotations

from cadbuildr.foundation.interfaces import Interface, mate_rule

__all__ = [
    "AxleMount",
    "BBShellBore",
    "BottomBracket",
    "BrakeCaliper",
    "BrakeMount",
    "CrownRace",
    "HubAxle",
    "Seatpost",
    "SeatpostBore",
    "SteeringSeat",
]


class SteeringSeat(Interface):
    """Lower headset cup of a head tube at the crown-race seat (+Z up the steering axis)."""

    PARAMS = ("lower", "races")
    ROLE = "female"
    AXISYMMETRIC = True


class CrownRace(Interface):
    """Crown-race seat of a fork (+Z up the steerer)."""

    PARAMS = ("race", "steerer")
    ROLE = "male"
    AXISYMMETRIC = True


class AxleMount(Interface):
    """Axle centre of a dropout pair (+Z along the axle to the left side)."""

    PARAMS = ("axle", "spacing")
    ROLE = "female"
    AXISYMMETRIC = True


class HubAxle(Interface):
    """Axle centre of a wheel hub (+Z along the axle to the left side)."""

    PARAMS = ("axle", "spacing")
    ROLE = "male"
    AXISYMMETRIC = True


class BBShellBore(Interface):
    """Bottom-bracket shell axis at the shell centre (+Z to the drive side)."""

    PARAMS = ("standard", "width")
    ROLE = "female"
    AXISYMMETRIC = True


class BottomBracket(Interface):
    """A bottom bracket (cups + bearings) centre (+Z to the drive side)."""

    PARAMS = ("standard",)
    ROLE = "male"
    AXISYMMETRIC = True


class SeatpostBore(Interface):
    """Top of a seat tube (+Z out of the tube)."""

    PARAMS = ("d",)
    ROLE = "female"
    AXISYMMETRIC = True


class Seatpost(Interface):
    """Minimum-insertion mark of a seat post (+Z down the post)."""

    PARAMS = ("d",)
    ROLE = "male"
    AXISYMMETRIC = True


class BrakeMount(Interface):
    """Disc-brake caliper mount face on a frame / fork (+Z out of the face)."""

    PARAMS = ("standard", "rotor")
    ROLE = "female"


class BrakeCaliper(Interface):
    """Mounting face of a disc-brake caliper (+Z out of the face)."""

    PARAMS = ("standard", "rotor")
    ROLE = "male"


@mate_rule(CrownRace, SteeringSeat, joint="revolute", flip=False)
def fork_in_head_tube(race, seat, ctx):
    """A fork turning in its head tube about the steering axis (angle)."""
    races = seat.races or ()
    ctx.require(
        str(race.race) in [str(r) for r in races],
        f"a {race.race} crown race does not fit a {seat.lower} lower cup "
        f"(takes {'/'.join(map(str, races))})",
    )
    return None


@mate_rule(HubAxle, AxleMount, joint="revolute", flip=False, equal=["axle", "spacing"])
def wheel_in_dropouts(hub, mount, ctx):
    """A wheel turning on its axle between the dropouts (angle)."""
    return None


@mate_rule(BottomBracket, BBShellBore, flip=False, equal=["standard"])
def bb_in_shell(bb, shell, ctx):
    """A bottom bracket fitted in its shell."""
    return None


@mate_rule(Seatpost, SeatpostBore, joint="slider", equal=["d"])
def post_in_seat_tube(post, bore, ctx):
    """A seat post in the seat tube (offset = extra insertion)."""
    return None


@mate_rule(BrakeCaliper, BrakeMount, equal=["standard", "rotor"])
def caliper_on_mount(caliper, mount, ctx):
    """A disc caliper bolted to its mount."""
    return None
