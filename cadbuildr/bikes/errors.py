"""Named errors of cadbuildr-bikes. Every message says what to change."""

from __future__ import annotations

__all__ = [
    "BikeError",
    "ButtingError",
    "GeometryError",
    "IncompatibleStandard",
    "MitreError",
    "UnknownStandard",
]


class BikeError(ValueError):
    """Base class of every cadbuildr-bikes error (a ``ValueError``)."""


class GeometryError(BikeError):
    """The frame geometry inputs cannot describe a real frame (a fork offset
    longer than the fork, a chainstay shorter than the BB drop, a top tube
    that never meets the seat tube...)."""


class UnknownStandard(BikeError, KeyError):
    """A standard / preset name that is not in the library's tables."""

    def __init__(self, kind: str, name: object, options) -> None:
        self.kind, self.name, self.options = kind, name, list(options)
        super().__init__(
            f"unknown {kind} {name!r}; choose one of: {', '.join(map(str, self.options))}"
        )

    def __str__(self) -> str:  # KeyError would repr() the message
        return self.args[0]


class IncompatibleStandard(BikeError):
    """Two interface standards that do not go together (a tapered fork in a
    straight 1-1/8" head tube, a 27.2 mm post in a 34.9 mm seat tube...)."""


class ButtingError(BikeError):
    """A butted tube is cut shorter than its butts and tapers."""


class MitreError(BikeError):
    """A tube cannot be mitred (saddle-cut) onto the tube it meets: the
    branch is larger than the host, or its end does not sit inside it."""
