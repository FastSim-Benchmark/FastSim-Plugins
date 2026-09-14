"""Solver-independent SE(2) maps and explicit heading policies."""

from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import pairwise


def _finite_row(values: tuple[float, ...]) -> None:
    if len(values) < 3 or any(isinstance(value, bool) or not math.isfinite(value) for value in values):
        raise ValueError("planar mapping requires finite x/y/yaw rows")


@dataclass(frozen=True, slots=True)
class PlanarMapping:
    """A fixed parent-from-local anchor; trailing joint columns are preserved.

    Heading coordinates remain unwrapped. Callers choose heading policy separately.
    Derivatives use the fixed anchor rotation, never a moving body-frame rotation.
    """

    anchor: tuple[float, float, float]

    def __post_init__(self) -> None:
        anchor = tuple(self.anchor)
        if len(anchor) != 3:
            raise ValueError("planar anchor requires exactly x/y/yaw")
        _finite_row(anchor)
        object.__setattr__(self, "anchor", anchor)

    def to_parent(self, row: tuple[float, ...]) -> tuple[float, ...]:
        rotated = self.derivative_to_parent(row)
        result = tuple(self.anchor[i] + rotated[i] for i in range(3)) + rotated[3:]
        _finite_row(result)
        return result

    def to_local(self, row: tuple[float, ...]) -> tuple[float, ...]:
        _finite_row(row)
        shifted = tuple(row[i] - self.anchor[i] for i in range(3)) + row[3:]
        return self.derivative_to_local(shifted)

    def derivative_to_parent(self, row: tuple[float, ...]) -> tuple[float, ...]:
        return self._rotate(row, self.anchor[2])

    def derivative_to_local(self, row: tuple[float, ...]) -> tuple[float, ...]:
        return self._rotate(row, -self.anchor[2])

    @staticmethod
    def _rotate(row: tuple[float, ...], yaw: float) -> tuple[float, ...]:
        _finite_row(row)
        cosine, sine = math.cos(yaw), math.sin(yaw)
        result = (cosine * row[0] - sine * row[1], sine * row[0] + cosine * row[1], *row[2:])
        _finite_row(result)
        return result


def principal_yaw(delta: float) -> float:
    """Shortest signed yaw, preserving tiny deltas and the sign of half turns."""
    if not math.isfinite(delta):
        raise ValueError("yaw difference must be finite")
    if abs(delta) <= math.pi:
        return delta
    return math.atan2(math.sin(delta), math.cos(delta))


def lift_yaw_path(start: float, values: tuple[float, ...]) -> tuple[float, ...]:
    """Navigation policy: lift wrapped samples nearest the preceding heading."""
    if not math.isfinite(start):
        raise ValueError("initial yaw must be finite")
    result: list[float] = []
    previous = start
    for value in values:
        previous += principal_yaw(value - previous)
        if not math.isfinite(previous):
            raise ValueError("lifted yaw must be finite")
        result.append(previous)
    return tuple(result)


def validate_unwound_yaw_path(values: tuple[float, ...], *, tolerance: float) -> None:
    """CuRobo policy: every sample stays on the captured half-turn branch.

    Check the entire excursion, including paths which return to their start.
    This does not infer or authorize complete turns from solver output.
    """
    if not values or any(not math.isfinite(value) for value in values):
        raise ValueError("yaw path must be finite and non-empty")
    if not math.isfinite(tolerance) or tolerance < 0.0:
        raise ValueError("yaw tolerance must be finite and non-negative")
    if any(abs(value - values[0]) > math.pi + tolerance for value in values) or any(
        abs(current - previous) > math.pi + tolerance for previous, current in pairwise(values)
    ):
        raise ValueError("yaw crosses an unauthenticated periodic branch or complete turn")
