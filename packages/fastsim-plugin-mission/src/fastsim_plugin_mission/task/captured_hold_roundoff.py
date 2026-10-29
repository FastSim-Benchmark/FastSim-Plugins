"""Bounded numerical projection of captured holds, preserving raw observations."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class CapturedHoldCorrection:
    """Separate numerical hold correction from the original captured position."""

    joint_id: str
    original_position: float
    corrected_position: float
    delta_si: float
    budget_si: float
    lower: float | None
    upper: float | None


class _CapturedHoldBudgetExceeded(ValueError):
    """Retain the exact failed comparison without admitting a correction."""

    def __init__(self, rejection: CapturedHoldCorrection) -> None:
        self.rejection = rejection
        super().__init__(
            f"captured held position exceeds numerical correction budget: {rejection.joint_id}",
        )


def _finite_position(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def project_captured_holds(
    positions: Mapping[str, float],
    bounds: Mapping[str, tuple[float | None, float | None]],
    held_joints: tuple[str, ...],
    *,
    excluded_joints: tuple[str, ...] = (),
) -> tuple[dict[str, float], tuple[CapturedHoldCorrection, ...]]:
    """Project tiny held-coordinate excursions onto unchanged physical bounds.

    The budget follows the existing constant-coordinate float32 roundoff rule,
    capped at the native projection precision of 1e-6 SI. It is not a one-ULP
    rule. Active and excluded coordinates are copied unchanged. The caller keeps
    the original capture and separately binds this numerical copy to its solver;
    this function does not change a physical state or authorize a command.
    """
    corrected = dict(positions)
    if any(not _finite_position(value) for value in corrected.values()):
        raise ValueError("captured positions must be finite SI values")
    if len(set(held_joints)) != len(held_joints):
        raise ValueError("captured held joints must be unique")
    if any(name not in corrected for name in held_joints):
        raise ValueError("captured positions omit a held joint")

    excluded = set(excluded_joints)
    corrections = []
    for name in held_joints:
        if name in excluded:
            continue
        if name not in bounds:
            raise ValueError(f"captured bounds omit held joint: {name}")
        interval = bounds[name]
        if (not isinstance(interval, (tuple, list)) or len(interval) != 2
                or any(value is not None and not _finite_position(value) for value in interval)):
            raise ValueError(f"captured position bounds must be finite or unbounded: {name}")
        lower, upper = interval
        if lower is not None and upper is not None and lower > upper:
            raise ValueError(f"captured lower position bound exceeds upper bound: {name}")
        original = corrected[name]
        boundary = (lower if lower is not None and original < lower
                    else upper if upper is not None and original > upper else None)
        if boundary is None:
            continue
        budget = min(1e-6, 4 * 2**-23 * max(1.0, abs(boundary)))
        delta = boundary - original
        if abs(delta) > budget:
            raise _CapturedHoldBudgetExceeded(
                CapturedHoldCorrection(name, original, boundary, delta, budget, lower, upper),
            )
        corrected[name] = boundary
        corrections.append(CapturedHoldCorrection(name, original, boundary, delta, budget, lower, upper))
    return corrected, tuple(corrections)
