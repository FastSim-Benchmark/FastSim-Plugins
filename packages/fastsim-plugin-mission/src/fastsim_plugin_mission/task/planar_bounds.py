"""Continuous yaw bounds for a captured, rebased manipulation request."""
from __future__ import annotations

import math
from collections.abc import Iterable


def local_yaw_bounds(lower: float, upper: float, anchor: float) -> tuple[float, float]:
    if (any(isinstance(v, bool) or not math.isfinite(v) for v in (lower, upper, anchor))
            or lower > upper):
        raise ValueError("yaw bounds require ordered finite SI limits and anchor")
    return lower - anchor, upper - anchor


def validate_yaw_path(values: Iterable[float], bounds: tuple[float, float]) -> None:
    """Reject physical overshoot, allowing only float32 representation roundoff."""
    lower, upper = bounds
    local_yaw_bounds(lower, upper, 0.0)
    tolerance = 4 * 2**-23 * max(1.0, abs(lower), abs(upper))
    for value in values:
        if not math.isfinite(value) or not lower - tolerance <= value <= upper + tolerance:
            raise ValueError(f"manipulation physical yaw {value} exceeds bounds [{lower}, {upper}]")
