"""Numeric motion constraints on an already constructed robot model."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType


@dataclass(frozen=True, slots=True)
class MotionConfiguration:
    """Replace a motion's limits and captured holds, keeping the model fixed.

    Nonempty velocity, acceleration and jerk maps cover every coordinate.
    Position bounds may cover a subset and only narrow construction bounds. Empty maps
    restore construction limits; an empty held_positions map releases motion
    holds. Values use SI units. Capturing hold values belongs to the caller.
    Sparse held_position_tolerances admit measured construction-limit overshoot
    only for held coordinates; explicit position_bounds remain hard. The backend
    retains measured positions instead of projecting them into the nominal range.
    """

    velocity_limits: Mapping[str, float] = field(default_factory=dict)
    acceleration_limits: Mapping[str, float] = field(default_factory=dict)
    jerk_limits: Mapping[str, float] = field(default_factory=dict)
    held_positions: Mapping[str, float] = field(default_factory=dict)
    position_bounds: Mapping[str, tuple[float, float]] = field(default_factory=dict)
    held_position_tolerances: Mapping[str, float] = field(default_factory=dict)

    def __post_init__(self) -> None:
        bounds = dict(self.position_bounds)
        for name, interval in bounds.items():
            if (not isinstance(name, str) or not name or name != name.strip()
                    or not isinstance(interval, (tuple, list)) or len(interval) != 2
                    or any(isinstance(v, bool) or not isinstance(v, (int, float))
                           or not math.isfinite(v) for v in interval)
                    or interval[0] > interval[1]):
                raise ValueError("position_bounds requires exact joint names and ordered finite SI bounds")
            bounds[name] = (float(interval[0]), float(interval[1]))
        object.__setattr__(self, "position_bounds", MappingProxyType(bounds))
        tolerances = dict(self.held_position_tolerances)
        for name, value in tolerances.items():
            if (name not in self.held_positions or isinstance(value, bool)
                    or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0):
                raise ValueError("held_position_tolerances requires held joints and finite nonnegative SI values")
        object.__setattr__(self, "held_position_tolerances", MappingProxyType(tolerances))
        for field_name in ("velocity_limits", "acceleration_limits", "jerk_limits", "held_positions"):
            values = dict(getattr(self, field_name))
            for name, value in values.items():
                if (not isinstance(name, str) or not name or name != name.strip()
                        or isinstance(value, bool) or not isinstance(value, (int, float))
                        or not math.isfinite(value) or (field_name != "held_positions" and value <= 0)):
                    raise ValueError(f"{field_name} requires exact joint names and finite SI values")
            object.__setattr__(self, field_name, MappingProxyType(values))

    def validate_joints(self, names: tuple[str, ...]) -> None:
        expected = set(names)
        for field_name in ("velocity_limits", "acceleration_limits", "jerk_limits"):
            values = getattr(self, field_name)
            if values and set(values) != expected:
                raise ValueError(f"{field_name} must cover every fixed model coordinate")
        if set(self.held_positions) - expected:
            raise ValueError("held_positions contains a joint outside the fixed model")
        if set(self.position_bounds) - expected:
            raise ValueError("position_bounds contains a joint outside the fixed model")

    def intersect_position_bounds(
        self, defaults: Mapping[str, tuple[float, float]],
    ) -> dict[str, tuple[float, float]]:
        """Narrow construction bounds, rejecting empty intersections and invalid holds."""
        self.validate_joints(tuple(defaults))
        result = dict(defaults)
        for name, (lower, upper) in self.position_bounds.items():
            lower, upper = max(lower, defaults[name][0]), min(upper, defaults[name][1])
            if lower > upper:
                raise ValueError(f"position bounds have empty intersection: {name}")
            result[name] = (lower, upper)
        for name, value in self.held_positions.items():
            # Explicit per-call bounds remain hard. A measured hold may extend
            # construction bounds only by its declared observation tolerance;
            # the caller must retain the measured geometry, never clamp it.
            tolerance = 0.0 if name in self.position_bounds else self.held_position_tolerances.get(name, 0.0)
            lower, upper = result[name]
            if max(lower - value, value - upper, 0.0) > tolerance:
                raise ValueError(f"held position exceeds effective position bounds: {name}")
        return result
