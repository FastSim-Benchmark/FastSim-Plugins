"""Numeric motion constraints on an already constructed robot model."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType


@dataclass(frozen=True, slots=True)
class MotionConfiguration:
    """Replace a motion's limits and captured holds, keeping the model fixed.

    Nonempty limit maps cover the entire solver coordinate order. Empty maps
    restore construction limits; an empty held_positions map releases motion
    holds. Values use SI units. Capturing hold values belongs to the caller.
    """

    velocity_limits: Mapping[str, float] = field(default_factory=dict)
    acceleration_limits: Mapping[str, float] = field(default_factory=dict)
    jerk_limits: Mapping[str, float] = field(default_factory=dict)
    held_positions: Mapping[str, float] = field(default_factory=dict)

    def __post_init__(self) -> None:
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
