"""Physical hold coverage independent of a backend's reduced coordinate tree."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class JointHoldLayout:
    """Named physical holds and the subset retained by a numerical model.

    Values are SI positions from one coherent capture. Active coordinates must
    never be held. Omitted coordinates remain part of physical drift evidence;
    omission does not authorize removing collision geometry from a robot model.
    """

    active_joint_names: tuple[str, ...]
    held_joint_names: tuple[str, ...]
    modeled_hold_names: tuple[str, ...]

    def __post_init__(self) -> None:
        for names in (self.active_joint_names, self.held_joint_names, self.modeled_hold_names):
            if type(names) is not tuple or any(type(n) is not str or not n or n != n.strip() for n in names):
                raise ValueError("joint hold layouts require tuples of non-empty joint names")
            if len(names) != len(set(names)):
                raise ValueError("joint hold layouts require unique joint names")
        if set(self.active_joint_names) & set(self.held_joint_names):
            raise ValueError("active joints cannot also be held")
        if not set(self.modeled_hold_names) <= set(self.held_joint_names):
            raise ValueError("modeled holds must be covered by physical holds")

    def project(self, positions: tuple[tuple[str, float], ...]) -> tuple[tuple[str, float], ...]:
        """Validate complete physical evidence before projecting to the model."""
        values = dict(positions)
        if len(values) != len(positions) or set(values) != set(self.held_joint_names):
            raise ValueError("captured positions must exactly cover physical held joints")
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
               for v in values.values()):
            raise ValueError("captured hold positions must be finite SI values")
        return tuple((name, float(values[name])) for name in sorted(self.modeled_hold_names))


__all__ = ["JointHoldLayout"]
