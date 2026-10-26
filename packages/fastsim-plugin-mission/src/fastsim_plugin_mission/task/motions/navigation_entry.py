"""Bounded planar entry proposals; execution always requires collision planning."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class NavigationEntryRecovery:
    solver_profile: str
    offsets: tuple[tuple[float, float], ...]
    timeout_s: float = 60.0

    def __post_init__(self) -> None:
        if (
            type(self.solver_profile) is not str
            or not self.solver_profile.strip()
            or self.solver_profile != self.solver_profile.strip()
        ):
            raise ValueError("entry_recovery requires a solver_profile")
        if not 1 <= len(self.offsets) <= 16:
            raise ValueError("entry_recovery requires 1..16 base-frame XY offsets")
        frozen = []
        for offset in self.offsets:
            if len(offset) != 2 or any(
                isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in offset
            ):
                raise ValueError("entry_recovery offsets require two finite SI coordinates")
            if not 0 < math.hypot(*offset) <= 1.0:
                raise ValueError("entry_recovery translation must be in (0, 1] meters")
            frozen.append(tuple(float(x) for x in offset))
        if len(set(frozen)) != len(frozen):
            raise ValueError("entry_recovery offsets must be distinct")
        if (
            isinstance(self.timeout_s, bool)
            or not isinstance(self.timeout_s, (int, float))
            or not math.isfinite(self.timeout_s)
            or not 0 < self.timeout_s <= 300
        ):
            raise ValueError("entry_recovery timeout_s must be in (0, 300]")
        object.__setattr__(self, "offsets", tuple(frozen))

    def to_dict(self) -> dict[str, object]:
        return {
            "solver_profile": self.solver_profile,
            "offsets": [list(p) for p in self.offsets],
            "timeout_s": self.timeout_s,
        }


def decode_entry_recovery(value: object) -> NavigationEntryRecovery:
    if not isinstance(value, Mapping) or set(value) - {"solver_profile", "offsets", "timeout_s"}:
        raise ValueError("invalid entry_recovery fields")
    if not {"solver_profile", "offsets"} <= set(value):
        raise ValueError("entry_recovery requires solver_profile and offsets")
    offsets = value["offsets"]
    if not isinstance(offsets, (list, tuple)) or any(not isinstance(p, (list, tuple)) for p in offsets):
        raise ValueError("entry_recovery offsets must be an array of XY arrays")
    return NavigationEntryRecovery(
        value["solver_profile"], tuple(tuple(p) for p in offsets), value.get("timeout_s", 60.0)
    )


def translated_start(x: float, y: float, yaw: float, offset: tuple[float, float]) -> tuple[float, float, float]:
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return x + cosine * offset[0] - sine * offset[1], y + sine * offset[0] + cosine * offset[1], yaw
