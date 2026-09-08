from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType


@dataclass(frozen=True, slots=True)
class WholeBodyQPConfig:
    urdf_path: str
    tool_frame: str
    reference_link: str
    dt: float = 0.02
    safe_distance: float = 0.02
    activation_distance: float = 0.12
    max_iterations: int = 1500
    joint_motion: Mapping[str, Mapping[str, float]] = field(default_factory=dict)
    excluded_frame_pairs: tuple[tuple[str, str], ...] = ()
    held_joints: tuple[str, ...] = ()
    held_joint_targets: Mapping[str, float] = field(default_factory=dict)
    max_tracking_error_si: float = 0.05
    allowed_static_contacts: Mapping[str, tuple[str, ...]] = field(default_factory=dict)
    alignment_tolerance_m: float = 0.002
    alignment_tolerance_rad: float = 0.01

    def __post_init__(self) -> None:
        for name in ("urdf_path", "tool_frame", "reference_link"):
            if not isinstance(getattr(self, name), str) or not getattr(self, name).strip():
                raise ValueError(f"{name} must be a nonempty string")
        for name in (
            "dt",
            "safe_distance",
            "activation_distance",
            "alignment_tolerance_m",
            "alignment_tolerance_rad",
            "max_tracking_error_si",
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if self.dt > 0.25 or self.activation_distance <= self.safe_distance:
            raise ValueError("dt must be <= 0.25 and activation distance must exceed safe distance")
        if type(self.max_iterations) is not int or not 1 <= self.max_iterations <= 100000:
            raise ValueError("max_iterations must be an integer in [1, 100000]")
        prefs: dict[str, Mapping[str, float]] = {}
        for name, values in self.joint_motion.items():
            if set(values) - {"speed_limit", "weight", "acceleration_scale"}:
                raise ValueError(f"unknown joint preference for {name}")
            if any(not math.isfinite(v) or v <= 0 for v in values.values()):
                raise ValueError("joint preferences must be finite and positive; base disabling is not implicit")
            prefs[name] = MappingProxyType(dict(values))
        pairs = tuple(tuple(pair) for pair in self.excluded_frame_pairs)
        if any(len(pair) != 2 or any(not isinstance(name, str) or not name for name in pair) for pair in pairs):
            raise ValueError("excluded_frame_pairs must contain pairs of frame names")
        object.__setattr__(self, "joint_motion", MappingProxyType(prefs))
        object.__setattr__(self, "excluded_frame_pairs", pairs)
        object.__setattr__(self, "held_joints", tuple(self.held_joints))
        if set(self.held_joint_targets) - set(self.held_joints):
            raise ValueError("held_joint_targets must name explicitly held_joints")
        if any(
            isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
            for value in self.held_joint_targets.values()
        ):
            raise ValueError("held_joint_targets must be finite")
        object.__setattr__(self, "held_joint_targets", MappingProxyType(dict(self.held_joint_targets)))
        object.__setattr__(
            self,
            "allowed_static_contacts",
            MappingProxyType({name: tuple(frames) for name, frames in self.allowed_static_contacts.items()}),
        )
