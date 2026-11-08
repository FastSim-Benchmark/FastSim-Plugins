from __future__ import annotations

import math
import re
from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType


@dataclass(frozen=True, slots=True)
class EffectorPreset:
    frame: str
    contact_frames: tuple[str, ...]
    point: tuple[float, float, float] = (0.0, 0.0, 0.0)
    open_joints: Mapping[str, float] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not isinstance(self.frame, str) or not self.frame.strip():
            raise ValueError("effector.frame must be nonempty")
        if isinstance(self.contact_frames, str) or not self.contact_frames:
            raise ValueError("effector.contact_frames must be a nonempty sequence")
        names = tuple(self.contact_frames)
        if any(not isinstance(n, str) or not n.strip() for n in names) or len(set(names)) != len(names):
            raise ValueError("effector.contact_frames must be unique nonempty names")
        if len(self.point) != 3 or any(isinstance(v, bool) or not isinstance(v, (int, float))
                                     or not math.isfinite(v) for v in self.point):
            raise ValueError("effector.point must be a finite local 3-vector")
        if any(not isinstance(n, str) or not n.strip() or isinstance(v, bool)
               or not isinstance(v, (int, float)) or not math.isfinite(v) for n, v in self.open_joints.items()):
            raise ValueError("effector.open_joints must contain named finite targets")
        object.__setattr__(self, "contact_frames", names)
        object.__setattr__(self, "point", tuple(self.point))
        object.__setattr__(self, "open_joints", MappingProxyType(dict(self.open_joints)))


@dataclass(frozen=True, slots=True)
class WholeBodyQPConfig:
    urdf_path: str
    tool_frame: str
    dt: float = 0.02
    safe_distance: float = 0.02
    activation_distance: float = 0.12
    max_iterations: int = 1500
    obstacle_capacity: int = 256
    joint_motion: Mapping[str, Mapping[str, float]] = field(default_factory=dict)
    excluded_frame_pairs: tuple[tuple[str, str], ...] = ()
    held_joints: tuple[str, ...] = ()
    held_joint_targets: Mapping[str, float] = field(default_factory=dict)
    max_tracking_error_si: float = 0.05
    allowed_static_contacts: Mapping[str, tuple[str, ...]] = field(default_factory=dict)
    alignment_tolerance_m: float = 0.002
    alignment_tolerance_rad: float = 0.01
    effectors: Mapping[str, EffectorPreset] = field(default_factory=dict)
    geometry_backend: str = "cpu"
    geometry_device: str | None = None
    tool_frames: tuple[str, ...] = ()
    velocity_smoothing_scale: float = 1.0
    pipelined_execution: bool = False
    continuation_horizon_s: float = 0.0
    full_trajectory_duration_s: float = 0.0
    full_trajectory_knots: int = 61
    full_trajectory_posture_weights: Mapping[str, float] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not isinstance(self.full_trajectory_posture_weights, Mapping):
            raise ValueError("full_trajectory_posture_weights must be a joint-to-weight mapping")
        posture = dict(self.full_trajectory_posture_weights)
        if any(not isinstance(n, str) or not n or n != n.strip()
               or isinstance(v, bool) or not isinstance(v, (int, float))
               or not math.isfinite(v) or v < 0 for n, v in posture.items()):
            raise ValueError("full_trajectory_posture_weights requires exact joint names and finite nonnegative weights")
        object.__setattr__(self, "full_trajectory_posture_weights", MappingProxyType(posture))
        if (isinstance(self.full_trajectory_duration_s, bool)
                or not isinstance(self.full_trajectory_duration_s, (int, float))
                or not math.isfinite(self.full_trajectory_duration_s)
                or not 0 <= self.full_trajectory_duration_s <= 120):
            raise ValueError("full_trajectory_duration_s must be finite in [0, 120]")
        if type(self.full_trajectory_knots) is not int or not 5 <= self.full_trajectory_knots <= 241:
            raise ValueError("full_trajectory_knots must be an integer in [5, 241]")
        if self.full_trajectory_duration_s and (self.pipelined_execution or self.continuation_horizon_s):
            raise ValueError("full trajectory cannot also use pipeline or continuation")
        if (isinstance(self.continuation_horizon_s, bool)
                or not isinstance(self.continuation_horizon_s, (int, float))
                or not math.isfinite(self.continuation_horizon_s)
                or not 0. <= self.continuation_horizon_s <= .1):
            raise ValueError("continuation_horizon_s must be in [0, 0.1]")
        if self.continuation_horizon_s and not self.pipelined_execution:
            raise ValueError("short continuation requires pipelined_execution")
        if type(self.pipelined_execution) is not bool:
            raise ValueError("pipelined_execution must be a boolean")
        if (isinstance(self.velocity_smoothing_scale, bool)
                or not isinstance(self.velocity_smoothing_scale, (int, float))
                or not math.isfinite(self.velocity_smoothing_scale)
                or self.velocity_smoothing_scale < 0):
            raise ValueError("velocity_smoothing_scale must be finite and nonnegative")
        tools = tuple(self.tool_frames)
        if tools and (self.tool_frame not in tools or len(set(tools)) != len(tools)
                      or any(not isinstance(frame, str) or not frame or frame != frame.strip() for frame in tools)):
            raise ValueError("tool_frames must contain unique exact frames including the default EE")
        object.__setattr__(self, "tool_frames", tools)
        if self.geometry_backend not in ("cpu", "cuda"):
            raise ValueError("geometry_backend must be cpu or cuda")
        if self.geometry_device is not None and (
            self.geometry_backend != "cuda"
            or not isinstance(self.geometry_device, str)
            or re.fullmatch(r"cuda(?::[0-9]+)?", self.geometry_device) is None
        ):
            raise ValueError("geometry_device requires backend=cuda and cuda or cuda:N")
        for name in ("urdf_path", "tool_frame"):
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
        if type(self.obstacle_capacity) is not int or not 0 <= self.obstacle_capacity <= 4096:
            raise ValueError("obstacle_capacity must be an integer in [0, 4096]")
        effectors = {}
        for name, value in self.effectors.items():
            if not isinstance(name, str) or not name.strip():
                raise ValueError("effector preset name must be nonempty")
            effectors[name] = value if isinstance(value, EffectorPreset) else EffectorPreset(**value)
        object.__setattr__(self, "effectors", MappingProxyType(effectors))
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
