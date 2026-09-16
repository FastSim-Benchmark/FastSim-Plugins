from __future__ import annotations

import copy
import math
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True, slots=True)
class LulaConfig:
    """Static robot-model and task-space trajectory inputs for Lula."""

    robot_description_path: str | Path | None
    urdf_path: str | Path
    end_effector_frame: str
    robot_root_frame: str | None = None
    meters_per_stage_unit: float = 1.0
    position_tolerance: float | None = None
    orientation_tolerance: float | None = None
    interpolation_dt: float = 1.0 / 60.0
    cspace_velocity_limits: tuple[float, ...] | None = None
    cspace_acceleration_limits: tuple[float, ...] | None = None
    cspace_jerk_limits: tuple[float, ...] | None = None
    min_time_span: float = 0.05
    max_trajectory_waypoints: int = 4096
    robot_description: Mapping[str, object] | None = None
    capture_lock_joints: tuple[str, ...] = ()
    joint_weights: Mapping[str, float] | None = None
    tool_frames: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.joint_weights is not None:
            if self.robot_description is None or self.meters_per_stage_unit != 1.0:
                raise ValueError("joint_weights require a generated SI robot description")
            weights = dict(self.joint_weights)
            if any(not isinstance(name, str) or not name or isinstance(value, bool)
                   or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0
                   for name, value in weights.items()):
                raise ValueError("joint_weights must contain named positive finite preferences")
            object.__setattr__(self, "joint_weights", weights)
        locks = tuple(self.capture_lock_joints)
        if len(set(locks)) != len(locks) or any(not isinstance(n, str) or not n.strip() for n in locks):
            raise ValueError("capture_lock_joints must contain unique explicit names")
        if locks and (self.robot_description is None or self.meters_per_stage_unit != 1.0):
            raise ValueError("captured locks require a generated SI robot description")
        object.__setattr__(self, "capture_lock_joints", locks)
        if (self.robot_description_path is None) == (self.robot_description is None):
            raise ValueError("provide exactly one robot_description_path or robot_description")
        if self.robot_description_path is not None and not isinstance(self.robot_description_path, (str, Path)):
            raise TypeError("robot_description_path must be a path")
        if self.robot_description is not None:
            if not isinstance(self.robot_description, Mapping):
                raise TypeError("robot_description must be a mapping")
            object.__setattr__(self, "robot_description", copy.deepcopy(dict(self.robot_description)))
        if not isinstance(self.urdf_path, (str, Path)):
            raise TypeError("urdf_path must be a path")
        if not isinstance(self.end_effector_frame, str) or not self.end_effector_frame.strip():
            raise ValueError("end_effector_frame must be a non-empty string")
        tools = tuple(self.tool_frames) or (self.end_effector_frame,)
        if (len(set(tools)) != len(tools) or self.end_effector_frame not in tools
                or any(not isinstance(frame, str) or not frame or frame != frame.strip() for frame in tools)):
            raise ValueError("tool_frames must contain unique exact frames including the default EE")
        object.__setattr__(self, "tool_frames", tools)
        if self.robot_root_frame is not None:
            if not isinstance(self.robot_root_frame, str) or not self.robot_root_frame.strip():
                raise ValueError("robot_root_frame must be a non-empty string when provided")
            object.__setattr__(self, "robot_root_frame", self.robot_root_frame.strip())
        for name in ("meters_per_stage_unit", "interpolation_dt", "min_time_span"):
            scalar_value = float(getattr(self, name))
            if not math.isfinite(scalar_value) or scalar_value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
            object.__setattr__(self, name, scalar_value)
        for name in ("position_tolerance", "orientation_tolerance"):
            value = getattr(self, name)
            if value is None:
                continue
            tolerance = float(value)
            if not math.isfinite(tolerance) or tolerance < 0.0:
                raise ValueError(f"{name} must be finite and non-negative")
            object.__setattr__(self, name, tolerance)
        for name in (
            "cspace_velocity_limits",
            "cspace_acceleration_limits",
            "cspace_jerk_limits",
        ):
            values = getattr(self, name)
            if values is None:
                continue
            limits = tuple(float(value) for value in values)
            if not limits or any(not math.isfinite(value) or value <= 0.0 for value in limits):
                raise ValueError(f"{name} must contain finite positive values")
            object.__setattr__(self, name, limits)
        if type(self.max_trajectory_waypoints) is not int:
            raise TypeError("max_trajectory_waypoints must be an int")
        if self.max_trajectory_waypoints < 2:
            raise ValueError("max_trajectory_waypoints must be at least 2")


__all__ = ["LulaConfig"]
