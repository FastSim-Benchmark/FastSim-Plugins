from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any


@dataclass(frozen=True, slots=True)
class CuroboConfig:
    robot_config: str | Path | Mapping[str, Any]
    device: str = "cuda"
    interpolation_dt: float = 0.0167
    collision_activation_distance: float = 0.01
    use_cuda_graph: bool = False
    warmup: bool = False
    warmup_js_trajopt: bool = True
    warmup_graph: bool = True
    seed: int = 0
    ik_num_seeds: int = 32
    motion_plan_max_attempts: int = 30
    collision_cache: Mapping[str, int] = field(default_factory=lambda: {"obb": 4096, "mesh": 4096})
    attached_object_sphere_budget: int = 16
    attached_object_sphere_radius: float | None = None
    locked_joints: Mapping[str, float] = field(default_factory=dict)
    joint_velocity_limits: Mapping[str, float] = field(default_factory=dict)
    collision_exclusion_objects: tuple[str, ...] | list[str] = ()
    world_filter_radius: float | None = 4.0
    world_filter_link: str | None = None
    mpc_use_mppi: bool = False
    mpc_use_lbfgs: bool = True
    mpc_collision_activation_distance: float = 0.001
    mpc_step_max_attempts: int = 2
    publish_model_descriptor: bool = False

    def __post_init__(self) -> None:
        if not isinstance(self.robot_config, (str, Path, Mapping)):
            raise TypeError("robot_config must be a path or mapping")
        if type(self.publish_model_descriptor) is not bool:
            raise TypeError("publish_model_descriptor must be a bool")
        if self.device not in ("cpu", "cuda"):
            raise ValueError("device must be 'cpu' or 'cuda'")
        for name in (
            "interpolation_dt",
            "collision_activation_distance",
            "mpc_collision_activation_distance",
        ):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
            object.__setattr__(self, name, value)
        if self.world_filter_radius is not None:
            radius = float(self.world_filter_radius)
            if not math.isfinite(radius) or radius < 0.0:
                raise ValueError("world_filter_radius must be finite and non-negative")
            object.__setattr__(self, "world_filter_radius", radius)
        if self.world_filter_link is not None:
            if type(self.world_filter_link) is not str:
                raise TypeError("world_filter_link must be a string or None")
            if not self.world_filter_link or self.world_filter_link != self.world_filter_link.strip():
                raise ValueError("world_filter_link must be a non-empty exact link name")
        for name in ("ik_num_seeds", "motion_plan_max_attempts", "mpc_step_max_attempts"):
            value = int(getattr(self, name))
            if value < 1:
                raise ValueError(f"{name} must be positive")
            object.__setattr__(self, name, value)
        if type(self.attached_object_sphere_budget) is not int:
            raise TypeError("attached_object_sphere_budget must be an int")
        if self.attached_object_sphere_budget < 1:
            raise ValueError("attached_object_sphere_budget must be positive")
        if self.attached_object_sphere_radius is not None:
            if isinstance(self.attached_object_sphere_radius, bool):
                raise TypeError("attached_object_sphere_radius must be a number or None")
            radius = float(self.attached_object_sphere_radius)
            if not math.isfinite(radius) or radius <= 0.0:
                raise ValueError("attached_object_sphere_radius must be finite and positive")
            object.__setattr__(self, "attached_object_sphere_radius", radius)
        locked = {str(name): float(value) for name, value in self.locked_joints.items()}
        if any(not name or not math.isfinite(value) for name, value in locked.items()):
            raise ValueError("locked_joints requires non-empty names and finite values")
        exclusions = tuple(self.collision_exclusion_objects)
        if any(type(alias) is not str or not alias or alias != alias.strip() for alias in exclusions):
            raise ValueError("collision_exclusion_objects requires non-empty exact aliases")
        if len(set(exclusions)) != len(exclusions):
            raise ValueError("collision_exclusion_objects requires unique aliases")
        cache = {str(name): int(value) for name, value in self.collision_cache.items()}
        if any(not name or value < 0 for name, value in cache.items()):
            raise ValueError("collision_cache values must be non-negative")
        object.__setattr__(self, "locked_joints", locked)
        object.__setattr__(self, "collision_exclusion_objects", exclusions)
        object.__setattr__(self, "collision_cache", cache)
        velocities = dict(self.joint_velocity_limits)
        if any(not isinstance(n, str) or not n or isinstance(v, bool) or not isinstance(v, (float, int))
               or not math.isfinite(v) or v <= 0 for n, v in velocities.items()):
            raise ValueError("joint_velocity_limits requires named finite positive bounds")
        object.__setattr__(self, "joint_velocity_limits", velocities)
