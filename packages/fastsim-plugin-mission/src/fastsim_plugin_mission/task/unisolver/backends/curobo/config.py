from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from types import MappingProxyType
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
    warmup_on_first_capture: bool = field(default=False, kw_only=True)
    seed: int = 0
    ik_num_seeds: int = 32
    max_goalset: int = 256
    motion_plan_max_attempts: int = 30
    trajopt_finetune_attempts: int | None = None
    position_tolerance: float | None = field(default=None, kw_only=True)
    orientation_tolerance: float | None = field(default=None, kw_only=True)
    trajopt_optimizer_configs: tuple[str, ...] | None = None
    collision_cache: Mapping[str, int] = field(default_factory=lambda: {"obb": 4096, "mesh": 4096})
    attached_object_sphere_budget: int = 16
    attached_object_sphere_capacity_overrides: Mapping[str, int] = field(default_factory=dict, kw_only=True)
    attached_object_active_capacity_only: bool = field(default=False, kw_only=True)
    compound_payloads: bool = field(default=False, kw_only=True)
    preserve_authored_payload_collision_filters: bool = field(default=False, kw_only=True)
    attached_object_sphere_budget_overrides: Mapping[str, int] = field(default_factory=dict, kw_only=True)
    attached_object_sphere_clip_planes: Mapping[str, tuple[tuple[float, float, float], float]] = field(
        default_factory=dict
    )
    locked_joints: Mapping[str, float] = field(default_factory=dict)
    joint_velocity_limits: Mapping[str, float] = field(default_factory=dict)
    world_filter_radius: float | None = 4.0
    mpc_use_mppi: bool = False
    mpc_use_lbfgs: bool = True
    mpc_collision_activation_distance: float = 0.001
    mpc_step_max_attempts: int = 2
    publish_model_descriptor: bool = False
    physical_hold_positions: Mapping[str, float] = field(default_factory=dict)
    attached_object_max_bottom_protrusion_m: float = 0.002
    attached_object_sphere_fit_type: str = "fast"
    attached_object_max_protrusion_m: float | None = None
    attached_object_max_protrusion_overrides: Mapping[str, float] = field(default_factory=dict, kw_only=True)
    attached_object_sphere_fit_overrides: Mapping[str, str] = field(default_factory=dict)

    maximum_trajectory_dt: float | None = None
    warmup_on_model_rebuild: bool = field(default=True, kw_only=True)

    def __post_init__(self) -> None:
        if not isinstance(self.robot_config, (str, Path, Mapping)):
            raise TypeError("robot_config must be a path or mapping")
        if type(self.publish_model_descriptor) is not bool:
            raise TypeError("publish_model_descriptor must be a bool")
        if type(self.attached_object_active_capacity_only) is not bool:
            raise TypeError("attached_object_active_capacity_only must be a bool")
        if type(self.compound_payloads) is not bool:
            raise TypeError("compound_payloads must be a bool")
        if type(self.preserve_authored_payload_collision_filters) is not bool:
            raise TypeError("preserve_authored_payload_collision_filters must be a bool")
        if type(self.warmup_on_first_capture) is not bool:
            raise TypeError("warmup_on_first_capture must be a bool")
        if type(self.warmup_on_model_rebuild) is not bool:
            raise TypeError("warmup_on_model_rebuild must be a bool")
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
        if self.maximum_trajectory_dt is not None:
            value = self.maximum_trajectory_dt
            if type(value) not in (int, float):
                raise TypeError("maximum_trajectory_dt must be a number or None")
            try:
                value = float(value)
            except OverflowError as error:
                raise ValueError("maximum_trajectory_dt must be finite and positive") from error
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError("maximum_trajectory_dt must be finite and positive")
            object.__setattr__(self, "maximum_trajectory_dt", float(value))
        if self.world_filter_radius is not None:
            radius = float(self.world_filter_radius)
            if not math.isfinite(radius) or radius < 0.0:
                raise ValueError("world_filter_radius must be finite and non-negative")
            object.__setattr__(self, "world_filter_radius", radius)
        for name in ("position_tolerance", "orientation_tolerance"):
            value = getattr(self, name)
            if value is None:
                continue
            if type(value) not in (int, float):
                raise TypeError(f"{name} must be a number or None")
            value = float(value)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
            object.__setattr__(self, name, value)
        if type(self.max_goalset) is not int or not 1 <= self.max_goalset <= 256:
            raise ValueError("max_goalset must be an integer in [1, 256]")
        if self.trajopt_finetune_attempts is not None:
            if type(self.trajopt_finetune_attempts) is not int:
                raise TypeError("trajopt_finetune_attempts must be an int or None")
            if self.trajopt_finetune_attempts < 0:
                raise ValueError("trajopt_finetune_attempts must be non-negative")
        if self.trajopt_optimizer_configs is not None:
            sources = self.trajopt_optimizer_configs
            if not isinstance(sources, (tuple, list)):
                raise TypeError("trajopt_optimizer_configs must be a tuple/list of YAML names or paths, or None")
            if not sources:
                raise ValueError("trajopt_optimizer_configs must not be empty")
            if any(type(source) is not str for source in sources):
                raise TypeError("trajopt_optimizer_configs entries must be strings")
            if any(not source or source != source.strip() or "\x00" in source
                   or Path(source).suffix.lower() not in (".yml", ".yaml") for source in sources):
                raise ValueError("trajopt_optimizer_configs requires non-empty YAML names or paths without padding")
            object.__setattr__(self, "trajopt_optimizer_configs", tuple(sources))
        for name in ("ik_num_seeds", "motion_plan_max_attempts", "mpc_step_max_attempts"):
            value = int(getattr(self, name))
            if value < 1:
                raise ValueError(f"{name} must be positive")
            object.__setattr__(self, name, value)
        if type(self.attached_object_sphere_budget) is not int:
            raise TypeError("attached_object_sphere_budget must be an int")
        if self.attached_object_sphere_budget < 1:
            raise ValueError("attached_object_sphere_budget must be positive")
        bottom = self.attached_object_max_bottom_protrusion_m
        if (type(bottom) not in (int, float) or not math.isfinite(bottom)
                or not 0.0 <= bottom <= 0.015):
            raise ValueError("attached_object_max_bottom_protrusion_m must be a finite number in [0, 0.015]")
        object.__setattr__(self, "attached_object_max_bottom_protrusion_m", float(bottom))
        fit_types = ("fast", "bounded", "rim")
        if self.attached_object_sphere_fit_type not in fit_types:
            raise ValueError("attached_object_sphere_fit_type must be 'fast', 'bounded' or 'rim'")
        if not isinstance(self.attached_object_sphere_fit_overrides, Mapping):
            raise TypeError("attached_object_sphere_fit_overrides must map exact object IDs to fit types")
        overrides = {}
        for object_id, fit_type in self.attached_object_sphere_fit_overrides.items():
            if (type(object_id) is not str or not object_id or object_id != object_id.strip()
                    or "\x00" in object_id):
                raise ValueError("attached_object_sphere_fit_overrides requires exact nonempty object IDs")
            if type(fit_type) is not str or fit_type not in fit_types:
                raise ValueError("attached_object_sphere_fit_overrides values must be 'fast', 'bounded' or 'rim'")
            overrides[object_id] = fit_type
        object.__setattr__(self, "attached_object_sphere_fit_overrides", MappingProxyType(overrides))
        capacities = self.attached_object_sphere_capacity_overrides
        if not isinstance(capacities, Mapping):
            raise ValueError("sphere capacity overrides must map anchor links to integer capacities")
        for anchor, capacity in capacities.items():
            if (not isinstance(anchor, str) or not anchor or anchor != anchor.strip()
                    or "\x00" in anchor or type(capacity) is not int
                    or not 1 <= capacity <= self.attached_object_sphere_budget):
                raise ValueError("sphere capacity overrides require exact anchors and positive bounded capacities")
        object.__setattr__(self, "attached_object_sphere_capacity_overrides", MappingProxyType(dict(capacities)))
        budgets = self.attached_object_sphere_budget_overrides
        if not isinstance(budgets, Mapping):
            raise TypeError("sphere budget overrides must map exact object IDs to integer budgets")
        resolved_budgets = {}
        for object_id, value in budgets.items():
            if (type(object_id) is not str or not object_id or object_id != object_id.strip()
                    or "\x00" in object_id):
                raise ValueError("sphere budget overrides require exact nonempty object IDs")
            if type(value) is not int or not 1 <= value <= self.attached_object_sphere_budget:
                raise ValueError("sphere budget overrides must fit the configured native capacity")
            resolved_budgets[object_id] = value
        object.__setattr__(self, "attached_object_sphere_budget_overrides", MappingProxyType(resolved_budgets))
        policies = [(self.attached_object_sphere_fit_type, self.attached_object_sphere_budget)]
        policies.extend((overrides.get(key, self.attached_object_sphere_fit_type),
                         resolved_budgets.get(key, self.attached_object_sphere_budget))
                        for key in overrides.keys() | resolved_budgets.keys())
        if any(kind == "rim" and not 4 <= budget <= 50 for kind, budget in policies):
            raise ValueError("rim attachment fitting requires a sphere budget in [4, 50]")
        outward = self.attached_object_max_protrusion_m
        if "bounded" in (self.attached_object_sphere_fit_type, *overrides.values()):
            if (outward is None or type(outward) not in (int, float) or not math.isfinite(outward)
                    or outward <= 1e-5 or bottom <= 1e-5):
                raise ValueError("bounded attachment fitting requires positive outward and bottom bounds > 1e-5")
            object.__setattr__(self, "attached_object_max_protrusion_m", float(outward))
        elif outward is not None:
            raise ValueError("attached_object_max_protrusion_m requires a bounded fitting policy")
        precision = self.attached_object_max_protrusion_overrides
        if not isinstance(precision, Mapping):
            raise TypeError("protrusion overrides must map exact object IDs to tighter bounds")
        resolved_precision = {}
        for object_id, bound in precision.items():
            if (type(object_id) is not str or not object_id or object_id != object_id.strip()
                    or "\x00" in object_id
                    or overrides.get(object_id, self.attached_object_sphere_fit_type) != "bounded"
                    or type(bound) not in (int, float) or not math.isfinite(bound)
                    or outward is None or not 1e-5 < bound <= min(bottom, outward)):
                raise ValueError("protrusion overrides require bounded objects and tighter finite bounds > 1e-5")
            resolved_precision[object_id] = float(bound)
        object.__setattr__(self, "attached_object_max_protrusion_overrides", MappingProxyType(resolved_precision))
        if not isinstance(self.attached_object_sphere_clip_planes, Mapping):
            raise TypeError("attached_object_sphere_clip_planes must map object IDs to native clip planes")
        planes = {}
        for object_id, plane in self.attached_object_sphere_clip_planes.items():
            if not isinstance(object_id, str) or not object_id or object_id != object_id.strip():
                raise ValueError("attached_object_sphere_clip_planes requires exact nonempty object IDs")
            if not isinstance(plane, (tuple, list)) or len(plane) != 2:
                raise ValueError("attachment clip plane must contain a unit normal and an offset")
            normal, offset = plane
            if not isinstance(normal, (tuple, list)) or len(normal) != 3:
                raise ValueError("attachment clip plane normal must have three coordinates")
            if any(type(value) not in (int, float) or not math.isfinite(value) for value in (*normal, offset)):
                raise ValueError("attachment clip plane coordinates must be finite numbers")
            if not math.isclose(sum(value * value for value in normal), 1.0, rel_tol=0, abs_tol=1e-6):
                raise ValueError("attachment clip plane normal must have unit length")
            planes[object_id] = (tuple(float(value) for value in normal), float(offset))
        object.__setattr__(self, "attached_object_sphere_clip_planes", MappingProxyType(planes))
        locked = {str(name): float(value) for name, value in self.locked_joints.items()}
        if any(not name or not math.isfinite(value) for name, value in locked.items()):
            raise ValueError("locked_joints requires non-empty names and finite values")
        physical = dict(self.physical_hold_positions)
        if any(type(n) is not str or not n or n != n.strip() or isinstance(v, bool)
               or not isinstance(v, (int, float)) or not math.isfinite(v) for n, v in physical.items()):
            raise ValueError("physical_hold_positions requires named finite SI positions")
        object.__setattr__(self, "physical_hold_positions", {n: float(v) for n, v in physical.items()})
        cache = {str(name): int(value) for name, value in self.collision_cache.items()}
        if any(not name or value < 0 for name, value in cache.items()):
            raise ValueError("collision_cache values must be non-negative")
        object.__setattr__(self, "locked_joints", locked)
        object.__setattr__(self, "collision_cache", cache)
        velocities = dict(self.joint_velocity_limits)
        if any(not isinstance(n, str) or not n or isinstance(v, bool) or not isinstance(v, (float, int))
               or not math.isfinite(v) or v <= 0 for n, v in velocities.items()):
            raise ValueError("joint_velocity_limits requires named finite positive bounds")
        object.__setattr__(self, "joint_velocity_limits", velocities)
