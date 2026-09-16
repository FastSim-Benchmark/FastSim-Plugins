"""Compile a fixed Lula trajectory coordinate space from declared runtime profiles."""

from __future__ import annotations

import copy
from dataclasses import replace
from typing import Any, cast

from .config import LulaConfig


def trajectory_config(configs: tuple[LulaConfig, ...]) -> LulaConfig:
    if not configs:
        raise ValueError("Lula requires at least one profile")
    first = configs[0]
    captured = tuple(bool(config.capture_lock_joints) or config.joint_weights is not None for config in configs)
    if any(captured) and not all(captured):
        raise ValueError("Lula profiles cannot mix captured and native kinematics")
    if any(config.urdf_path != first.urdf_path or config.meters_per_stage_unit != first.meters_per_stage_unit
           for config in configs):
        raise ValueError("Lula profiles must share their URDF and units")
    if any(config.robot_description is None for config in configs):
        if any(config.robot_description_path != first.robot_description_path for config in configs):
            raise ValueError("Lula profiles must share their native robot description")
        return first
    descriptions = [cast(dict[str, Any], dict(config.robot_description or {})) for config in configs]
    if not all(captured):
        structures = [{key: value for key, value in description.items()
                       if key not in {"acceleration_limits", "jerk_limits"}} for description in descriptions]
        if any(structure != structures[0] for structure in structures[1:]):
            raise ValueError("native Lula profiles must share their kinematics rules; use captured profiles to switch")
    names = tuple(dict.fromkeys(name for description in descriptions for name in description["cspace"]))
    if any(tuple(description["cspace"]) != names for description in descriptions) and any(
        not value for value in captured
    ):
        raise ValueError("Lula layout changes require captured explicit joint profiles")
    defaults: dict[str, float] = {}
    weights: dict[str, float] = {}
    bounds: dict[str, dict[str, float]] = {q: {} for q in ("velocity", "acceleration", "jerk")}
    for config, description in zip(configs, descriptions, strict=True):
        active = tuple(description["cspace"])
        for name, value in zip(active, description["default_q"], strict=True):
            if name in defaults and defaults[name] != value:
                raise ValueError("Lula profiles disagree on robot defaults")
            defaults[name] = value
            weight = (config.joint_weights or {}).get(name, 1.0)
            if name in weights and weights[name] != weight:
                raise ValueError("Lula profiles disagree on shared joint weights")
            weights[name] = weight
        for quantity in bounds:
            values = getattr(config, f"cspace_{quantity}_limits")
            if values is None or len(values) != len(active):
                raise ValueError(f"Lula profiles require complete {quantity} limits")
            for name, value in zip(active, values, strict=True):
                bounds[quantity][name] = max(bounds[quantity].get(name, 0.0), value)
    description = copy.deepcopy(descriptions[0])
    description["cspace"] = list(names)
    description["default_q"] = [defaults[name] for name in names]
    description["cspace_to_urdf_rules"] = [
        rule for rule in description["cspace_to_urdf_rules"] if rule["name"] not in names
    ]
    for quantity in ("acceleration", "jerk"):
        description[f"{quantity}_limits"] = [bounds[quantity][name] for name in names]
    return replace(
        first, robot_description=description, joint_weights=weights if all(captured) else None,
        cspace_velocity_limits=tuple(bounds["velocity"][name] for name in names),
        cspace_acceleration_limits=tuple(bounds["acceleration"][name] for name in names),
        cspace_jerk_limits=tuple(bounds["jerk"][name] for name in names),
    )
