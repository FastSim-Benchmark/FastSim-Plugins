"""Fixed native coordinate space and parameter-only cuRobo selections."""

from __future__ import annotations

import copy
from dataclasses import fields, replace
from xml.etree import ElementTree

from .config import CuroboConfig
from .robot_config import load_robot_config


def resident_config(configs: tuple[CuroboConfig, ...]) -> CuroboConfig:
    """Admit all layouts before allocating one planner and its CUDA graphs."""
    if not configs:
        raise ValueError("cuRobo requires at least one profile")
    first = configs[0]
    mutable = {"robot_config", "joint_velocity_limits", "locked_joints", "physical_hold_positions", "collision_cache",
               "world_filter_radius", "motion_plan_max_attempts",
               "attached_object_sphere_budget", "attached_object_sphere_radius"}
    for config in configs:
        for field in fields(first):
            if field.name not in mutable and getattr(config, field.name) != getattr(first, field.name):
                raise ValueError(f"cuRobo profiles cannot change {field.name} on one instance")
    robots = [load_robot_config(config) for config in configs]
    kinematics = [robot["robot_cfg"]["kinematics"] for robot in robots]
    urdf = kinematics[0]["urdf_path"]
    if any(model["urdf_path"] != urdf for model in kinematics):
        raise ValueError("cuRobo profiles must share one URDF")
    tree = ElementTree.parse(urdf).getroot()
    parents: dict[str, str] = {}
    for joint in tree.findall("joint"):
        child, parent = joint.find("child"), joint.find("parent")
        if child is None or parent is None:
            raise ValueError("cuRobo profile URDF joints require parent and child links")
        parents[child.attrib["link"]] = parent.attrib["link"]

    def ancestors(link: str) -> list[str]:
        result = [link]
        while link in parents:
            link = parents[link]
            if link in result:
                raise ValueError("cuRobo profile URDF contains a cycle")
            result.append(link)
        return result

    roots = [ancestors(model["base_link"]) for model in kinematics]
    base = next(link for link in roots[0] if all(link in chain for chain in roots))
    names = tuple(dict.fromkeys(name for model in kinematics for name in model["cspace"]["joint_names"]))
    values: dict[str, dict[str, float]] = {key: {} for key in (
        "retract_config", "null_space_weight", "cspace_distance_weight", "max_acceleration", "max_jerk",
    )}
    velocities: dict[str, float] = {}
    locks: dict[str, float] = {}
    tools = []
    for config, model in zip(configs, kinematics, strict=True):
        cspace = model["cspace"]
        active = cspace["joint_names"]
        unsupported = set(cspace) - (set(values) | {"joint_names", "default_joint_position", "velocity_scale"})
        if unsupported:
            raise ValueError(f"runtime cuRobo profiles do not support cspace fields: {sorted(unsupported)}")
        scale = cspace.get("velocity_scale", [1.0] * len(active))
        if not isinstance(scale, (list, tuple)) or len(scale) != len(active) or any(value != 1.0 for value in scale):
            raise ValueError("runtime cuRobo profiles require absolute velocity limits with unit velocity_scale")
        tools.extend(model.get("tool_frames", [model.get("ee_link")]))
        locks.update(model.get("lock_joints", {}))
        for key, vector in values.items():
            raw = cspace.get(key)
            if raw is None and key == "retract_config":
                raw = cspace.get("default_joint_position")
            if not isinstance(raw, (tuple, list)) or len(raw) != len(active):
                raise ValueError(f"runtime cuRobo profiles require complete cspace.{key} vectors")
            for name, value in zip(active, raw, strict=True):
                if key in {"max_acceleration", "max_jerk"}:
                    vector[name] = max(vector.get(name, 0.0), value)
                else:
                    if name in vector and vector[name] != value:
                        raise ValueError(f"cuRobo profiles disagree on shared robot {key}: {name}")
                    vector[name] = value
        if set(config.joint_velocity_limits) != set(active):
            raise ValueError("runtime cuRobo profiles require complete absolute velocity limits")
        for name, value in config.joint_velocity_limits.items():
            velocities[name] = max(velocities.get(name, 0.0), value)
    common = copy.deepcopy(kinematics[0])
    structural = set().union(*(set(model) for model in kinematics)) - {
        "base_link", "ee_link", "tool_frames", "cspace", "lock_joints", "extra_collision_spheres",
    }
    for model in kinematics[1:]:
        if any(model.get(key) != common.get(key) for key in structural):
            raise ValueError("cuRobo profiles must share collision geometry and attachment topology")
    common.update(base_link=base, tool_frames=list(dict.fromkeys(tools)), lock_joints={
        name: value for name, value in locks.items() if name not in names
    })
    common.pop("ee_link", None)
    common["cspace"] = {
        "joint_names": list(names), "velocity_scale": [1.0] * len(names),
        **{key: [vector[name] for name in names] for key, vector in values.items()},
    }
    allocations: dict[str, int] = {}
    for model in kinematics:
        for name, count in model.get("extra_collision_spheres", {}).items():
            allocations[name] = max(allocations.get(name, 0), count)
    if allocations:
        common["extra_collision_spheres"] = allocations
    cache: dict[str, int] = {}
    for config in configs:
        for name, count in config.collision_cache.items():
            cache[name] = max(cache.get(name, 0), count)
    return replace(first, robot_config={"robot_cfg": {"kinematics": common}}, locked_joints={},
                   physical_hold_positions={}, joint_velocity_limits=velocities, collision_cache=cache)
