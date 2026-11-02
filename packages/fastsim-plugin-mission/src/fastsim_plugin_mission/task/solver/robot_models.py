"""One robot definition and numeric motion profiles, independent of task roles."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from types import MappingProxyType
from typing import Any

import yaml

from fastsim_plugin_mission.robot_configuration import (
    CompiledRobotSolver,
    _Joint,
    _joint_names,
    _local_path,
    _number,
    _object,
    _read_urdf,
    _snapshot,
    _text,
    compile_solver_assets,
    load_solver_assets,
)
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.unisolver.core.motion import MotionConfiguration


def _document(value: object, path: str) -> tuple[dict[str, Any], Path | None]:
    directory = None
    if isinstance(value, str):
        source = _local_path(value, None)
        directory = source.parent
        try:
            value = yaml.safe_load(source.read_text(encoding="utf-8"))
        except (OSError, UnicodeError, yaml.YAMLError) as error:
            raise ConfigurationError(path, f"cannot read {source}: {error}") from error
    return _snapshot(_object(value, path)), directory


def _expanded_limits(value: object, names: tuple[str, ...], path: str,
                     defaults: Mapping[str, float] | None = None) -> dict[str, float]:
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return dict.fromkeys(names, _number(value, path, positive=True))
    raw = _object(value, path)
    if set(raw) - set(names):
        raise ConfigurationError(path, "limits contain joints outside the robot model")
    result = dict(defaults or {})
    result.update({name: _number(limit, f"{path}.{name}", positive=True) for name, limit in raw.items()})
    if set(result) != set(names):
        raise ConfigurationError(path, "limits must cover the complete robot model")
    return result


@dataclass(frozen=True)
class RobotModelDefinition:
    alias: str
    document: Mapping[str, Any]
    joint_names: tuple[str, ...]
    tool_frames: tuple[str, ...]
    root_link: str
    limits: Mapping[str, Mapping[str, float]]
    joint_units: Mapping[str, str]
    joint_children: Mapping[str, str]
    planar_joints: tuple[str, ...]
    position_bounds: Mapping[str, tuple[float | None, float | None]] = field(default_factory=dict)


def _planar_prefix(joints: Mapping[str, _Joint], parents: Mapping[str, str]) -> tuple[str, ...]:
    """Find the unique root-most movable chain, independent of mapping order."""
    moving_children = {joint.child for joint in joints.values()}

    def has_moving_ancestor(link: str) -> bool:
        while True:
            if link in moving_children:
                return True
            if link not in parents:
                return False
            link = parents[link]

    starts = [name for name, joint in joints.items() if not has_moving_ancestor(joint.parent)]
    if len(starts) != 1:
        return ()
    prefix = [starts[0]]
    for _ in range(2):
        children = [name for name, joint in joints.items() if joint.parent == joints[prefix[-1]].child]
        if len(children) != 1:
            return ()
        prefix.append(children[0])
    return tuple(prefix) if tuple(joints[name].unit for name in prefix) == ("m", "m", "rad") else ()


def decode_robot_models(value: object) -> Mapping[str, RobotModelDefinition]:
    result = {}
    for alias, entry in _object(value, "robots").items():
        path = f"robots.{alias}"
        raw = _object(entry, path, {"model", "tool_frames", "limits"})
        document, directory = _document(raw.get("model"), f"{path}.model")
        if document.get("schema") != "fastsim-robot/2":
            raise ConfigurationError(path, "a complete model requires fastsim-robot/2")
        document["urdf"] = str(_local_path(_text(document.get("urdf"), path), directory))
        joints, parents, links, _ = _read_urdf(Path(document["urdf"]), _text(document.get("urdf_sha256"), path))
        names = tuple(_object(document.get("joints"), f"{path}.model.joints"))
        if set(names) != set(joints):
            raise ConfigurationError(path, "model must declare every independent URDF joint")
        tools = _joint_names(raw.get("tool_frames"), f"{path}.tool_frames")
        if not tools or set(tools) - links:
            raise ConfigurationError(path, "tool_frames must declare existing URDF frames")
        bounds = _object(raw.get("limits"), f"{path}.limits", {"acceleration", "jerk"})
        limits = {"velocity": {name: joints[name].velocity for name in names}}
        for quantity in ("acceleration", "jerk"):
            limits[quantity] = _expanded_limits(bounds.get(quantity), names, f"{path}.limits.{quantity}")
        planar = _planar_prefix(joints, parents)
        names = (*planar, *(name for name in names if name not in planar))
        result[alias] = RobotModelDefinition(
            alias, MappingProxyType(document), names, tools, next(iter(links - set(parents))),
            MappingProxyType({key: MappingProxyType(values) for key, values in limits.items()}),
            MappingProxyType({name: joints[name].unit for name in names}),
            MappingProxyType({name: joints[name].child for name in names}), planar,
            MappingProxyType({name: (joints[name].lower, joints[name].upper) for name in names}),
        )
    return MappingProxyType(result)


@dataclass(frozen=True)
class NumericMotionProfile:
    lock_joints: tuple[str, ...]
    limits: Mapping[str, Mapping[str, float]]
    stationary_tolerance: float = 0.001
    held_position_tolerances: Mapping[str, float] = field(default_factory=dict)
    position_bounds: Mapping[str, tuple[float, float]] = field(default_factory=dict)

    def capture(self, positions: Mapping[str, float]) -> MotionConfiguration:
        missing = set(self.lock_joints) - set(positions)
        if missing:
            raise ValueError(f"motion capture omitted locked joints: {sorted(missing)}")
        return MotionConfiguration(
            position_bounds=self.position_bounds,
            held_positions={name: positions[name] for name in self.lock_joints},
            held_position_tolerances=self.held_position_tolerances,
            velocity_limits=self.limits.get("velocity", {}),
            acceleration_limits=self.limits.get("acceleration", {}),
            jerk_limits=self.limits.get("jerk", {}),
        )


def decode_numeric_profile(value: object, robot: RobotModelDefinition, backend: str) -> NumericMotionProfile:
    raw, _ = _document(value, "motion")
    raw = _object(raw, "motion", {
        "lock_joints", "limits", "stationary_tolerance", "held_position_tolerances", "position_bounds",
    })
    declared = raw.get("lock_joints", [])
    if isinstance(declared, Mapping):
        selection = _object(declared, "motion.lock_joints", {"except"})
        unlocked = _joint_names(selection.get("except"), "motion.lock_joints.except")
        if set(unlocked) - set(robot.joint_names):
            raise ConfigurationError("motion.lock_joints.except", "unknown robot joint")
        locks = tuple(name for name in robot.joint_names if name not in unlocked)
    else:
        locks = _joint_names(declared, "motion.lock_joints")
    if set(locks) - set(robot.joint_names):
        raise ConfigurationError("motion.lock_joints", "unknown robot joint")
    limits = _object(raw.get("limits", {}), "motion.limits", {"velocity", "acceleration", "jerk"})
    if backend == "wholebody_qp" and set(limits) & {"acceleration", "jerk"}:
        raise ConfigurationError("motion.limits", "QP does not support hard acceleration or jerk bounds")
    expanded = {}
    for quantity in (("velocity",) if backend == "wholebody_qp" else ("velocity", "acceleration", "jerk")):
        values = _expanded_limits(limits.get(quantity, {}), robot.joint_names,
                                  f"motion.limits.{quantity}", robot.limits[quantity])
        if any(value > robot.limits[quantity][name] for name, value in values.items()):
            raise ConfigurationError(f"motion.limits.{quantity}", "cannot exceed robot construction bounds")
        expanded[quantity] = MappingProxyType(values)
    tolerance = _number(raw.get("stationary_tolerance", 0.001), "motion.stationary_tolerance")
    if tolerance < 0 or ("stationary_tolerance" in raw and backend != "fastsim_navigation"):
        raise ConfigurationError("motion.stationary_tolerance", "nonnegative navigation tolerance required")
    if backend == "fastsim_navigation" and any(
        tolerance > expanded["velocity"][name] for name in robot.planar_joints
    ):
        raise ConfigurationError("motion.stationary_tolerance", "cannot exceed planar velocity limits")
    hold_tolerances = _object(raw.get("held_position_tolerances", {}), "motion.held_position_tolerances")
    if hold_tolerances and (backend != "curobo" or set(hold_tolerances) - set(locks)):
        raise ConfigurationError("motion.held_position_tolerances", "requires locked joints on cuRobo")
    hold_tolerances = {name: _number(value, f"motion.held_position_tolerances.{name}")
                       for name, value in hold_tolerances.items()}
    if any(value < 0 for value in hold_tolerances.values()):
        raise ConfigurationError("motion.held_position_tolerances", "tolerances must be nonnegative")
    intervals = _object(raw.get("position_bounds", {}), "motion.position_bounds")
    if intervals and backend not in {"curobo", "lula"}:
        raise ConfigurationError("motion.position_bounds", "requires curobo or lula")
    position_bounds = {}
    for name, interval in intervals.items():
        path = f"motion.position_bounds.{name}"
        if name not in robot.position_bounds:
            raise ConfigurationError(path, "unknown robot joint")
        if not isinstance(interval, (list, tuple)) or len(interval) != 2:
            raise ConfigurationError(path, "requires [lower, upper] SI bounds")
        lower, upper = (_number(value, path) for value in interval)
        minimum, maximum = robot.position_bounds[name]
        if lower > upper or (minimum is not None and lower < minimum) or (maximum is not None and upper > maximum):
            raise ConfigurationError(path, "ordered interval must remain within robot construction bounds")
        position_bounds[name] = (lower, upper)
    return NumericMotionProfile(locks, MappingProxyType(expanded), tolerance, MappingProxyType(hold_tolerances),
                                MappingProxyType(position_bounds))


def compile_fixed_model(robot: RobotModelDefinition, solver: object) -> CompiledRobotSolver:
    """Reuse the validated native asset compiler with the complete coordinate set.

    The synthetic construction profile contains no captured motion locks and is
    independent of every task selection. Native default tools only allocate slots;
    Cartesian requests always carry their explicit EE names.
    """
    assets = load_solver_assets({"robot": robot.document, "solver": solver, "profile": {}})
    backend = assets["solver"].get("backend")
    names = robot.planar_joints if backend == "fastsim_navigation" else robot.joint_names
    if not names:
        raise ConfigurationError("robots", "navigation requires a consecutive planar joint prefix")
    ee = robot.joint_children[names[-1]] if backend == "fastsim_navigation" else robot.tool_frames[0]
    quantities = ("velocity",) if backend == "wholebody_qp" else ("velocity", "acceleration", "jerk")
    assets["profile"] = {
        "schema": "fastsim-solve-profile/2", "joints": list(names), "base_link": robot.root_link, "ee": ee,
        "lock_joints": [name for name in robot.joint_names if name not in names],
        "limits": {quantity: {name: robot.limits[quantity][name] for name in names} for quantity in quantities},
    }
    compiled = compile_solver_assets(assets)
    config = _snapshot(compiled.config)
    if backend == "curobo":
        model = config["robot_config"]["robot_cfg"]["kinematics"]
        model["tool_frames"] = list(robot.tool_frames)
        # Retain every kinematic branch even where the sphere model has no proxy.
        # Existing sphere geometry is preserved; an empty entry adds no collider.
        for child in robot.joint_children.values():
            if child not in model["collision_link_names"]:
                model["collision_link_names"].append(child)
                model["collision_spheres"].setdefault(child, [])
    elif backend in {"lula", "wholebody_qp"}:
        config["tool_frames"] = robot.tool_frames
        if backend == "lula":
            config["joint_weights"] = {name: robot.document["joints"][name]["weight"] for name in names}
    return CompiledRobotSolver(compiled.backend, compiled.role, config,
                               f"{robot.alias}:{compiled.robot_key}", None, compiled.robot_reference_link)


def navigation_limits(robot: RobotModelDefinition, motion: NumericMotionProfile) -> Mapping[str, object]:
    if set(robot.planar_joints) & set(motion.lock_joints):
        raise ConfigurationError("motion.lock_joints", "navigation must leave all planar coordinates unlocked")
    if set(robot.joint_names) - set(robot.planar_joints) - set(motion.lock_joints):
        raise ConfigurationError("motion.lock_joints", "navigation must lock every non-planar joint")
    return {"joints": {
        name: {"position_unit": robot.joint_units[name],
               "max_velocity": motion.limits["velocity"][name],
               "max_acceleration": motion.limits["acceleration"][name],
               "max_jerk": motion.limits["jerk"][name],
               "stationary_velocity_tolerance": motion.stationary_tolerance}
        for name in robot.planar_joints
    }}
