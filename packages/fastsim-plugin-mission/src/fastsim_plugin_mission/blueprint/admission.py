"""Freeze Blueprint execution units without inventing Actions for standalone Motions."""

from __future__ import annotations

import hashlib
import json
from collections.abc import Mapping
from dataclasses import dataclass, replace
from pathlib import Path
from typing import TypeAlias, cast

from fastsim_plugin_mission.blueprint.model import BlueprintCompileError, BlueprintNode, CompiledBlueprint
from fastsim_plugin_mission.task.config.admission import (
    AdmittedPoseBinding,
    AdmittedPoseSet,
    RemotePoseLoader,
    admit_pose_motion,
    admit_task,
)
from fastsim_plugin_mission.task.config.codec import task_from_dict
from fastsim_plugin_mission.task.config.models import ActionConfig, TaskConfig
from fastsim_plugin_mission.task.errors import AdmissionError, ConfigurationError
from fastsim_plugin_mission.task.motions.codec import decode_motion_slot
from fastsim_plugin_mission.task.motions.models import MotionConfig, PoseMotion, RevoluteDoorMotion, motion_pose_target
from fastsim_plugin_mission.task.pose.models import PoseEntry, PoseSource
from fastsim_plugin_mission.task.result import Err, Ok, Result


@dataclass(frozen=True, slots=True)
class StandaloneMotionUnit:
    """A single Motion plus its explicit actor and optional capture context."""

    name: str
    robot: str
    motion_list: tuple[MotionConfig, ...]
    capture_group: str | None = None

    def __post_init__(self) -> None:
        if type(self.name) is not str or not self.name:
            raise ValueError("standalone unit requires a stable name")
        if type(self.robot) is not str or not self.robot:
            raise ValueError("standalone unit requires an actor")
        if type(self.motion_list) is not tuple or len(self.motion_list) != 1:
            raise ValueError("standalone unit contains exactly one Motion")


ExecutionUnit: TypeAlias = ActionConfig | StandaloneMotionUnit


@dataclass(frozen=True, slots=True)
class AdmittedExecutionUnit:
    graph_path: tuple[str, ...]
    node_id: str
    member_id: str | None
    ordinal: int
    unit: ExecutionUnit
    pose_sets: tuple[AdmittedPoseSet, ...] = ()
    pose_bindings: tuple[AdmittedPoseBinding, ...] = ()

    def candidates_for(self, action_name: str, motion_name: str) -> Result[tuple[PoseEntry, ...], AdmissionError]:
        for pose_set in self.pose_sets:
            if (pose_set.action_name, pose_set.motion_name) == (action_name, motion_name):
                return Ok(pose_set.entries)
        return Err(
            AdmissionError(f"no admitted pose candidates for execution unit {action_name!r}, Motion {motion_name!r}")
        )

    def binding_for_motion(self, action_name: str, motion_name: str) -> AdmittedPoseBinding | None:
        return next(
            (
                binding
                for binding in self.pose_bindings
                if binding.action_name == action_name and motion_name in binding.motions
            ),
            None,
        )


def _graph(blueprint: CompiledBlueprint, graph_path: tuple[str, ...]) -> CompiledBlueprint:
    if graph_path in ((), ("root",)):
        return blueprint
    if len(graph_path) == 1 and graph_path[0] in blueprint.subgraphs:
        return blueprint.subgraphs[graph_path[0]]
    raise BlueprintCompileError(
        "GRAPH_NOT_FOUND", "$.subgraphs", "graph_path must identify a compiled graph definition"
    )


def _unit_name(graph_path: tuple[str, ...], node_id: str, member_id: str | None) -> str:
    digest = hashlib.sha256(json.dumps([graph_path, node_id, member_id], separators=(",", ":")).encode()).hexdigest()
    return f"blueprint_{digest[:24]}"


def _configuration_error(error: ConfigurationError | AdmissionError, path: str) -> BlueprintCompileError:
    return BlueprintCompileError("EXECUTION_UNIT_ADMISSION_FAILED", path, error.message)


def _decode_action(value: object, *, name: str, path: str) -> ActionConfig:
    result = task_from_dict({"format_version": 1, "name": name, "actions": [value]})
    if isinstance(result, Err):
        raise _configuration_error(result.error, path)
    return replace(result.value.actions[0], name=name)


def _decode_motion(value: object, *, name: str, path: str) -> MotionConfig:
    try:
        return decode_motion_slot(name, value, path)
    except ConfigurationError as error:
        raise _configuration_error(error, path) from error


def _changes(original: object, actual: object, path: tuple[str | int, ...] = ()) -> set[tuple[str | int, ...]]:
    if isinstance(original, Mapping) and isinstance(actual, Mapping):
        if set(original) != set(actual):
            return {path}
        return set().union(*(_changes(original[key], actual[key], (*path, str(key))) for key in original))
    if isinstance(original, (list, tuple)) and isinstance(actual, (list, tuple)):
        if len(original) != len(actual):
            return {path}
        return set().union(
            *(
                _changes(left, right, (*path, index))
                for index, (left, right) in enumerate(zip(original, actual, strict=True))
            )
        )
    return set() if type(original) is type(actual) and original == actual else {path}


def _check_bound_config(node: BlueprintNode, config: Mapping[str, object]) -> None:
    allowed: set[tuple[str | int, ...]] = set()
    for raw in cast(tuple[Mapping[str, object], ...], node.config.get("bindings", ())):
        prefix = "action" if node.kind == "action" else "motion"
        allowed.add((prefix, *cast(tuple[str | int, ...], raw["path"])))
    changes = _changes(node.config, config)
    if not changes <= allowed:
        changed = sorted(changes - allowed, key=str)[0]
        path = "$." + node.id + "".join(f"[{part}]" if isinstance(part, int) else f".{part}" for part in changed)
        raise BlueprintCompileError(
            "BINDING_AUTHORITY_CHANGE",
            path,
            "runtime configuration may change only explicitly bound scalar parameter leaves",
        )


def _rebind(entry: AdmittedExecutionUnit, node: BlueprintNode, config: Mapping[str, object]) -> AdmittedExecutionUnit:
    _check_bound_config(node, config)
    path = f"$.{node.id}"
    if node.kind == "action":
        unit: ExecutionUnit = _decode_action(config["action"], name=entry.unit.name, path=f"{path}.action")
    elif node.kind == "motion":
        unit = StandaloneMotionUnit(
            entry.unit.name,
            str(config["robot"]),
            (_decode_motion(config["motion"], name=node.id, path=f"{path}.motion"),),
            cast(str | None, config.get("capture_group")),
        )
    else:
        # Coordinated members do not expose parameter bindings. Their exact
        # prepared payload and group cancellation contract remain immutable.
        return entry
    original_motions = {motion.name: motion for motion in entry.unit.motion_list}
    frozen_sets = {pose_set.motion_name: pose_set for pose_set in entry.pose_sets}
    updated: list[AdmittedPoseSet] = []
    for motion in unit.motion_list:
        if not isinstance(motion, (PoseMotion, RevoluteDoorMotion)) or motion_pose_target(motion) is None:
            continue
        original = original_motions[motion.name]
        target = motion_pose_target(motion)
        original_target = motion_pose_target(original)
        assert target is not None and original_target is not None
        if target.pose.source is not PoseSource.INLINE:
            if target.pose != original_target.pose:
                raise BlueprintCompileError(
                    "BINDING_AUTHORITY_CHANGE",
                    f"{path}.action.motions.{motion.name}",
                    "external pose source and target identity are frozen at admission",
                )
            updated.append(frozen_sets[motion.name])
            continue
        frozen = admit_pose_motion(motion, action_name=unit.name)
        if isinstance(frozen, Err):
            raise _configuration_error(frozen.error, path)
        updated.append(frozen.value)
    # Named pose bindings keep exactly the admitted candidate-name intersection;
    # only scalar coordinates may change, never the recipe or candidate names.
    return replace(entry, unit=unit, pose_sets=tuple(updated))


@dataclass(frozen=True, slots=True)
class AdmittedBlueprint:
    blueprint: CompiledBlueprint
    entries: tuple[AdmittedExecutionUnit, ...]

    @property
    def units(self) -> tuple[ExecutionUnit, ...]:
        return tuple(entry.unit for entry in self.entries)

    def for_node(
        self,
        graph_path: tuple[str, ...],
        node_id: str,
        config: Mapping[str, object] | None = None,
    ) -> tuple[AdmittedExecutionUnit, ...]:
        graph = _graph(self.blueprint, graph_path)
        node = graph.nodes.get(node_id)
        if node is None:
            raise BlueprintCompileError("NODE_NOT_FOUND", "$", f"node {node_id!r} does not exist")
        canonical_path = graph_path or ("root",)
        entries = tuple(
            entry for entry in self.entries if entry.graph_path == canonical_path and entry.node_id == node_id
        )
        if not entries:
            raise BlueprintCompileError(
                "EXECUTION_UNIT_NOT_FOUND", f"$.{node_id}", "node has no admitted physical execution unit"
            )
        return entries if config is None else tuple(_rebind(entry, node, config) for entry in entries)

    def for_unit(self, name: str) -> AdmittedExecutionUnit:
        for entry in self.entries:
            if entry.unit.name == name:
                return entry
        raise BlueprintCompileError("EXECUTION_UNIT_NOT_FOUND", "$", f"execution unit {name!r} was not admitted")

    def candidates_for(self, action_name: str, motion_name: str) -> Result[tuple[PoseEntry, ...], AdmissionError]:
        for entry in self.entries:
            if entry.unit.name == action_name:
                return entry.candidates_for(action_name, motion_name)
        return Err(AdmissionError(f"execution unit {action_name!r} was not admitted"))

    def binding_for_motion(self, action_name: str, motion_name: str) -> AdmittedPoseBinding | None:
        for entry in self.entries:
            if entry.unit.name == action_name:
                return entry.binding_for_motion(action_name, motion_name)
        return None


def admit_blueprint(
    blueprint: CompiledBlueprint,
    *,
    base_path: str | Path | None = None,
    remote_loader: RemotePoseLoader | None = None,
) -> AdmittedBlueprint:
    """Freeze only reachable execution leaves; all source I/O finishes before dispatch."""

    if not isinstance(blueprint, CompiledBlueprint):
        raise TypeError("Blueprint admission requires a CompiledBlueprint")
    entries: list[AdmittedExecutionUnit] = []
    linear = blueprint.linear_action_nodes()
    leaves = blueprint.leaves if linear is None else tuple(
        next(leaf for leaf in blueprint.leaves if leaf.node_id == node_id) for node_id in linear
    )
    for ordinal, leaf in enumerate(leaves, start=1):
        graph = _graph(blueprint, leaf.graph_path)
        node = graph.nodes[leaf.node_id]
        name = _unit_name(leaf.graph_path, leaf.node_id, leaf.member_id)
        path = f"$.{leaf.node_id}"
        pose_sets: tuple[AdmittedPoseSet, ...] = ()
        pose_bindings: tuple[AdmittedPoseBinding, ...] = ()
        if leaf.action is not None:
            action_unit = replace(leaf.action, name=name)
            unit: ExecutionUnit = action_unit
            frozen = admit_task(TaskConfig(1, name, (action_unit,)), base_path=base_path, remote_loader=remote_loader)
            if isinstance(frozen, Err):
                raise _configuration_error(frozen.error, path)
            pose_sets, pose_bindings = frozen.value.pose_sets, frozen.value.pose_bindings
        else:
            assert leaf.motion is not None
            unit = StandaloneMotionUnit(
                name, leaf.robot, (leaf.motion,), cast(str | None, node.config.get("capture_group"))
            )
            if isinstance(leaf.motion, PoseMotion):
                frozen_pose = admit_pose_motion(
                    leaf.motion, action_name=name, base_path=base_path, remote_loader=remote_loader
                )
                if isinstance(frozen_pose, Err):
                    raise _configuration_error(frozen_pose.error, path)
                pose_sets = (frozen_pose.value,)
        entries.append(
            AdmittedExecutionUnit(
                leaf.graph_path, leaf.node_id, leaf.member_id, ordinal, unit, pose_sets, pose_bindings
            )
        )
    return AdmittedBlueprint(blueprint, tuple(entries))


__all__ = ("AdmittedBlueprint", "AdmittedExecutionUnit", "ExecutionUnit", "StandaloneMotionUnit", "admit_blueprint")
