"""Frozen, lockable output and digest rules for Scenario compilation."""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass

from fastsim_plugin_mission.runtime.config import AnnotationConfig
from fastsim_plugin_mission.task.config.admission import AdmittedTask


@dataclass(frozen=True, slots=True)
class FrozenProgram:
    uri: str
    sha256: str


@dataclass(frozen=True, slots=True)
class ResolvedBinding:
    logical_name: str
    scene_reference: str
    entity_id: str
    role: str


@dataclass(frozen=True, slots=True)
class FrozenPlanner:
    role: str
    identity: str
    version: str
    sha256: str


@dataclass(frozen=True, slots=True)
class FrozenBehaviourPlan:
    schema_version: int
    plugin_id: str
    plugin_version: str
    program: FrozenProgram
    task: AdmittedTask
    bindings: tuple[ResolvedBinding, ...]
    planners: tuple[FrozenPlanner, ...]
    annotations: AnnotationConfig
    required_command_groups: tuple[str, ...]
    required_observation_channels: tuple[str, ...]
    digest: str


@dataclass(frozen=True, slots=True)
class FrozenEvaluationPlan:
    format_version: int
    spec: str


@dataclass(frozen=True, slots=True)
class FrozenPluginPlan:
    schema_version: int
    plugin_id: str
    plugin_version: str
    scene: str
    behaviour: FrozenBehaviourPlan | None
    evaluation: FrozenEvaluationPlan | None
    digest: str


def compute_behaviour_plan_digest(
    *,
    schema_version: int,
    plugin_id: str,
    plugin_version: str,
    program: FrozenProgram,
    admitted_task: AdmittedTask,
    task_document: dict[str, object],
    bindings: tuple[ResolvedBinding, ...],
    planners: tuple[FrozenPlanner, ...],
    annotations: AnnotationConfig,
    required_command_groups: tuple[str, ...],
    required_observation_channels: tuple[str, ...],
) -> str:
    """Hash every immutable input that can affect Plugin execution."""

    payload = {
        "schema_version": schema_version,
        "plugin_id": plugin_id,
        "plugin_version": plugin_version,
        "program": {"uri": program.uri, "sha256": program.sha256},
        "task": task_document,
        "pose_sets": [
            {
                "action": pose_set.action_name,
                "motion": pose_set.motion_name,
                **({"ee": pose_set.ee} if pose_set.ee is not None else {}),
                "source": pose_set.source.value,
                "origin": pose_set.origin,
                "sha256": pose_set.sha256,
                "entries": [
                    {
                        "name": entry.name,
                        "position": list(entry.position),
                        "quaternion": list(entry.quaternion),
                    }
                    for entry in pose_set.entries
                ],
            }
            for pose_set in admitted_task.pose_sets
        ],
        "bindings": [
            {
                "logical_name": binding.logical_name,
                "scene_reference": binding.scene_reference,
                "entity_id": binding.entity_id,
                "role": binding.role,
            }
            for binding in bindings
        ],
        "planners": [
            {
                "role": planner.role,
                "identity": planner.identity,
                "version": planner.version,
                "sha256": planner.sha256,
            }
            for planner in planners
        ],
        "annotations": {
            "grasp_selection": annotations.grasp_selection.value,
            "place_selection": annotations.place_selection.value,
        },
        "required_command_groups": list(required_command_groups),
        "required_observation_channels": list(required_observation_channels),
    }
    canonical = json.dumps(
        payload,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")
    return hashlib.sha256(canonical).hexdigest()


def compute_plugin_plan_digest(
    *,
    schema_version: int,
    plugin_id: str,
    plugin_version: str,
    scene: str,
    behaviour: FrozenBehaviourPlan | None,
    evaluation: FrozenEvaluationPlan | None,
) -> str:
    """Authenticate the common scene and both independently frozen branches."""

    payload = {
        "schema_version": schema_version,
        "plugin_id": plugin_id,
        "plugin_version": plugin_version,
        "scene": scene,
        "behaviour_digest": behaviour.digest if behaviour is not None else None,
        "evaluation": (
            {
                "format_version": evaluation.format_version,
                "spec": evaluation.spec,
            }
            if evaluation is not None
            else None
        ),
    }
    canonical = json.dumps(
        payload,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")
    return hashlib.sha256(canonical).hexdigest()


__all__ = [
    "FrozenBehaviourPlan",
    "FrozenEvaluationPlan",
    "FrozenPlanner",
    "FrozenPluginPlan",
    "FrozenProgram",
    "ResolvedBinding",
    "compute_behaviour_plan_digest",
    "compute_plugin_plan_digest",
]
