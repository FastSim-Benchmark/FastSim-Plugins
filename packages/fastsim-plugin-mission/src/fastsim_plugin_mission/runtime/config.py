"""Strict private configuration for the FastSim Mission plugin."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum

from fastsim_plugin_mission.runtime.errors import (
    PluginConfigurationError,
    PluginConfigurationErrorCode,
)
from fastsim_plugin_mission.task.result import Err, Ok, Result


class AnnotationSelection(StrEnum):
    BEST_FEASIBLE = "best_feasible"


@dataclass(frozen=True, slots=True)
class EntityBindingConfig:
    logical_name: str
    scene_reference: str


@dataclass(frozen=True, slots=True)
class PlannerConfig:
    navigation: str | None = None
    manipulation: str | None = None


@dataclass(frozen=True, slots=True)
class AnnotationConfig:
    grasp_selection: AnnotationSelection = AnnotationSelection.BEST_FEASIBLE
    place_selection: AnnotationSelection = AnnotationSelection.BEST_FEASIBLE


@dataclass(frozen=True, slots=True)
class BehaviourConfig:
    program: str
    bindings: tuple[EntityBindingConfig, ...]
    planner: PlannerConfig = PlannerConfig()
    annotations: AnnotationConfig = AnnotationConfig()


@dataclass(frozen=True, slots=True)
class EvaluationConfig:
    format_version: int
    spec: str


@dataclass(frozen=True, slots=True)
class ScenarioPluginConfig:
    format_version: int
    scene: str
    behaviour: BehaviourConfig | None = None
    evaluation: EvaluationConfig | None = None


def _error(
    code: PluginConfigurationErrorCode,
    path: str,
    message: str,
) -> Err[PluginConfigurationError]:
    return Err(PluginConfigurationError(code, path, message))


def _mapping(
    value: object,
    path: str,
) -> Result[dict[str, object], PluginConfigurationError]:
    if not isinstance(value, Mapping):
        return _error(
            PluginConfigurationErrorCode.INVALID_TYPE,
            path,
            "must be an object",
        )
    normalized: dict[str, object] = {}
    for key, item in value.items():
        if not isinstance(key, str):
            return _error(
                PluginConfigurationErrorCode.INVALID_TYPE,
                path,
                "must use string keys",
            )
        normalized[key] = item
    return Ok(normalized)


def _reject_unknown(
    value: Mapping[str, object],
    allowed: frozenset[str],
    path: str,
) -> Result[None, PluginConfigurationError]:
    unknown = tuple(sorted(set(value) - allowed))
    if unknown:
        return _error(
            PluginConfigurationErrorCode.UNKNOWN_FIELD,
            f"{path}.{unknown[0]}",
            f"unknown field {unknown[0]!r}",
        )
    return Ok(None)


def _required_string(
    value: Mapping[str, object],
    field: str,
    path: str,
) -> Result[str, PluginConfigurationError]:
    field_path = f"{path}.{field}"
    if field not in value:
        return _error(
            PluginConfigurationErrorCode.MISSING_FIELD,
            field_path,
            "field is required",
        )
    raw = value[field]
    if not isinstance(raw, str) or not raw.strip():
        return _error(
            PluginConfigurationErrorCode.INVALID_VALUE,
            field_path,
            "must be a non-empty string",
        )
    return Ok(raw.strip())


def _optional_string(
    value: Mapping[str, object],
    field: str,
    path: str,
) -> Result[str | None, PluginConfigurationError]:
    if field not in value:
        return Ok(None)
    result = _required_string(value, field, path)
    match result:
        case Err(error):
            return Err(error)
        case Ok(text):
            return Ok(text)


def _decode_bindings(
    value: object,
    path: str,
) -> Result[tuple[EntityBindingConfig, ...], PluginConfigurationError]:
    decoded = _mapping(value, path)
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(mapping):
            pass
    if not mapping:
        return _error(
            PluginConfigurationErrorCode.INVALID_VALUE,
            path,
            "must not be empty",
        )
    bindings: list[EntityBindingConfig] = []
    for logical_name in sorted(mapping):
        scene_reference = mapping[logical_name]
        binding_path = f"{path}.{logical_name}"
        if not logical_name.strip():
            return _error(
                PluginConfigurationErrorCode.INVALID_VALUE,
                binding_path,
                "binding name must be non-empty",
            )
        if not isinstance(scene_reference, str) or not scene_reference.strip():
            return _error(
                PluginConfigurationErrorCode.INVALID_VALUE,
                binding_path,
                "scene reference must be a non-empty string",
            )
        bindings.append(
            EntityBindingConfig(logical_name.strip(), scene_reference.strip())
        )
    return Ok(tuple(bindings))


def _decode_planner(
    value: object,
    path: str,
) -> Result[PlannerConfig, PluginConfigurationError]:
    decoded = _mapping(value, path)
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(mapping):
            pass
    unknown = _reject_unknown(
        mapping,
        frozenset({"navigation", "manipulation"}),
        path,
    )
    match unknown:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    navigation = _optional_string(mapping, "navigation", path)
    match navigation:
        case Err(error):
            return Err(error)
        case Ok(navigation_value):
            pass
    manipulation = _optional_string(mapping, "manipulation", path)
    match manipulation:
        case Err(error):
            return Err(error)
        case Ok(manipulation_value):
            return Ok(PlannerConfig(navigation_value, manipulation_value))


def _selection(
    value: Mapping[str, object],
    field: str,
    path: str,
) -> Result[AnnotationSelection, PluginConfigurationError]:
    if field not in value:
        return Ok(AnnotationSelection.BEST_FEASIBLE)
    raw = value[field]
    if raw != AnnotationSelection.BEST_FEASIBLE.value:
        return _error(
            PluginConfigurationErrorCode.INVALID_VALUE,
            f"{path}.{field}",
            f"must be {AnnotationSelection.BEST_FEASIBLE.value!r}",
        )
    return Ok(AnnotationSelection.BEST_FEASIBLE)


def _decode_annotations(
    value: object,
    path: str,
) -> Result[AnnotationConfig, PluginConfigurationError]:
    decoded = _mapping(value, path)
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(mapping):
            pass
    unknown = _reject_unknown(
        mapping,
        frozenset({"grasp_selection", "place_selection"}),
        path,
    )
    match unknown:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    grasp = _selection(mapping, "grasp_selection", path)
    match grasp:
        case Err(error):
            return Err(error)
        case Ok(grasp_value):
            pass
    place = _selection(mapping, "place_selection", path)
    match place:
        case Err(error):
            return Err(error)
        case Ok(place_value):
            return Ok(AnnotationConfig(grasp_value, place_value))


def _decode_behaviour(
    value: object,
    path: str,
) -> Result[BehaviourConfig, PluginConfigurationError]:
    decoded = _mapping(value, path)
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(mapping):
            pass
    unknown = _reject_unknown(
        mapping,
        frozenset({"program", "bindings", "planner", "annotations"}),
        path,
    )
    match unknown:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    program = _required_string(mapping, "program", path)
    match program:
        case Err(error):
            return Err(error)
        case Ok(program_value):
            pass
    if "bindings" not in mapping:
        return _error(
            PluginConfigurationErrorCode.MISSING_FIELD,
            f"{path}.bindings",
            "field is required",
        )
    bindings = _decode_bindings(mapping["bindings"], f"{path}.bindings")
    match bindings:
        case Err(error):
            return Err(error)
        case Ok(binding_values):
            pass
    planner = (
        _decode_planner(mapping["planner"], f"{path}.planner")
        if "planner" in mapping
        else Ok(PlannerConfig())
    )
    match planner:
        case Err(error):
            return Err(error)
        case Ok(planner_value):
            pass
    annotations = (
        _decode_annotations(mapping["annotations"], f"{path}.annotations")
        if "annotations" in mapping
        else Ok(AnnotationConfig())
    )
    match annotations:
        case Err(error):
            return Err(error)
        case Ok(annotation_value):
            return Ok(
                BehaviourConfig(
                    program_value,
                    binding_values,
                    planner_value,
                    annotation_value,
                )
            )


def _format_version(
    value: Mapping[str, object],
    path: str,
) -> Result[int, PluginConfigurationError]:
    if "format_version" not in value:
        return _error(
            PluginConfigurationErrorCode.MISSING_FIELD,
            f"{path}.format_version",
            "field is required",
        )
    raw = value["format_version"]
    if isinstance(raw, bool) or not isinstance(raw, int) or raw != 1:
        return _error(
            PluginConfigurationErrorCode.INVALID_VALUE,
            f"{path}.format_version",
            "must be 1",
        )
    return Ok(1)


def _decode_evaluation(
    value: object,
    path: str,
) -> Result[EvaluationConfig, PluginConfigurationError]:
    decoded = _mapping(value, path)
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(mapping):
            pass
    fields = _reject_unknown(mapping, frozenset({"format_version", "spec"}), path)
    match fields:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    version = _format_version(mapping, path)
    match version:
        case Err(error):
            return Err(error)
        case Ok(format_version):
            pass
    spec = _required_string(mapping, "spec", path)
    match spec:
        case Err(error):
            return Err(error)
        case Ok(spec_value):
            return Ok(EvaluationConfig(format_version, spec_value))


def decode_plugin_config(
    value: object,
) -> Result[ScenarioPluginConfig, PluginConfigurationError]:
    decoded = _mapping(value, "$")
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(root):
            pass
    root_fields = _reject_unknown(root, frozenset({"scenario"}), "$")
    match root_fields:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    if "scenario" not in root:
        return _error(
            PluginConfigurationErrorCode.MISSING_FIELD,
            "$.scenario",
            "field is required",
        )
    scenario_result = _mapping(root["scenario"], "$.scenario")
    match scenario_result:
        case Err(error):
            return Err(error)
        case Ok(scenario):
            pass
    fields = _reject_unknown(
        scenario,
        frozenset({"format_version", "scene", "behaviour", "evaluation"}),
        "$.scenario",
    )
    match fields:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    version = _format_version(scenario, "$.scenario")
    match version:
        case Err(error):
            return Err(error)
        case Ok(format_version):
            pass
    scene = _required_string(scenario, "scene", "$.scenario")
    match scene:
        case Err(error):
            return Err(error)
        case Ok(scene_value):
            pass
    if "behaviour" not in scenario and "evaluation" not in scenario:
        return _error(
            PluginConfigurationErrorCode.INVALID_VALUE,
            "$.scenario",
            "must configure behaviour, evaluation, or both",
        )
    behaviour = (
        _decode_behaviour(scenario["behaviour"], "$.scenario.behaviour")
        if "behaviour" in scenario
        else Ok(None)
    )
    match behaviour:
        case Err(error):
            return Err(error)
        case Ok(behaviour_value):
            pass
    evaluation = (
        _decode_evaluation(scenario["evaluation"], "$.scenario.evaluation")
        if "evaluation" in scenario
        else Ok(None)
    )
    match evaluation:
        case Err(error):
            return Err(error)
        case Ok(evaluation_value):
            return Ok(
                ScenarioPluginConfig(
                    format_version,
                    scene_value,
                    behaviour_value,
                    evaluation_value,
                )
            )


__all__ = [
    "AnnotationConfig",
    "AnnotationSelection",
    "BehaviourConfig",
    "EntityBindingConfig",
    "EvaluationConfig",
    "PlannerConfig",
    "ScenarioPluginConfig",
    "decode_plugin_config",
]
