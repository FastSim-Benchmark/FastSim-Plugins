"""Strict serialization for reproducible FastSim Run Lock plans."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import replace

from fastsim_plugin_mission.runtime.config import AnnotationConfig, AnnotationSelection
from fastsim_plugin_mission.runtime.errors import PluginPlanError, PluginPlanErrorCode
from fastsim_plugin_mission.runtime.metadata import PLUGIN_ID, PLUGIN_VERSION
from fastsim_plugin_mission.runtime.plan import (
    FrozenBehaviourPlan,
    FrozenEvaluationPlan,
    FrozenPlanner,
    FrozenPluginPlan,
    FrozenProgram,
    ResolvedBinding,
    compute_behaviour_plan_digest,
    compute_plugin_plan_digest,
)
from fastsim_plugin_mission.task.config.admission import (
    AdmittedPoseSet,
    AdmittedTask,
    admit_task,
)
from fastsim_plugin_mission.task.config.codec import task_from_dict, task_to_dict
from fastsim_plugin_mission.task.config.models import ActionConfig, TaskConfig
from fastsim_plugin_mission.task.errors import AdmissionError, ConfigurationError
from fastsim_plugin_mission.task.motions.models import (
    MotionConfig,
    MultiPoseMotion,
    PoseMotion,
    RevoluteDoorMotion,
    motion_pose_target,
)
from fastsim_plugin_mission.task.pose.models import PoseConfig, PoseSource, PoseTarget
from fastsim_plugin_mission.task.result import Err, Ok, Result

_BEHAVIOUR_FIELDS = frozenset(
    {
        "schema_version",
        "plugin_id",
        "plugin_version",
        "program",
        "task",
        "materialized_task",
        "pose_sources",
        "bindings",
        "planners",
        "annotations",
        "required_command_groups",
        "required_observation_channels",
        "digest",
    }
)


def _error(
    code: PluginPlanErrorCode,
    path: str,
    message: str,
) -> Err[PluginPlanError]:
    return Err(PluginPlanError(code, path, message))


def _mapping(
    value: object,
    path: str,
) -> Result[dict[str, object], PluginPlanError]:
    if not isinstance(value, Mapping):
        return _error(PluginPlanErrorCode.INVALID_TYPE, path, "must be an object")
    normalized: dict[str, object] = {}
    for key, item in value.items():
        if not isinstance(key, str):
            return _error(
                PluginPlanErrorCode.INVALID_TYPE,
                path,
                "must use string keys",
            )
        normalized[key] = item
    return Ok(normalized)


def _exact_fields(
    value: Mapping[str, object],
    expected: frozenset[str],
    path: str,
) -> Result[None, PluginPlanError]:
    unknown = tuple(sorted(set(value) - expected))
    if unknown:
        return _error(
            PluginPlanErrorCode.UNKNOWN_FIELD,
            f"{path}.{unknown[0]}",
            f"unknown field {unknown[0]!r}",
        )
    missing = tuple(sorted(expected - set(value)))
    if missing:
        return _error(
            PluginPlanErrorCode.MISSING_FIELD,
            f"{path}.{missing[0]}",
            "field is required",
        )
    return Ok(None)


def _string(
    value: object,
    path: str,
) -> Result[str, PluginPlanError]:
    if not isinstance(value, str) or not value.strip():
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            path,
            "must be a non-empty string",
        )
    if value != value.strip():
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            path,
            "must not contain surrounding whitespace",
        )
    return Ok(value)


def _sha256(
    value: object,
    path: str,
) -> Result[str, PluginPlanError]:
    decoded = _string(value, path)
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(text):
            pass
    if len(text) != 64 or any(character not in "0123456789abcdef" for character in text):
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            path,
            "must be a lowercase hexadecimal SHA-256",
        )
    return Ok(text)


def _array(
    value: object,
    path: str,
) -> Result[tuple[object, ...], PluginPlanError]:
    if isinstance(value, (str, bytes)) or not isinstance(value, Sequence):
        return _error(PluginPlanErrorCode.INVALID_TYPE, path, "must be an array")
    items: list[object] = []
    for item in value:
        items.append(item)
    return Ok(tuple(items))


def _object_array(
    value: object,
    path: str,
) -> Result[tuple[dict[str, object], ...], PluginPlanError]:
    decoded = _array(value, path)
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(items):
            pass
    result: list[dict[str, object]] = []
    for index, item in enumerate(items):
        mapped = _mapping(item, f"{path}[{index}]")
        match mapped:
            case Err(error):
                return Err(error)
            case Ok(mapping):
                result.append(mapping)
    return Ok(tuple(result))


def _string_array(
    value: object,
    path: str,
) -> Result[tuple[str, ...], PluginPlanError]:
    decoded = _array(value, path)
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(items):
            pass
    strings: list[str] = []
    for index, item in enumerate(items):
        decoded_item = _string(item, f"{path}[{index}]")
        match decoded_item:
            case Err(error):
                return Err(error)
            case Ok(text):
                strings.append(text)
    values = tuple(strings)
    if values != tuple(sorted(set(values))):
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            path,
            "must contain unique values in sorted order",
        )
    return Ok(values)


def _pose_targets(motion: MotionConfig) -> dict[str | None, PoseTarget]:
    if isinstance(motion, MultiPoseMotion):
        return {ee: target for ee, target in motion.targets.items()}
    target = motion_pose_target(motion)
    return {None: target} if target is not None else {}


def _materialized_task(
    task: TaskConfig,
    pose_sets: Mapping[tuple[str, str, str | None], AdmittedPoseSet],
) -> TaskConfig:
    actions: list[ActionConfig] = []
    for action in task.actions:
        motions: list[MotionConfig] = []
        for motion in action.motion_list:
            targets = _pose_targets(motion)
            if not targets:
                motions.append(motion)
                continue
            materialized = {
                ee: replace(target, pose=PoseConfig(
                    source=PoseSource.INLINE, frame=target.pose.frame,
                    data=pose_sets[action.name, motion.name, ee].entries,
                    object=target.pose.object, link=target.pose.link,
                ))
                for ee, target in targets.items()
            }
            if isinstance(motion, MultiPoseMotion):
                motions.append(replace(motion, targets={ee: target for ee, target in materialized.items()
                                                       if ee is not None}))
            elif isinstance(motion, PoseMotion):
                motions.append(replace(motion, target=materialized[None]))
            elif isinstance(motion, RevoluteDoorMotion):
                motions.append(replace(motion, secondary_ee=materialized[None]))
        actions.append(
            ActionConfig(
                name=action.name,
                type=action.type,
                robot=action.robot,
                motion_list=tuple(motions),
                special=action.special,
            )
        )
    return TaskConfig(
        format_version=task.format_version,
        name=task.name,
        actions=tuple(actions),
        policy=task.policy,
    )


def _behaviour_plan_to_dict(
    plan: FrozenBehaviourPlan,
) -> Result[dict[str, object], PluginPlanError]:
    """Encode a plan without retaining live resources or mutable pose files."""

    authored = task_to_dict(plan.task.task)
    match authored:
        case Err(error):
            return _error(
                PluginPlanErrorCode.ENCODING_FAILED,
                error.path or "$.task",
                error.message,
            )
        case Ok(task_document):
            pass
    pose_lookup = {
        (pose_set.action_name, pose_set.motion_name, pose_set.ee): pose_set
        for pose_set in plan.task.pose_sets
    }
    materialized = task_to_dict(_materialized_task(plan.task.task, pose_lookup))
    match materialized:
        case Err(error):
            return _error(
                PluginPlanErrorCode.ENCODING_FAILED,
                error.path or "$.materialized_task",
                error.message,
            )
        case Ok(materialized_document):
            pass
    return Ok(
        {
            "schema_version": plan.schema_version,
            "plugin_id": plan.plugin_id,
            "plugin_version": plan.plugin_version,
            "program": {
                "uri": plan.program.uri,
                "sha256": plan.program.sha256,
            },
            "task": task_document,
            "materialized_task": materialized_document,
            "pose_sources": [
                {
                    "action": pose_set.action_name,
                    "motion": pose_set.motion_name,
                    **({"ee": pose_set.ee} if pose_set.ee is not None else {}),
                    "source": pose_set.source.value,
                    "origin": pose_set.origin,
                    "sha256": pose_set.sha256,
                }
                for pose_set in plan.task.pose_sets
            ],
            "bindings": [
                {
                    "logical_name": binding.logical_name,
                    "scene_reference": binding.scene_reference,
                    "entity_id": binding.entity_id,
                    "role": binding.role,
                }
                for binding in plan.bindings
            ],
            "planners": [
                {
                    "role": planner.role,
                    "identity": planner.identity,
                    "version": planner.version,
                    "sha256": planner.sha256,
                }
                for planner in plan.planners
            ],
            "annotations": {
                "grasp_selection": plan.annotations.grasp_selection.value,
                "place_selection": plan.annotations.place_selection.value,
            },
            "required_command_groups": list(plan.required_command_groups),
            "required_observation_channels": list(
                plan.required_observation_channels
            ),
            "digest": plan.digest,
        }
    )


def _decode_program(
    value: object,
) -> Result[FrozenProgram, PluginPlanError]:
    decoded = _mapping(value, "$.program")
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(mapping):
            pass
    fields = _exact_fields(mapping, frozenset({"uri", "sha256"}), "$.program")
    match fields:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    uri = _string(mapping["uri"], "$.program.uri")
    match uri:
        case Err(error):
            return Err(error)
        case Ok(uri_value):
            pass
    digest = _sha256(mapping["sha256"], "$.program.sha256")
    match digest:
        case Err(error):
            return Err(error)
        case Ok(digest_value):
            return Ok(FrozenProgram(uri_value, digest_value))


def _decode_bindings(
    value: object,
) -> Result[tuple[ResolvedBinding, ...], PluginPlanError]:
    decoded = _object_array(value, "$.bindings")
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(items):
            pass
    bindings: list[ResolvedBinding] = []
    for index, item in enumerate(items):
        path = f"$.bindings[{index}]"
        fields = _exact_fields(
            item,
            frozenset({"logical_name", "scene_reference", "entity_id", "role"}),
            path,
        )
        match fields:
            case Err(error):
                return Err(error)
            case Ok():
                pass
        values: list[str] = []
        for field in ("logical_name", "scene_reference", "entity_id", "role"):
            decoded_value = _string(item[field], f"{path}.{field}")
            match decoded_value:
                case Err(error):
                    return Err(error)
                case Ok(text):
                    values.append(text)
        if values[3] not in {"entity", "robot"}:
            return _error(
                PluginPlanErrorCode.INVALID_VALUE,
                f"{path}.role",
                "must be 'entity' or 'robot'",
            )
        bindings.append(ResolvedBinding(*values))
    result = tuple(bindings)
    expected = tuple(sorted(result, key=lambda item: (item.role, item.logical_name)))
    keys = {(item.role, item.logical_name) for item in result}
    if result != expected or len(keys) != len(result):
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$.bindings",
            "must contain unique bindings in canonical order",
        )
    return Ok(result)


def _decode_planners(
    value: object,
) -> Result[tuple[FrozenPlanner, ...], PluginPlanError]:
    decoded = _object_array(value, "$.planners")
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(items):
            pass
    planners: list[FrozenPlanner] = []
    for index, item in enumerate(items):
        path = f"$.planners[{index}]"
        fields = _exact_fields(
            item,
            frozenset({"role", "identity", "version", "sha256"}),
            path,
        )
        match fields:
            case Err(error):
                return Err(error)
            case Ok():
                pass
        strings: list[str] = []
        for field in ("role", "identity", "version"):
            decoded_value = _string(item[field], f"{path}.{field}")
            match decoded_value:
                case Err(error):
                    return Err(error)
                case Ok(text):
                    strings.append(text)
        if strings[0] not in {"manipulation", "navigation"}:
            return _error(
                PluginPlanErrorCode.INVALID_VALUE,
                f"{path}.role",
                "must be 'manipulation' or 'navigation'",
            )
        digest = _sha256(item["sha256"], f"{path}.sha256")
        match digest:
            case Err(error):
                return Err(error)
            case Ok(digest_value):
                planners.append(
                    FrozenPlanner(strings[0], strings[1], strings[2], digest_value)
                )
    result = tuple(planners)
    if len({item.role for item in result}) != len(result):
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$.planners",
            "must not contain duplicate Planner roles",
        )
    return Ok(result)


def _decode_annotations(
    value: object,
) -> Result[AnnotationConfig, PluginPlanError]:
    decoded = _mapping(value, "$.annotations")
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(mapping):
            pass
    fields = _exact_fields(
        mapping,
        frozenset({"grasp_selection", "place_selection"}),
        "$.annotations",
    )
    match fields:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    expected = AnnotationSelection.BEST_FEASIBLE.value
    for field in ("grasp_selection", "place_selection"):
        if mapping[field] != expected:
            return _error(
                PluginPlanErrorCode.INVALID_VALUE,
                f"$.annotations.{field}",
                f"must be {expected!r}",
            )
    return Ok(AnnotationConfig())


def _decode_pose_sources(
    value: object,
    frozen_inline: AdmittedTask,
) -> Result[tuple[AdmittedPoseSet, ...], PluginPlanError]:
    decoded = _object_array(value, "$.pose_sources")
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(items):
            pass
    metadata: dict[tuple[str, str, str | None], tuple[PoseSource, str, str]] = {}
    for index, item in enumerate(items):
        path = f"$.pose_sources[{index}]"
        fields = _exact_fields(
            item,
            frozenset({"action", "motion", "source", "origin", "sha256"} | ({"ee"} if "ee" in item else set())),
            path,
        )
        match fields:
            case Err(error):
                return Err(error)
            case Ok():
                pass
        strings: list[str] = []
        for field in ("action", "motion", "source", "origin"):
            decoded_value = _string(item[field], f"{path}.{field}")
            match decoded_value:
                case Err(error):
                    return Err(error)
                case Ok(text):
                    strings.append(text)
        source = next(
            (candidate for candidate in PoseSource if candidate.value == strings[2]),
            None,
        )
        if source is None:
            return _error(
                PluginPlanErrorCode.INVALID_VALUE,
                f"{path}.source",
                "must be a supported Pose source",
            )
        digest_result = _sha256(item["sha256"], f"{path}.sha256")
        match digest_result:
            case Err(digest_error):
                return Err(digest_error)
            case Ok(digest_value):
                pass
        ee: str | None = None
        if "ee" in item:
            match _string(item["ee"], f"{path}.ee"):
                case Err(error):
                    return Err(error)
                case Ok(ee_value):
                    ee = ee_value
        key = (strings[0], strings[1], ee)
        if key in metadata:
            return _error(
                PluginPlanErrorCode.INVALID_VALUE,
                path,
                "duplicates an Action/Motion/EE pose source",
            )
        metadata[key] = (source, strings[3], digest_value)

    inline_lookup = {
        (pose_set.action_name, pose_set.motion_name, pose_set.ee): pose_set
        for pose_set in frozen_inline.pose_sets
    }
    if set(metadata) != set(inline_lookup):
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$.pose_sources",
            "must contain exactly one source for every Motion pose target",
        )
    restored: list[AdmittedPoseSet] = []
    for inline_set in frozen_inline.pose_sets:
        key = (inline_set.action_name, inline_set.motion_name, inline_set.ee)
        source, origin, pose_digest = metadata[key]
        if pose_digest != inline_set.sha256:
            return _error(
                PluginPlanErrorCode.DIGEST_MISMATCH,
                "$.pose_sources",
                f"pose content digest does not match {key!r}",
            )
        restored.append(
            AdmittedPoseSet(
                action_name=inline_set.action_name,
                motion_name=inline_set.motion_name,
                source=source,
                origin=origin,
                entries=inline_set.entries,
                sha256=pose_digest,
                ee=inline_set.ee,
            )
        )
    return Ok(tuple(restored))


def _decode_tasks(
    authored_value: object,
    materialized_value: object,
) -> Result[tuple[TaskConfig, AdmittedTask, dict[str, object]], PluginPlanError]:
    authored_result = task_from_dict(authored_value)
    match authored_result:
        case Err(error):
            return _error(
                PluginPlanErrorCode.TASK_INVALID,
                error.path or "$.task",
                error.message,
            )
        case Ok(authored):
            pass
    materialized_result = task_from_dict(materialized_value)
    match materialized_result:
        case Err(error):
            return _error(
                PluginPlanErrorCode.TASK_INVALID,
                error.path or "$.materialized_task",
                error.message,
            )
        case Ok(materialized):
            pass
    if any(
        target.pose.source is not PoseSource.INLINE
        for action in materialized.actions
        for motion in action.motion_list
        for target in _pose_targets(motion).values()
    ):
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$.materialized_task",
            "must contain only inline pose sources",
        )
    admitted_result = admit_task(materialized)
    match admitted_result:
        case Err(AdmissionError() as admission_error):
            return _error(
                PluginPlanErrorCode.TASK_ADMISSION_FAILED,
                "$.materialized_task",
                admission_error.message,
            )
        case Err(ConfigurationError() as configuration_error):
            return _error(
                PluginPlanErrorCode.TASK_INVALID,
                configuration_error.path or "$.materialized_task",
                configuration_error.message,
            )
        case Ok(frozen_materialized):
            pass
    entry_lookup = {
        (pose_set.action_name, pose_set.motion_name, pose_set.ee): pose_set
        for pose_set in frozen_materialized.pose_sets
    }
    authored_keys = {
        (action.name, motion.name, ee)
        for action in authored.actions
        for motion in action.motion_list
        for ee in _pose_targets(motion)
    }
    if authored_keys != set(entry_lookup):
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$.materialized_task",
            "Pose Motion keys do not match the authored Task",
        )
    expected_materialized = _materialized_task(authored, entry_lookup)
    expected_document_result = task_to_dict(expected_materialized)
    match expected_document_result:
        case Err(error):
            return _error(
                PluginPlanErrorCode.ENCODING_FAILED,
                error.path or "$.materialized_task",
                error.message,
            )
        case Ok(expected_document):
            pass
    normalized_materialized = task_to_dict(materialized)
    match normalized_materialized:
        case Err(error):
            return _error(
                PluginPlanErrorCode.ENCODING_FAILED,
                error.path or "$.materialized_task",
                error.message,
            )
        case Ok(materialized_document):
            pass
    if materialized_document != expected_document:
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$.materialized_task",
            "may differ from the authored Task only by materialized pose data",
        )
    canonical_authored = task_to_dict(authored)
    match canonical_authored:
        case Err(error):
            return _error(
                PluginPlanErrorCode.ENCODING_FAILED,
                error.path or "$.task",
                error.message,
            )
        case Ok(task_document):
            pass
    return Ok((authored, frozen_materialized, task_document))


def _behaviour_plan_from_dict(
    value: object,
) -> Result[FrozenBehaviourPlan, PluginPlanError]:
    """Restore and authenticate a compiled plan without external resource reads."""

    decoded = _mapping(value, "$")
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(root):
            pass
    fields = _exact_fields(root, _BEHAVIOUR_FIELDS, "$")
    match fields:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    behaviour_schema_version = root["schema_version"]
    if (
        isinstance(behaviour_schema_version, bool)
        or not isinstance(behaviour_schema_version, int)
        or behaviour_schema_version != 1
    ):
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$.schema_version",
            "must be 1",
        )
    if root["plugin_id"] != PLUGIN_ID:
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$.plugin_id",
            f"must be {PLUGIN_ID!r}",
        )
    if root["plugin_version"] != PLUGIN_VERSION:
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$.plugin_version",
            f"must be {PLUGIN_VERSION!r}",
        )
    program = _decode_program(root["program"])
    match program:
        case Err(error):
            return Err(error)
        case Ok(program_value):
            pass
    tasks = _decode_tasks(root["task"], root["materialized_task"])
    match tasks:
        case Err(error):
            return Err(error)
        case Ok((authored, frozen_inline, task_document)):
            pass
    pose_sources = _decode_pose_sources(root["pose_sources"], frozen_inline)
    match pose_sources:
        case Err(error):
            return Err(error)
        case Ok(restored_pose_sets):
            pass
    bindings = _decode_bindings(root["bindings"])
    match bindings:
        case Err(error):
            return Err(error)
        case Ok(binding_values):
            pass
    planners = _decode_planners(root["planners"])
    match planners:
        case Err(error):
            return Err(error)
        case Ok(planner_values):
            pass
    annotations = _decode_annotations(root["annotations"])
    match annotations:
        case Err(error):
            return Err(error)
        case Ok(annotation_values):
            pass
    groups = _string_array(root["required_command_groups"], "$.required_command_groups")
    match groups:
        case Err(error):
            return Err(error)
        case Ok(group_values):
            pass
    channels = _string_array(
        root["required_observation_channels"],
        "$.required_observation_channels",
    )
    match channels:
        case Err(error):
            return Err(error)
        case Ok(channel_values):
            pass
    digest = _sha256(root["digest"], "$.digest")
    match digest:
        case Err(error):
            return Err(error)
        case Ok(digest_value):
            pass
    admitted = AdmittedTask(
        task=authored,
        pose_sets=restored_pose_sets,
        pose_bindings=frozen_inline.pose_bindings,
    )
    expected_digest = compute_behaviour_plan_digest(
        schema_version=1,
        plugin_id=PLUGIN_ID,
        plugin_version=PLUGIN_VERSION,
        program=program_value,
        admitted_task=admitted,
        task_document=task_document,
        bindings=binding_values,
        planners=planner_values,
        annotations=annotation_values,
        required_command_groups=group_values,
        required_observation_channels=channel_values,
    )
    if digest_value != expected_digest:
        return _error(
            PluginPlanErrorCode.DIGEST_MISMATCH,
            "$.digest",
            "does not authenticate the locked Plugin plan",
        )
    return Ok(
        FrozenBehaviourPlan(
            schema_version=1,
            plugin_id=PLUGIN_ID,
            plugin_version=PLUGIN_VERSION,
            program=program_value,
            task=admitted,
            bindings=binding_values,
            planners=planner_values,
            annotations=annotation_values,
            required_command_groups=group_values,
            required_observation_channels=channel_values,
            digest=digest_value,
        )
    )


_ROOT_FIELDS = frozenset(
    {
        "schema_version",
        "plugin_id",
        "plugin_version",
        "scene",
        "behaviour",
        "evaluation",
        "digest",
    }
)
_EVALUATION_FIELDS = frozenset({"format_version", "spec"})


def _branch_error(error: PluginPlanError, branch: str) -> Err[PluginPlanError]:
    suffix = error.path[1:] if error.path.startswith("$") else f".{error.path}"
    return _error(error.code, f"$.{branch}{suffix}", error.message)


def _evaluation_to_dict(plan: FrozenEvaluationPlan) -> dict[str, object]:
    return {"format_version": plan.format_version, "spec": plan.spec}


def _evaluation_from_dict(
    value: object,
) -> Result[FrozenEvaluationPlan, PluginPlanError]:
    decoded = _mapping(value, "$.evaluation")
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(document):
            pass
    fields = _exact_fields(document, _EVALUATION_FIELDS, "$.evaluation")
    match fields:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    version = document["format_version"]
    if isinstance(version, bool) or not isinstance(version, int) or version != 1:
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$.evaluation.format_version",
            "must be 1",
        )
    spec = _string(document["spec"], "$.evaluation.spec")
    match spec:
        case Err(error):
            return Err(error)
        case Ok(spec_value):
            return Ok(FrozenEvaluationPlan(1, spec_value))


def plugin_plan_to_dict(
    plan: FrozenPluginPlan,
) -> Result[dict[str, object], PluginPlanError]:
    """Encode the Scenario Run Lock and its independently frozen branches."""

    scene = _string(plan.scene, "$.scene")
    match scene:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    behaviour_document: dict[str, object] | None = None
    if plan.behaviour is not None:
        encoded = _behaviour_plan_to_dict(plan.behaviour)
        match encoded:
            case Err(error):
                return _branch_error(error, "behaviour")
            case Ok(value):
                behaviour_document = value
    if plan.behaviour is None and plan.evaluation is None:
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$",
            "must contain behaviour, evaluation, or both",
        )
    return Ok(
        {
            "schema_version": plan.schema_version,
            "plugin_id": plan.plugin_id,
            "plugin_version": plan.plugin_version,
            "scene": plan.scene,
            "behaviour": behaviour_document,
            "evaluation": (
                _evaluation_to_dict(plan.evaluation)
                if plan.evaluation is not None
                else None
            ),
            "digest": plan.digest,
        }
    )


def plugin_plan_from_dict(
    value: object,
) -> Result[FrozenPluginPlan, PluginPlanError]:
    """Restore and authenticate a Scenario Run Lock without resource reads."""

    decoded = _mapping(value, "$")
    match decoded:
        case Err(error):
            return Err(error)
        case Ok(root):
            pass
    fields = _exact_fields(root, _ROOT_FIELDS, "$")
    match fields:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    schema_version = root["schema_version"]
    if (
        isinstance(schema_version, bool)
        or not isinstance(schema_version, int)
        or schema_version != 2
    ):
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$.schema_version",
            "must be 2",
        )
    if root["plugin_id"] != PLUGIN_ID:
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$.plugin_id",
            f"must be {PLUGIN_ID!r}",
        )
    if root["plugin_version"] != PLUGIN_VERSION:
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$.plugin_version",
            f"must be {PLUGIN_VERSION!r}",
        )
    scene = _string(root["scene"], "$.scene")
    match scene:
        case Err(error):
            return Err(error)
        case Ok(scene_value):
            pass
    behaviour: FrozenBehaviourPlan | None = None
    if root["behaviour"] is not None:
        decoded_behaviour = _behaviour_plan_from_dict(root["behaviour"])
        match decoded_behaviour:
            case Err(error):
                return _branch_error(error, "behaviour")
            case Ok(branch):
                behaviour = branch
    evaluation: FrozenEvaluationPlan | None = None
    if root["evaluation"] is not None:
        decoded_evaluation = _evaluation_from_dict(root["evaluation"])
        match decoded_evaluation:
            case Err(error):
                return Err(error)
            case Ok(evaluation_branch):
                evaluation = evaluation_branch
    if behaviour is None and evaluation is None:
        return _error(
            PluginPlanErrorCode.INVALID_VALUE,
            "$",
            "must contain behaviour, evaluation, or both",
        )
    digest = _sha256(root["digest"], "$.digest")
    match digest:
        case Err(error):
            return Err(error)
        case Ok(digest_value):
            pass
    expected = compute_plugin_plan_digest(
        schema_version=2,
        plugin_id=PLUGIN_ID,
        plugin_version=PLUGIN_VERSION,
        scene=scene_value,
        behaviour=behaviour,
        evaluation=evaluation,
    )
    if digest_value != expected:
        return _error(
            PluginPlanErrorCode.DIGEST_MISMATCH,
            "$.digest",
            "does not authenticate the locked Scenario plan",
        )
    return Ok(
        FrozenPluginPlan(
            schema_version=2,
            plugin_id=PLUGIN_ID,
            plugin_version=PLUGIN_VERSION,
            scene=scene_value,
            behaviour=behaviour,
            evaluation=evaluation,
            digest=digest_value,
        )
    )


__all__ = ["plugin_plan_from_dict", "plugin_plan_to_dict"]
