"""Compile private Plugin configuration into a deterministic frozen plan."""

from __future__ import annotations

import hashlib

from fastsim_plugin_mission.runtime.config import (
    BehaviourConfig,
    ScenarioPluginConfig,
    decode_plugin_config,
)
from fastsim_plugin_mission.runtime.context import (
    CompileStorage,
    LockedPlannerDependency,
    LockedTextResource,
    PluginCapability,
    ResolvedSceneEntity,
)
from fastsim_plugin_mission.runtime.errors import PluginCompileError, PluginCompileErrorCode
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
from fastsim_plugin_mission.task.config.admission import admit_task
from fastsim_plugin_mission.task.config.codec import loads_task, task_to_dict
from fastsim_plugin_mission.task.config.models import TaskConfig
from fastsim_plugin_mission.task.errors import AdmissionError, ConfigurationError
from fastsim_plugin_mission.task.motions import (
    CuroboAttachmentMotion,
    JointMotion,
    MultiPoseMotion,
    NavigationMotion,
    PhysicalAttachmentMotion,
    PoseMotion,
)
from fastsim_plugin_mission.task.motions.models import motion_pose_target, motion_pose_targets
from fastsim_plugin_mission.task.result import Err, Ok, Result


def _error(
    code: PluginCompileErrorCode,
    path: str,
    message: str,
    origin: str,
) -> Err[PluginCompileError]:
    return Err(PluginCompileError(code, path, message, origin))


def _behaviour_error(error: PluginCompileError) -> Err[PluginCompileError]:
    suffix = error.path[1:] if error.path.startswith("$") else f".{error.path}"
    return Err(
        PluginCompileError(
            error.code,
            f"$.scenario.behaviour{suffix}",
            error.message,
            error.origin,
        )
    )


def _validate_program_resource(
    resource: LockedTextResource,
    expected_uri: str,
) -> Result[None, PluginCompileError]:
    if resource.uri != expected_uri:
        return _error(
            PluginCompileErrorCode.RESOURCE_UNAVAILABLE,
            "$.program",
            "compile context returned a different program URI",
            "resource",
        )
    actual = hashlib.sha256(resource.text.encode("utf-8")).hexdigest()
    if resource.sha256 != actual:
        return _error(
            PluginCompileErrorCode.RESOURCE_DIGEST_MISMATCH,
            "$.program",
            "program content does not match its locked SHA-256",
            "resource",
        )
    return Ok(None)


def _task_object_names(task: TaskConfig) -> frozenset[str]:
    names: set[str] = set()
    for action in task.actions:
        for motion in action.motion_list:
            targets = tuple(motion_pose_targets(motion).values())
            if not targets:
                single = motion_pose_target(motion)
                targets = () if single is None else (single,)
            for target in targets:
                if target.pose.object is not None:
                    names.add(target.pose.object)
                names.update(
                    item.from_object
                    for item in target.trans
                    if item.from_object is not None
                )
            if isinstance(motion, (PhysicalAttachmentMotion, CuroboAttachmentMotion)):
                names.add(motion.object)
    return frozenset(names)


def _resolve_entity(
    logical_name: str,
    scene_reference: str,
    context: CompileStorage,
) -> Result[ResolvedBinding, PluginCompileError]:
    resolved = context.resolve_scene_entity(scene_reference)
    match resolved:
        case Err(error):
            return _error(
                PluginCompileErrorCode.BINDING_INVALID,
                f"$.bindings.{logical_name}",
                error.message,
                "scene",
            )
        case Ok(ResolvedSceneEntity(reference, entity_id)):
            if reference != scene_reference or not entity_id.strip():
                return _error(
                    PluginCompileErrorCode.BINDING_INVALID,
                    f"$.bindings.{logical_name}",
                    "compile context returned an invalid scene entity",
                    "scene",
                )
            return Ok(
                ResolvedBinding(
                    logical_name,
                    reference,
                    entity_id,
                    "entity",
                )
            )


def _resolve_bindings(
    config: BehaviourConfig,
    task: TaskConfig,
    context: CompileStorage,
) -> Result[tuple[ResolvedBinding, ...], PluginCompileError]:
    configured = {binding.logical_name: binding for binding in config.bindings}
    required_objects = _task_object_names(task)
    missing = tuple(sorted(required_objects - set(configured)))
    if missing:
        return _error(
            PluginCompileErrorCode.BINDING_MISSING,
            f"$.bindings.{missing[0]}",
            f"Task object {missing[0]!r} has no Plugin binding",
            "configuration",
        )
    resolved_bindings: list[ResolvedBinding] = []
    for logical_name in sorted(configured):
        binding = configured[logical_name]
        result = _resolve_entity(
            logical_name,
            binding.scene_reference,
            context,
        )
        match result:
            case Err(binding_error):
                return Err(binding_error)
            case Ok(value):
                resolved_bindings.append(value)

    for robot_name in sorted({action.robot for action in task.actions}):
        resolved = context.resolve_robot(robot_name)
        match resolved:
            case Err(service_error):
                return _error(
                    PluginCompileErrorCode.BINDING_INVALID,
                    f"$.task.robots.{robot_name}",
                    service_error.message,
                    "session",
                )
            case Ok(ResolvedSceneEntity(reference, entity_id)):
                if not reference.strip() or not entity_id.strip():
                    return _error(
                        PluginCompileErrorCode.BINDING_INVALID,
                        f"$.task.robots.{robot_name}",
                        "compile context returned an invalid robot entity",
                        "session",
                    )
                resolved_bindings.append(
                    ResolvedBinding(
                        robot_name,
                        reference,
                        entity_id,
                        "robot",
                    )
                )
    return Ok(
        tuple(
            sorted(
                resolved_bindings,
                key=lambda item: (item.role, item.logical_name),
            )
        )
    )


def _lock_one_planner(
    role: str,
    identity: str,
    context: CompileStorage,
) -> Result[FrozenPlanner, PluginCompileError]:
    locked = context.lock_planner(identity)
    match locked:
        case Err(error):
            return _error(
                PluginCompileErrorCode.DEPENDENCY_UNAVAILABLE,
                f"$.planner.{role}",
                error.message,
                "planner",
            )
        case Ok(LockedPlannerDependency(locked_identity, version, sha256)):
            if (
                locked_identity != identity
                or not version.strip()
                or len(sha256) != 64
                or any(character not in "0123456789abcdef" for character in sha256)
            ):
                return _error(
                    PluginCompileErrorCode.DEPENDENCY_UNAVAILABLE,
                    f"$.planner.{role}",
                    "compile context locked a different Planner identity",
                    "planner",
                )
            return Ok(FrozenPlanner(role, locked_identity, version, sha256))


def _lock_planners(
    config: BehaviourConfig,
    context: CompileStorage,
) -> Result[tuple[FrozenPlanner, ...], PluginCompileError]:
    configured = (
        ("manipulation", config.planner.manipulation),
        ("navigation", config.planner.navigation),
    )
    planners: list[FrozenPlanner] = []
    for role, identity in configured:
        if identity is None:
            continue
        result = _lock_one_planner(role, identity, context)
        match result:
            case Err(error):
                return Err(error)
            case Ok(planner):
                planners.append(planner)
    return Ok(tuple(planners))


def _check_planner_dependencies(
    config: BehaviourConfig,
    task: TaskConfig,
) -> Result[None, PluginCompileError]:
    requires_manipulation = any(
        isinstance(motion, (JointMotion, PoseMotion, MultiPoseMotion, CuroboAttachmentMotion))
        and motion.solver_profile is not None
        for action in task.actions
        for motion in action.motion_list
    )
    requires_navigation = any(
        isinstance(motion, NavigationMotion) and motion.solver_profile is not None
        for action in task.actions
        for motion in action.motion_list
    )
    if requires_manipulation and config.planner.manipulation is None:
        return _error(
            PluginCompileErrorCode.DEPENDENCY_UNAVAILABLE,
            "$.planner.manipulation",
            "profiled arm Motions require a locked manipulation Planner",
            "planner",
        )
    if requires_navigation and config.planner.navigation is None:
        return _error(
            PluginCompileErrorCode.DEPENDENCY_UNAVAILABLE,
            "$.planner.navigation",
            "profiled Navigation Motions require a locked navigation Planner",
            "planner",
        )
    return Ok(None)


def _required_capabilities(task: TaskConfig) -> frozenset[PluginCapability]:
    required: set[PluginCapability] = set()
    if task.policy.snapshot.enabled:
        required.add(PluginCapability.SNAPSHOT_RESTORE)
    for action in task.actions:
        for motion in action.motion_list:
            if isinstance(motion, PhysicalAttachmentMotion):
                required.add(PluginCapability.ATTACHMENT_COMMAND)
            if isinstance(motion, PoseMotion) and motion.solver_profile is None:
                required.add(PluginCapability.ABSOLUTE_EE_POSE_COMMAND)
            if isinstance(motion, NavigationMotion):
                required.add(
                    PluginCapability.NAVIGATION_GOAL_COMMAND
                    if motion.solver_profile is None
                    else PluginCapability.NAVIGATION_PATH_COMMAND
                )
    return frozenset(required)


def _check_capabilities(
    task: TaskConfig,
    context: CompileStorage,
) -> Result[None, PluginCompileError]:
    missing = tuple(sorted(_required_capabilities(task) - context.capabilities))
    if missing:
        return _error(
            PluginCompileErrorCode.CAPABILITY_UNAVAILABLE,
            "$.program",
            f"FastSim session lacks required capability {missing[0].value!r}",
            "capability",
        )
    return Ok(None)


def _requirements(task: TaskConfig) -> tuple[tuple[str, ...], tuple[str, ...]]:
    command_groups = {"arm", "gripper"}
    observations = {
        "robot.joint_position",
        "robot.ee_pose",
        "scene.entity_pose",
    }
    if any(isinstance(motion, NavigationMotion) for action in task.actions for motion in action.motion_list):
        command_groups.add("base")
        observations.add("robot.base_pose")
    return tuple(sorted(command_groups)), tuple(sorted(observations))


def _compile_behaviour_plan(
    config: BehaviourConfig,
    context: CompileStorage,
) -> Result[FrozenBehaviourPlan, PluginCompileError]:
    loaded = context.load_text_resource(config.program)
    match loaded:
        case Err(resource_error):
            return _error(
                PluginCompileErrorCode.RESOURCE_UNAVAILABLE,
                "$.program",
                resource_error.message,
                "resource",
            )
        case Ok(resource):
            pass
    valid_resource = _validate_program_resource(resource, config.program)
    match valid_resource:
        case Err(digest_error):
            return Err(digest_error)
        case Ok():
            pass
    loaded_task = loads_task(resource.text, resource.format)
    match loaded_task:
        case Err(task_error):
            return _error(
                PluginCompileErrorCode.TASK_INVALID,
                task_error.path or "$",
                task_error.message,
                "task",
            )
        case Ok(task):
            pass
    admitted_result = admit_task(task, base_path=resource.base_path)
    match admitted_result:
        case Err(AdmissionError() as admission_error):
            return _error(
                PluginCompileErrorCode.TASK_ADMISSION_FAILED,
                "$.program",
                admission_error.message,
                "admission",
            )
        case Err(ConfigurationError() as admission_config_error):
            return _error(
                PluginCompileErrorCode.TASK_INVALID,
                admission_config_error.path or "$",
                admission_config_error.message,
                "task",
            )
        case Ok(admitted):
            pass
    capabilities = _check_capabilities(task, context)
    match capabilities:
        case Err(capability_error):
            return Err(capability_error)
        case Ok():
            pass
    bindings = _resolve_bindings(config, task, context)
    match bindings:
        case Err(binding_error):
            return Err(binding_error)
        case Ok(binding_values):
            pass
    dependency_requirements = _check_planner_dependencies(config, task)
    match dependency_requirements:
        case Err(dependency_error):
            return Err(dependency_error)
        case Ok():
            pass
    planners = _lock_planners(config, context)
    match planners:
        case Err(planner_error):
            return Err(planner_error)
        case Ok(planner_values):
            pass
    encoded_task = task_to_dict(task)
    match encoded_task:
        case Err(encoding_error):
            return _error(
                PluginCompileErrorCode.PLAN_ENCODING_FAILED,
                encoding_error.path or "$",
                encoding_error.message,
                "task",
            )
        case Ok(task_document):
            pass
    groups, channels = _requirements(task)
    program = FrozenProgram(resource.uri, resource.sha256)
    digest = compute_behaviour_plan_digest(
        schema_version=1,
        plugin_id=PLUGIN_ID,
        plugin_version=PLUGIN_VERSION,
        program=program,
        admitted_task=admitted,
        task_document=task_document,
        bindings=binding_values,
        planners=planner_values,
        annotations=config.annotations,
        required_command_groups=groups,
        required_observation_channels=channels,
    )
    return Ok(
        FrozenBehaviourPlan(
            schema_version=1,
            plugin_id=PLUGIN_ID,
            plugin_version=PLUGIN_VERSION,
            program=program,
            task=admitted,
            bindings=binding_values,
            planners=planner_values,
            annotations=config.annotations,
            required_command_groups=groups,
            required_observation_channels=channels,
            digest=digest,
        )
    )


def _freeze_evaluation(config: ScenarioPluginConfig) -> FrozenEvaluationPlan | None:
    evaluation = config.evaluation
    if evaluation is None:
        return None
    return FrozenEvaluationPlan(evaluation.format_version, evaluation.spec)


def compile_plugin_plan(
    raw_config: object,
    context: CompileStorage,
) -> Result[FrozenPluginPlan, PluginCompileError]:
    decoded = decode_plugin_config(raw_config)
    match decoded:
        case Err(config_error):
            return _error(
                PluginCompileErrorCode.CONFIGURATION_INVALID,
                config_error.path,
                config_error.message,
                "configuration",
            )
        case Ok(config):
            pass
    if config.behaviour is None:
        behaviour: FrozenBehaviourPlan | None = None
    else:
        compiled = _compile_behaviour_plan(config.behaviour, context)
        match compiled:
            case Err(error):
                return _behaviour_error(error)
            case Ok(value):
                behaviour = value
    evaluation = _freeze_evaluation(config)
    digest = compute_plugin_plan_digest(
        schema_version=2,
        plugin_id=PLUGIN_ID,
        plugin_version=PLUGIN_VERSION,
        scene=config.scene,
        behaviour=behaviour,
        evaluation=evaluation,
    )
    return Ok(
        FrozenPluginPlan(
            schema_version=2,
            plugin_id=PLUGIN_ID,
            plugin_version=PLUGIN_VERSION,
            scene=config.scene,
            behaviour=behaviour,
            evaluation=evaluation,
            digest=digest,
        )
    )


__all__ = ["PLUGIN_ID", "PLUGIN_VERSION", "compile_plugin_plan"]
