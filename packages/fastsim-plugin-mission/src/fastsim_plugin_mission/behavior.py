"""Admission of the locked FastSim ``scenario.behavior.task`` value."""

from __future__ import annotations

from dataclasses import dataclass

from fastsim.plan import FrozenDict, thaw

from .task.config.admission import AdmittedTask, admit_task
from .task.config.codec import task_from_dict
from .task.motions import JointMotion, MotionConfig, NavigationMotion, PoseMotion
from .task.result import Err, Ok, Result


@dataclass(frozen=True, slots=True)
class MissionBehaviorError:
    code: str
    path: str
    message: str


def _error(code: str, path: str, message: str) -> Err[MissionBehaviorError]:
    return Err(MissionBehaviorError(code, path, message))


def _unsupported_attachment(motion: MotionConfig, path: str) -> MissionBehaviorError | None:
    if motion.attachment is not None:
        return MissionBehaviorError(
            "ATTACHMENT_SERVICE_UNAVAILABLE",
            f"{path}.attachment",
            "FastSim does not expose a plugin attachment mutation service",
        )
    return None


def _unsupported_motion(motion: MotionConfig, path: str) -> MissionBehaviorError | None:
    if isinstance(motion, PoseMotion):
        if motion.solver_profile is not None:
            return MissionBehaviorError(
                "PLANNER_BINDING_UNAVAILABLE",
                f"{path}.solver_profile",
                "the public FastSim Mission adapter does not yet map PoseMotion into the cuRobo v2 pose API",
            )
        return MissionBehaviorError(
            "MOTION_ADAPTER_UNAVAILABLE",
            path,
            "the current public FastSim Mission adapter supports direct joint and navigation Motions only",
        )
    if not isinstance(motion, (JointMotion, NavigationMotion)):
        return MissionBehaviorError(
            "MOTION_ADAPTER_UNAVAILABLE",
            path,
            "the current public FastSim Mission adapter supports direct joint and navigation Motions only",
        )
    return None


def admit_behavior_task(
    behavior: object,
    *,
    task_name: str,
) -> Result[AdmittedTask, MissionBehaviorError]:
    """Decode the one canonical behavior shape without compatibility aliases."""

    if type(behavior) is not FrozenDict:
        return _error("BEHAVIOR_INVALID", "scenario.behavior", "must be a locked mapping")
    if tuple(behavior) != ("task",):
        return _error(
            "BEHAVIOR_FIELDS_INVALID",
            "scenario.behavior",
            "must contain exactly the 'task' field",
        )
    document = thaw(behavior)
    if type(document) is not dict:
        return _error("BEHAVIOR_INVALID", "scenario.behavior", "could not be detached")
    actions = document.get("task")
    if type(actions) is not list or not actions:
        return _error(
            "TASK_INVALID",
            "scenario.behavior.task",
            "must be a non-empty Action list",
        )
    decoded = task_from_dict(
        {
            "format_version": 1,
            "name": task_name,
            "actions": actions,
            "policy": {
                "retry": {"max_attempts": 1},
                "snapshot": {"enabled": False},
            },
        }
    )
    match decoded:
        case Err(configuration_error):
            legacy_path = configuration_error.path or "$.actions"
            suffix = legacy_path.removeprefix("$.actions")
            return _error(
                "TASK_INVALID",
                f"scenario.behavior.task{suffix}",
                configuration_error.message,
            )
        case Ok(task):
            pass
    indexed_motions = tuple(
        (
            motion,
            f"scenario.behavior.task.{action_index}.motions.{motion.name}",
        )
        for action_index, action in enumerate(task.actions)
        for motion in action.motion_list
    )
    # Attachment mutation is a hard Core capability gap, independent of the
    # motion adapter needed by the same Action. Report the root blocker first.
    for motion, path in indexed_motions:
        unsupported = _unsupported_attachment(motion, path)
        if unsupported is not None:
            return Err(unsupported)
    for motion, path in indexed_motions:
        unsupported = _unsupported_motion(motion, path)
        if unsupported is not None:
            return Err(unsupported)
    admitted = admit_task(task)
    match admitted:
        case Err(admission_error):
            return _error("TASK_ADMISSION_FAILED", "scenario.behavior.task", str(admission_error))
        case Ok(value):
            return Ok(value)


__all__ = ("MissionBehaviorError", "admit_behavior_task")
