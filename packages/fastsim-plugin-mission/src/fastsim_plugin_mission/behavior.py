"""Admission of the locked FastSim ``scenario.behavior.task`` value."""

from __future__ import annotations

from dataclasses import dataclass

from fastsim.plan import FrozenDict, thaw

from .blueprint.admission import AdmittedBlueprint
from .task.result import Err, Ok, Result


@dataclass(frozen=True, slots=True)
class MissionBehaviorError:
    code: str
    path: str
    message: str


def _error(code: str, path: str, message: str) -> Err[MissionBehaviorError]:
    return Err(MissionBehaviorError(code, path, message))


def admit_behavior_task(
    behavior: object,
    *,
    task_name: str,
) -> Result[AdmittedBlueprint, MissionBehaviorError]:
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
    from .blueprint.admission import admit_blueprint
    from .blueprint.compiler import compile_blueprint
    from .blueprint.model import BlueprintCompileError

    try:
        return Ok(admit_blueprint(compile_blueprint(document.get("task"))))
    except BlueprintCompileError as error:
        return _error(error.code, "scenario.behavior.task" + error.path.removeprefix("$"), error.message)


__all__ = ("MissionBehaviorError", "admit_behavior_task")
