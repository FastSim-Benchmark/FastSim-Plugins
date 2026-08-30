"""Typed execution results and deterministic trace events."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum

from fastsim_plugin_mission.task.ports.models import RetryHint, StateRevision


class ExecutionStatus(StrEnum):
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELLED = "cancelled"


class FailureOrigin(StrEnum):
    CONFIGURATION = "configuration"
    SOLVER = "solver"
    SIMULATOR = "simulator"
    PORT = "port"
    CANCELLATION = "cancellation"


class TraceEventKind(StrEnum):
    TASK_STARTED = "task_started"
    TASK_SUCCEEDED = "task_succeeded"
    TASK_FAILED = "task_failed"
    TASK_CANCELLED = "task_cancelled"
    ACTION_STARTED = "action_started"
    ACTION_SUCCEEDED = "action_succeeded"
    ACTION_FAILED = "action_failed"
    ACTION_CANCELLED = "action_cancelled"
    MOTION_PLANNING = "motion_planning"
    SOLVER_CANDIDATE_REJECTED = "solver_candidate_rejected"
    MOTION_SUBMITTED = "motion_submitted"
    MOTION_SUCCEEDED = "motion_succeeded"
    MOTION_FAILED = "motion_failed"
    MOTION_CANCEL_REQUESTED = "motion_cancel_requested"
    MOTION_CANCELLED = "motion_cancelled"
    SNAPSHOT_CREATED = "snapshot_created"
    SNAPSHOT_RESTORED = "snapshot_restored"
    RETRY_STARTED = "retry_started"


@dataclass(frozen=True, slots=True)
class TraceEvent:
    sequence: int
    kind: TraceEventKind
    action_name: str | None = None
    motion_name: str | None = None
    attempt: int | None = None
    candidate_name: str | None = None
    state_revision: StateRevision | None = None
    checkpoint_id: str | None = None
    error_code: str | None = None
    message: str | None = None

    def __post_init__(self) -> None:
        if self.checkpoint_id is not None and (
            not isinstance(self.checkpoint_id, str) or not self.checkpoint_id.strip()
        ):
            raise ValueError("checkpoint_id must be a non-empty string when present")


@dataclass(frozen=True, slots=True)
class MotionExecutionRecord:
    action_name: str
    motion_name: str
    attempt: int
    status: ExecutionStatus
    candidate_name: str | None
    state_revision: StateRevision
    failure_origin: FailureOrigin | None = None
    retry_hint: RetryHint | None = None
    error_code: str | None = None
    message: str | None = None


@dataclass(frozen=True, slots=True)
class ActionExecutionResult:
    action_name: str
    status: ExecutionStatus
    attempts: int
    motions: tuple[MotionExecutionRecord, ...]
    error_code: str | None = None
    message: str | None = None


@dataclass(frozen=True, slots=True)
class TaskExecutionResult:
    task_name: str
    status: ExecutionStatus
    actions: tuple[ActionExecutionResult, ...]
    trace: tuple[TraceEvent, ...]
    error_code: str | None = None
    message: str | None = None

    @property
    def succeeded(self) -> bool:
        return self.status is ExecutionStatus.SUCCEEDED


def execution_result_to_dict(result: TaskExecutionResult) -> dict[str, object]:
    return {
        "task_name": result.task_name,
        "status": result.status.value,
        "error_code": result.error_code,
        "message": result.message,
        "actions": [
            {
                "action_name": action.action_name,
                "status": action.status.value,
                "attempts": action.attempts,
                "error_code": action.error_code,
                "message": action.message,
                "motions": [
                    {
                        "action_name": motion.action_name,
                        "motion_name": motion.motion_name,
                        "attempt": motion.attempt,
                        "status": motion.status.value,
                        "candidate_name": motion.candidate_name,
                        "state_revision": motion.state_revision,
                        "failure_origin": (
                            motion.failure_origin.value
                            if motion.failure_origin is not None
                            else None
                        ),
                        "retry_hint": (
                            motion.retry_hint.value
                            if motion.retry_hint is not None
                            else None
                        ),
                        "error_code": motion.error_code,
                        "message": motion.message,
                    }
                    for motion in action.motions
                ],
            }
            for action in result.actions
        ],
        "trace": [
            {
                "sequence": event.sequence,
                "kind": event.kind.value,
                "action_name": event.action_name,
                "motion_name": event.motion_name,
                "attempt": event.attempt,
                "candidate_name": event.candidate_name,
                "state_revision": event.state_revision,
                "checkpoint_id": event.checkpoint_id,
                "error_code": event.error_code,
                "message": event.message,
            }
            for event in result.trace
        ],
    }
