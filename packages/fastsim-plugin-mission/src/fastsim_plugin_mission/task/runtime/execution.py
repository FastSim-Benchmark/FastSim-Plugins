"""Task aggregate root that owns one complete UniSolver session."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from threading import RLock

from fastsim_plugin_mission.task.config.admission import AdmittedTask
from fastsim_plugin_mission.task.config.models import TaskConfig
from fastsim_plugin_mission.task.ports.simulator import ProjectedMotionAdmissionPort, SimulatorPort
from fastsim_plugin_mission.task.result import Err as TaskErr
from fastsim_plugin_mission.task.result import Ok as TaskOk
from fastsim_plugin_mission.task.result import Result as TaskResult
from fastsim_plugin_mission.task.runtime.cancellation import CancellationToken
from fastsim_plugin_mission.task.runtime.engine import TaskExecutionEngine
from fastsim_plugin_mission.task.runtime.results import ExecutionStatus, TaskExecutionResult
from fastsim_plugin_mission.task.solver import (
    OwnedUniSolverPlanner,
    TaskPhysicalPlanningSnapshotProvider,
    TaskPlanningSnapshotProvider,
    TaskProjectionSafetyEvidenceProvider,
    TaskSolverConfiguration,
)
from fastsim_plugin_mission.task.unisolver import Err as SolverErr
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk
from fastsim_plugin_mission.task.unisolver import Result as SolverResult
from fastsim_plugin_mission.task.unisolver import SolverSessionError, UniSolverSession


class TaskExecutionState(StrEnum):
    CREATED = "created"
    RUNNING = "running"
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELLED = "cancelled"


class TaskExecutionErrorCode(StrEnum):
    SOLVER_CREATE_FAILED = "solver_create_failed"
    SOLVER_PREPARE_FAILED = "solver_prepare_failed"
    SOLVER_BINDING_FAILED = "solver_binding_failed"
    ENGINE_FAILED = "engine_failed"
    CLEANUP_FAILED = "cleanup_failed"
    ALREADY_RUN = "already_run"
    CLOSED = "closed"


@dataclass(frozen=True, slots=True)
class TaskExecutionError:
    code: TaskExecutionErrorCode
    message: str
    result: TaskExecutionResult | None = None


class TaskExecution:
    """Single-use Task execution that exclusively owns its UniSolver session."""

    def __init__(
        self,
        task: TaskConfig | AdmittedTask,
        simulator: SimulatorPort,
        session: UniSolverSession,
        planner: OwnedUniSolverPlanner,
    ) -> None:
        self.task = task.task if isinstance(task, AdmittedTask) else task
        self._input_task = task
        self._simulator = simulator
        self._solver = session
        self._planner = planner
        self._engine = TaskExecutionEngine(task, planner, simulator)
        self._cancellation = CancellationToken()
        self._state = TaskExecutionState.CREATED
        self._closed = False
        self._lock = RLock()

    @classmethod
    def create(
        cls,
        task: TaskConfig | AdmittedTask,
        simulator: SimulatorPort,
        solver_configuration: TaskSolverConfiguration,
        *,
        projection_safety_evidence_provider: TaskProjectionSafetyEvidenceProvider
        | None = None,
    ) -> TaskResult[TaskExecution, TaskExecutionError]:
        match UniSolverSession.create(
            solver_configuration.unisolver_specs,
            backend_registry=solver_configuration.backend_registry,
        ):
            case SolverErr(create_error):
                return TaskErr(
                    TaskExecutionError(
                        TaskExecutionErrorCode.SOLVER_CREATE_FAILED,
                        create_error.message,
                    )
                )
            case SolverOk(session):
                pass
            case _:
                return TaskErr(
                    TaskExecutionError(
                        TaskExecutionErrorCode.SOLVER_CREATE_FAILED,
                        "UniSolver returned an invalid create result",
                    )
                )
        match session.prepare():
            case SolverErr(prepare_error):
                cleanup = session.close()
                message = _message_with_cleanup(prepare_error.message, cleanup)
                return TaskErr(
                    TaskExecutionError(
                        TaskExecutionErrorCode.SOLVER_PREPARE_FAILED,
                        message,
                    )
                )
            case SolverOk():
                pass
            case _:
                cleanup = session.close()
                return TaskErr(
                    TaskExecutionError(
                        TaskExecutionErrorCode.SOLVER_PREPARE_FAILED,
                        _message_with_cleanup(
                            "UniSolver returned an invalid prepare result",
                            cleanup,
                        ),
                    )
                )
        snapshot_provider = (
            simulator
            if isinstance(simulator, TaskPlanningSnapshotProvider)
            else None
        )
        physical_snapshot_provider = (
            simulator
            if isinstance(simulator, TaskPhysicalPlanningSnapshotProvider)
            else None
        )
        projected_motion_admission = (
            simulator
            if isinstance(simulator, ProjectedMotionAdmissionPort)
            else None
        )
        match OwnedUniSolverPlanner.create(
            session,
            solver_configuration,
            snapshot_provider,
            physical_snapshot_provider,
            projected_motion_admission,
            projection_safety_evidence_provider,
        ):
            case TaskErr(binding_error):
                cleanup = session.close()
                return TaskErr(
                    TaskExecutionError(
                        TaskExecutionErrorCode.SOLVER_BINDING_FAILED,
                        _message_with_cleanup(binding_error.message, cleanup),
                    )
                )
            case TaskOk(planner):
                pass
        match planner.validate_task(task):
            case TaskErr(binding_error):
                cleanup = session.close()
                message = _message_with_cleanup(binding_error.message, cleanup)
                return TaskErr(
                    TaskExecutionError(
                        TaskExecutionErrorCode.SOLVER_BINDING_FAILED,
                        message,
                    )
                )
            case TaskOk():
                return TaskOk(cls(task, simulator, session, planner))
            case _:
                cleanup = session.close()
                return TaskErr(
                    TaskExecutionError(
                        TaskExecutionErrorCode.SOLVER_BINDING_FAILED,
                        _message_with_cleanup(
                            "Task solver binding returned an invalid result",
                            cleanup,
                        ),
                    )
                )

    @property
    def state(self) -> TaskExecutionState:
        return self._state

    @property
    def closed(self) -> bool:
        return self._closed

    def run(self) -> TaskResult[TaskExecutionResult, TaskExecutionError]:
        with self._lock:
            if self._closed:
                return TaskErr(
                    TaskExecutionError(
                        TaskExecutionErrorCode.CLOSED,
                        "TaskExecution is closed",
                    )
                )
            if self._state is not TaskExecutionState.CREATED:
                return TaskErr(
                    TaskExecutionError(
                        TaskExecutionErrorCode.ALREADY_RUN,
                        "TaskExecution is single-use",
                    )
                )
            self._state = TaskExecutionState.RUNNING
        try:
            engine_result = self._engine.run(self._cancellation)
        except Exception as engine_exception:
            close_result = self._solver.close()
            with self._lock:
                self._closed = True
                self._state = TaskExecutionState.FAILED
            return TaskErr(
                TaskExecutionError(
                    TaskExecutionErrorCode.ENGINE_FAILED,
                    _message_with_cleanup(
                        "Task Engine raised "
                        f"{type(engine_exception).__name__}: {engine_exception}",
                        close_result,
                    ),
                )
            )
        match engine_result:
            case TaskErr(engine_error):
                close_result = self._solver.close()
                with self._lock:
                    self._closed = True
                    self._state = TaskExecutionState.FAILED
                return TaskErr(
                    TaskExecutionError(
                        TaskExecutionErrorCode.ENGINE_FAILED,
                        _message_with_cleanup(engine_error.message, close_result),
                    )
                )
            case TaskOk(result):
                pass
        close_result = self._solver.close()
        with self._lock:
            self._closed = True
            self._state = _task_state(result.status)
        match close_result:
            case SolverErr(cleanup_error):
                return TaskErr(
                    TaskExecutionError(
                        TaskExecutionErrorCode.CLEANUP_FAILED,
                        cleanup_error.message,
                        result=result,
                    )
                )
            case SolverOk():
                return TaskOk(result)
        return TaskErr(
            TaskExecutionError(
                TaskExecutionErrorCode.CLEANUP_FAILED,
                "UniSolver returned an invalid cleanup result",
                result=result,
            )
        )

    def cancel(self) -> TaskResult[None, TaskExecutionError]:
        self._cancellation.cancel()
        match self._solver.cancel_active():
            case SolverErr(error):
                return TaskErr(
                    TaskExecutionError(
                        TaskExecutionErrorCode.ENGINE_FAILED,
                        error.message,
                    )
                )
            case SolverOk():
                return TaskOk(None)
        return TaskErr(
            TaskExecutionError(
                TaskExecutionErrorCode.ENGINE_FAILED,
                "UniSolver returned an invalid cancellation result",
            )
        )

    def close(self) -> TaskResult[None, TaskExecutionError]:
        with self._lock:
            if self._closed:
                return TaskOk(None)
        self._cancellation.cancel()
        match self._solver.close():
            case SolverErr(error):
                with self._lock:
                    self._closed = True
                return TaskErr(
                    TaskExecutionError(
                        TaskExecutionErrorCode.CLEANUP_FAILED,
                        error.message,
                    )
                )
            case SolverOk():
                with self._lock:
                    self._closed = True
                return TaskOk(None)
        return TaskErr(
            TaskExecutionError(
                TaskExecutionErrorCode.CLEANUP_FAILED,
                "UniSolver returned an invalid cleanup result",
            )
        )


def _message_with_cleanup(
    message: str,
    cleanup: SolverResult[None, SolverSessionError],
) -> str:
    match cleanup:
        case SolverErr(error):
            return f"{message}; UniSolver cleanup also failed: {error.message}"
        case SolverOk():
            return message
    return f"{message}; UniSolver cleanup returned an invalid result"


def _task_state(status: ExecutionStatus) -> TaskExecutionState:
    if status is ExecutionStatus.SUCCEEDED:
        return TaskExecutionState.SUCCEEDED
    if status is ExecutionStatus.CANCELLED:
        return TaskExecutionState.CANCELLED
    return TaskExecutionState.FAILED


__all__ = [
    "TaskExecution",
    "TaskExecutionError",
    "TaskExecutionErrorCode",
    "TaskExecutionState",
]
