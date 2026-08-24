"""Single-Task worker-thread container for a synchronous engine."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from threading import Lock, Thread

from fastsim_plugin_mission.task.result import Err, Ok, Result
from fastsim_plugin_mission.task.runtime.cancellation import CancellationToken
from fastsim_plugin_mission.task.runtime.engine import TaskExecutionEngine
from fastsim_plugin_mission.task.runtime.results import ExecutionStatus, TaskExecutionResult


class HostState(StrEnum):
    CREATED = "created"
    RUNNING = "running"
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELLED = "cancelled"


@dataclass(frozen=True, slots=True)
class HostError:
    """A typed host lifecycle failure."""

    code: str
    message: str


class TaskExecutionHost:
    """Own exactly one worker thread and one TaskExecutionEngine run."""

    def __init__(
        self,
        engine: TaskExecutionEngine,
        *,
        thread_name: str | None = None,
    ) -> None:
        self.engine = engine
        self.cancellation = CancellationToken()
        self.state = HostState.CREATED
        self._result: TaskExecutionResult | None = None
        self._worker_error: HostError | None = None
        self._lock = Lock()
        self._thread = Thread(
            target=self._worker,
            name=thread_name or f"task-execution-{engine.task.name}",
            daemon=False,
        )

    def start(self) -> Result[TaskExecutionHost, HostError]:
        with self._lock:
            if self.state is not HostState.CREATED:
                return Err(
                    HostError(
                        code="HOST_ALREADY_STARTED",
                        message="TaskExecutionHost can be started only once",
                    )
                )
            self.state = HostState.RUNNING
            self._thread.start()
        return Ok(self)

    def cancel(self) -> None:
        self.cancellation.cancel()

    @property
    def is_alive(self) -> bool:
        return self._thread.is_alive()

    def wait(self, timeout: float | None = None) -> Result[TaskExecutionResult, HostError]:
        if self.state is HostState.CREATED:
            return Err(
                HostError(
                    code="HOST_NOT_STARTED",
                    message="TaskExecutionHost has not been started",
                )
            )
        self._thread.join(timeout)
        if self._thread.is_alive():
            return Err(
                HostError(
                    code="HOST_WAIT_TIMEOUT",
                    message="TaskExecutionHost is still running",
                )
            )
        if self._result is None:
            if self._worker_error is not None:
                return Err(self._worker_error)
            return Err(
                HostError(
                    code="HOST_RESULT_MISSING",
                    message="Task execution worker completed without a result",
                )
            )
        return Ok(self._result)

    def _worker(self) -> None:
        engine_result = self.engine.run(self.cancellation)
        match engine_result:
            case Err(error):
                self._worker_error = HostError(
                    code=error.code,
                    message=error.message,
                )
                final_state = HostState.FAILED
            case Ok(result):
                self._result = result
                if result.status is ExecutionStatus.SUCCEEDED:
                    final_state = HostState.SUCCEEDED
                elif result.status is ExecutionStatus.CANCELLED:
                    final_state = HostState.CANCELLED
                else:
                    final_state = HostState.FAILED
        with self._lock:
            self.state = final_state
