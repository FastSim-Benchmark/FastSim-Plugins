"""Independent heartbeat supervision for a scoped control session."""

from __future__ import annotations

import asyncio
import math

from fastsim.api import ScopedControlSession
from fastsim.control import ControlGenerationError


class HeartbeatSupervisor:
    """Own one bounded heartbeat task and surface unexpected termination."""

    __slots__ = ("_failure", "_interval_s", "_operation_timeout_s", "_session", "_started", "_stop", "_task")

    def __init__(self, *, interval_s: float, operation_timeout_s: float) -> None:
        self._interval_s = _positive_seconds(interval_s, "heartbeat interval")
        self._operation_timeout_s = _positive_seconds(operation_timeout_s, "heartbeat operation timeout")
        self._failure: BaseException | None = None
        self._session: ScopedControlSession | None = None
        self._started = False
        self._stop = asyncio.Event()
        self._task: asyncio.Task[None] | None = None

    @property
    def running(self) -> bool:
        return self._task is not None and not self._task.done()

    @property
    def task(self) -> asyncio.Task[None] | None:
        return self._task

    @property
    def failure(self) -> BaseException | None:
        self._capture_terminal_failure()
        return self._failure

    def start(self, session: ScopedControlSession, *, task_name: str) -> None:
        if not isinstance(session, ScopedControlSession):
            raise TypeError("heartbeat supervisor requires ScopedControlSession")
        if self._started:
            raise RuntimeError("heartbeat supervisor may start only once")
        if not isinstance(task_name, str) or not task_name:
            raise ValueError("heartbeat task name must be non-empty")
        self._session = session
        coroutine = self._run()
        try:
            self._task = asyncio.create_task(coroutine, name=task_name)
        except BaseException:
            coroutine.close()
            self._session = None
            raise
        self._started = True

    def raise_if_failed(self) -> None:
        self._capture_terminal_failure()
        if self._failure is not None:
            raise self._failure

    async def stop(self, *, timeout_s: float) -> None:
        timeout = _positive_seconds(timeout_s, "heartbeat stop timeout")
        self._capture_terminal_failure()
        self._stop.set()
        task = self._task
        if task is None:
            return
        if task.done():
            self._capture_terminal_failure()
            self._task = None
            self._session = None
            return
        task.cancel()
        # Waiting through asyncio.wait keeps cancellation of this stop caller
        # distinct from cancellation requested for the owned heartbeat task.
        # If the caller is cancelled, ownership remains intact for a retry.
        done, _ = await asyncio.wait((task,), timeout=timeout)
        if task not in done:
            raise TimeoutError("heartbeat task did not terminate within the stop timeout")
        self._capture_terminal_failure()
        self._task = None
        self._session = None

    def _capture_terminal_failure(self) -> None:
        task = self._task
        if task is None or not task.done():
            return
        if task.cancelled():
            if self._failure is None and not self._stop.is_set():
                self._failure = RuntimeError("heartbeat supervisor was cancelled unexpectedly")
            return
        error = task.exception()
        if self._failure is not None:
            return
        if error is not None:
            self._failure = error
        elif not self._stop.is_set():
            self._failure = RuntimeError("heartbeat supervisor exited unexpectedly")

    async def _run(self) -> None:
        session = self._session
        assert session is not None
        loop = asyncio.get_running_loop()
        next_due = loop.time()
        while not self._stop.is_set():
            try:
                ticket = await session.heartbeat(self._operation_timeout_s)
                await ticket.async_result(self._operation_timeout_s)
            except ControlGenerationError:
                # Runtime rejected this old-generation heartbeat; it renewed
                # no liveness. Try a fresh one on the normal cadence, without
                # catching up missed intervals after a slow reset barrier.
                next_due = max(next_due, loop.time())
            next_due += self._interval_s
            await asyncio.sleep(max(0.0, next_due - loop.time()))


def _positive_seconds(value: float, label: str) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise TypeError(f"{label} must be numeric")
    result = float(value)
    if not math.isfinite(result) or result <= 0.0:
        raise ValueError(f"{label} must be finite and positive")
    return result


__all__ = ("HeartbeatSupervisor",)
