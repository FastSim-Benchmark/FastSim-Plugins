"""Composition helper for public FastSim producer services."""

from __future__ import annotations

import math
from contextlib import suppress
from dataclasses import dataclass
from typing import cast

from fastsim.api import ScopedControlService, ScopedControlSession, ScopedControlTargetService
from fastsim.control import ChunkProgress, ChunkResult, ControlChunk, ControlContext
from fastsim.plugins import PluginRuntimeContext

from .chunks import ControlCandidate, ControlChunkBuilder
from .generation import GenerationFence, GenerationToken, GenerationUpdate
from .heartbeat import HeartbeatSupervisor
from .lifecycle import ProducerLifecycle, ProducerState
from .tickets import BoundedExecutionOwner, ExecutionHandle, ExecutionReplacement


@dataclass(frozen=True, slots=True)
class ProducerKernelOptions:
    session_open_timeout_s: float = 10.0
    operation_timeout_s: float = 5.0
    execution_timeout_s: float | None = None
    cleanup_timeout_s: float = 5.0
    heartbeat_interval_s: float | None = 0.5
    max_inflight: int = 1

    def __post_init__(self) -> None:
        for name in ("session_open_timeout_s", "operation_timeout_s", "cleanup_timeout_s"):
            object.__setattr__(self, name, _positive_seconds(getattr(self, name), name))
        if self.execution_timeout_s is not None:
            object.__setattr__(
                self,
                "execution_timeout_s",
                _positive_seconds(self.execution_timeout_s, "execution_timeout_s"),
            )
        if self.heartbeat_interval_s is not None:
            object.__setattr__(
                self,
                "heartbeat_interval_s",
                _positive_seconds(self.heartbeat_interval_s, "heartbeat_interval_s"),
            )
        if not isinstance(self.max_inflight, int) or isinstance(self.max_inflight, bool) or self.max_inflight <= 0:
            raise ValueError("max_inflight must be a positive integer")


class ProducerKernelCleanupError(RuntimeError):
    """One or more cleanup stages failed and may require a retry."""

    def __init__(self, failures: tuple[str, ...]) -> None:
        self.failures = failures
        super().__init__(f"producer kernel cleanup failed: {', '.join(failures)}")
        self.__cause__ = None
        self.__context__ = None


class ControlProducerKernel:
    """Own common resources while source-specific loops remain in the plugin."""

    __slots__ = (
        "_binding_instance",
        "_builder",
        "_control",
        "_executions",
        "_fence",
        "_heartbeat",
        "_lifecycle",
        "_options",
        "_session",
    )

    def __init__(self, *, binding_instance: str, options: ProducerKernelOptions | None = None) -> None:
        if not isinstance(binding_instance, str) or not binding_instance:
            raise ValueError("producer kernel requires a binding instance")
        self._binding_instance = binding_instance
        self._options = ProducerKernelOptions() if options is None else options
        if not isinstance(self._options, ProducerKernelOptions):
            raise TypeError("producer kernel options are invalid")
        self._lifecycle = ProducerLifecycle()
        self._fence = GenerationFence()
        self._executions = BoundedExecutionOwner(max_inflight=self._options.max_inflight)
        self._control: ScopedControlService | None = None
        self._builder: ControlChunkBuilder | None = None
        self._session: ScopedControlSession | None = None
        self._heartbeat: HeartbeatSupervisor | None = None

    @property
    def state(self) -> ProducerState:
        return self._lifecycle.snapshot.state

    @property
    def session(self) -> ScopedControlSession | None:
        return self._session

    @property
    def execution_handles(self) -> tuple[ExecutionHandle, ...]:
        return self._executions.handles

    def prepare(self, context: PluginRuntimeContext) -> None:
        self._lifecycle.require(ProducerState.CREATED)
        if not isinstance(context, PluginRuntimeContext):
            raise TypeError("producer kernel requires PluginRuntimeContext")
        if context.binding.instance != self._binding_instance:
            raise RuntimeError("producer kernel binding differs from runtime context")
        self._control = cast(ScopedControlService, context.services.require("control"))
        targets = cast(ScopedControlTargetService, context.services.require("control.targets"))
        self._builder = ControlChunkBuilder(targets)
        self._lifecycle.prepared()

    async def start(self) -> None:
        self._lifecycle.require(ProducerState.PREPARED)
        assert self._control is not None
        session = await self._control.open_session(self._options.session_open_timeout_s)
        if not isinstance(session, ScopedControlSession):
            raise TypeError("control service returned a non-canonical session")
        self._session = session
        try:
            interval = self._options.heartbeat_interval_s
            if interval is not None:
                heartbeat = HeartbeatSupervisor(
                    interval_s=interval,
                    operation_timeout_s=self._options.operation_timeout_s,
                )
                heartbeat.start(session, task_name=f"fastsim-heartbeat-{self._binding_instance}")
                self._heartbeat = heartbeat
        except BaseException:
            self._lifecycle.start_cleanup_pending()
            with suppress(Exception):
                await self.stop()
            raise
        self._lifecycle.started()

    async def observe(self) -> tuple[ControlContext, GenerationUpdate]:
        self._lifecycle.require(ProducerState.STARTED)
        self.raise_if_failed()
        session = self._required_session()
        context = await session.observe(self._options.operation_timeout_s)
        if not isinstance(context, ControlContext):
            raise TypeError("control session returned a non-canonical context")
        return context, self._fence.update(context)

    def build(self, candidate: ControlCandidate, *, generation_token: GenerationToken) -> ControlChunk:
        self._lifecycle.require(ProducerState.STARTED)
        self.raise_if_failed()
        self._fence.require_current(generation_token)
        if candidate.basis.observation_ref.observation_id != generation_token.observation_id:
            raise RuntimeError("candidate basis differs from the fenced observation")
        builder = self._builder
        if builder is None:
            raise RuntimeError("producer kernel has no target builder")
        return builder.build(candidate, session_id=self._required_session().session_id)

    async def submit(self, chunk: ControlChunk) -> ExecutionHandle:
        self._lifecycle.require(ProducerState.STARTED)
        self.raise_if_failed()
        return await self._executions.submit(
            self._required_session(),
            chunk,
            admission_timeout_s=self._options.operation_timeout_s,
        )

    async def replace(self, replaced: ExecutionHandle, chunk: ControlChunk) -> ExecutionReplacement:
        """Replace one owned same-resource execution through canonical Control."""

        self._lifecycle.require(ProducerState.STARTED)
        self.raise_if_failed()
        return await self._executions.replace(
            self._required_session(),
            replaced,
            chunk,
            timeout_s=self._options.operation_timeout_s,
        )

    def progress(self, handle: ExecutionHandle) -> ChunkProgress:
        """Read canonical progress for one execution owned by this Host."""

        self._lifecycle.require(ProducerState.STARTED)
        self.raise_if_failed()
        return self._executions.progress(handle)

    async def wait_for_applied_frames(
        self,
        handle: ExecutionHandle,
        minimum_applied_frames: int,
        *,
        timeout_s: float | None = None,
    ) -> ChunkProgress:
        """Wait for an execution threshold without scheduler polling."""

        self._lifecycle.require(ProducerState.STARTED)
        self.raise_if_failed()
        return await self._executions.wait_for_applied_frames(
            handle,
            minimum_applied_frames,
            timeout_s=timeout_s,
        )

    async def cancel(self, handle: ExecutionHandle) -> ChunkResult:
        """Cancel one owned execution while preserving the control session."""

        self._lifecycle.require(ProducerState.STARTED)
        self.raise_if_failed()
        return await self._executions.cancel(
            self._required_session(),
            handle,
            timeout_s=self._options.operation_timeout_s,
        )

    async def wait_terminal(self, handle: ExecutionHandle) -> ChunkResult:
        self._lifecycle.require(ProducerState.STARTED)
        return await self._executions.wait_terminal(handle, timeout_s=self._options.execution_timeout_s)

    def raise_if_failed(self) -> None:
        if self._heartbeat is not None:
            self._heartbeat.raise_if_failed()

    async def stop(self) -> None:
        if self.state is ProducerState.STOPPED:
            return
        if self.state not in {ProducerState.STARTED, ProducerState.STOPPING}:
            raise RuntimeError(f"producer cannot stop from {self.state.value}")
        self._lifecycle.stopping()
        session = self._required_session()
        failures: list[str] = []
        execution_failure: str | None = None
        if session.closed:
            self._executions.release_after_session_close(session)
        else:
            try:
                await self._executions.cancel_all(session, timeout_s=self._options.cleanup_timeout_s)
            except Exception as error:
                execution_failure = f"executions:{type(error).__name__}"
        heartbeat = self._heartbeat
        if heartbeat is not None:
            try:
                await heartbeat.stop(timeout_s=self._options.cleanup_timeout_s)
            except Exception as error:
                if heartbeat.task is not None:
                    failures.append(f"heartbeat:{type(error).__name__}")
            if heartbeat.task is None:
                self._heartbeat = None
        session_failure: str | None = None
        if not session.closed:
            try:
                await session.close(self._options.cleanup_timeout_s)
            except Exception as error:
                session_failure = f"session:{type(error).__name__}"
        if session.closed:
            self._executions.release_after_session_close(session)
        else:
            if execution_failure is not None:
                failures.append(execution_failure)
            if session_failure is not None:
                failures.append(session_failure)
            failures.append("session:not_closed")
        if session.closed and self._heartbeat is None:
            self._session = None
            self._fence.clear()
            self._lifecycle.stopped()
        if failures:
            raise ProducerKernelCleanupError(tuple(failures)) from None

    async def close(self) -> None:
        if self.state is ProducerState.CLOSED:
            return
        if self.state in {ProducerState.STARTED, ProducerState.STOPPING}:
            await self.stop()
        self._control = None
        self._builder = None
        self._session = None
        self._fence.clear()
        self._lifecycle.closed()

    def _required_session(self) -> ScopedControlSession:
        if self._session is None:
            raise RuntimeError("producer kernel session is unavailable")
        return self._session


def _positive_seconds(value: float, label: str) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise TypeError(f"{label} must be numeric")
    result = float(value)
    if not math.isfinite(result) or result <= 0.0:
        raise ValueError(f"{label} must be finite and positive")
    return result


__all__ = ("ControlProducerKernel", "ProducerKernelCleanupError", "ProducerKernelOptions")
