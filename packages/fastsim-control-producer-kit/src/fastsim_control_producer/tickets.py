"""Bounded admission and execution ownership for one producer session."""

from __future__ import annotations

import asyncio
import math
from contextlib import suppress
from dataclasses import dataclass

from fastsim.api import ScopedControlSession
from fastsim.control import ActuatorResource, ChunkResult, ChunkTicket, ControlChunk, ControlSubmission


@dataclass(frozen=True, slots=True)
class ExecutionHandle:
    chunk_id: str
    session_id: str
    resources: tuple[ActuatorResource, ...]


@dataclass(slots=True)
class _ExecutionRecord:
    handle: ExecutionHandle
    submission: ControlSubmission | None = None


class ProducerCleanupError(RuntimeError):
    """Cleanup could not prove that every owned execution is terminal."""

    def __init__(self, chunk_ids: tuple[str, ...]) -> None:
        self.chunk_ids = chunk_ids
        joined = ", ".join(chunk_ids)
        super().__init__(f"producer cleanup retained non-terminal executions: {joined}")
        self.__cause__ = None
        self.__context__ = None


class BoundedExecutionOwner:
    """Enforce bounded tickets and at most one execution per resource."""

    __slots__ = ("_by_chunk", "_cleanup_active", "_max_inflight", "_session", "_session_id")

    def __init__(self, *, max_inflight: int = 1) -> None:
        if not isinstance(max_inflight, int) or isinstance(max_inflight, bool) or max_inflight <= 0:
            raise ValueError("max_inflight must be a positive integer")
        self._max_inflight = max_inflight
        self._by_chunk: dict[str, _ExecutionRecord] = {}
        self._cleanup_active = False
        self._session: ScopedControlSession | None = None
        self._session_id: str | None = None

    @property
    def handles(self) -> tuple[ExecutionHandle, ...]:
        return tuple(self._by_chunk[key].handle for key in sorted(self._by_chunk))

    async def submit(
        self,
        session: ScopedControlSession,
        chunk: ControlChunk,
        *,
        admission_timeout_s: float,
    ) -> ExecutionHandle:
        if not isinstance(session, ScopedControlSession):
            raise TypeError("execution owner requires ScopedControlSession")
        if not isinstance(chunk, ControlChunk):
            raise TypeError("execution owner requires ControlChunk")
        timeout = _positive_seconds(admission_timeout_s, "admission timeout")
        if chunk.session_id != session.session_id:
            raise RuntimeError("chunk session differs from the scoped control session")
        self._bind_or_require_session(session)
        if self._cleanup_active:
            raise RuntimeError("producer cleanup is active")
        if chunk.chunk_id in self._by_chunk:
            raise RuntimeError("chunk ID is already owned")
        if len(self._by_chunk) >= self._max_inflight:
            raise RuntimeError("producer execution bound is full")
        resources = tuple(chunk.resources)
        active_resources = {resource for record in self._by_chunk.values() for resource in record.handle.resources}
        if any(resource in active_resources for resource in resources):
            raise RuntimeError("producer already owns an execution for this resource")
        handle = ExecutionHandle(chunk.chunk_id, session.session_id, resources)
        record = _ExecutionRecord(handle)
        # This reservation happens before the first await. Concurrent submit
        # calls therefore observe the chunk ID, bound and resource ownership.
        self._by_chunk[chunk.chunk_id] = record
        try:
            submission = await session.submit(chunk)
        except BaseException:
            with suppress(Exception):
                await self._cancel_and_confirm(session, record, timeout)
            raise
        current = self._by_chunk.get(chunk.chunk_id)
        if current is not record:
            raise RuntimeError("submission ownership was reclaimed during submit")
        record.submission = submission
        try:
            await submission.wait_admitted_async(timeout)
        except BaseException:
            with suppress(Exception):
                await self._cancel_and_confirm(session, record, timeout)
            raise
        if self._by_chunk.get(chunk.chunk_id) is not record:
            raise RuntimeError("submission ownership was reclaimed during admission")
        return handle

    async def wait_terminal(self, handle: ExecutionHandle, *, timeout_s: float) -> ChunkResult:
        if not isinstance(handle, ExecutionHandle):
            raise TypeError("wait_terminal requires ExecutionHandle")
        timeout = _positive_seconds(timeout_s, "execution timeout")
        record = self._by_chunk.get(handle.chunk_id)
        if record is None or record.handle is not handle:
            raise RuntimeError("execution handle is not owned")
        if record.submission is None:
            raise RuntimeError("execution submission is not yet available")
        result = await record.submission.wait_result_async(timeout)
        _validate_result_identity(handle, result)
        self._release(record)
        return result

    async def cancel_all(self, session: ScopedControlSession, *, timeout_s: float) -> None:
        if not isinstance(session, ScopedControlSession):
            raise TypeError("cancel_all requires ScopedControlSession")
        self._require_bound_session(session)
        timeout = _positive_seconds(timeout_s, "cancel timeout")
        if self._cleanup_active:
            raise RuntimeError("producer cleanup is already active")
        self._cleanup_active = True
        loop = asyncio.get_running_loop()
        deadline = loop.time() + timeout
        records = tuple(self._by_chunk.values())
        try:
            for record in records:
                try:
                    await self._cancel_and_confirm(session, record, _remaining(deadline))
                except Exception:
                    continue
        finally:
            self._cleanup_active = False
        unresolved = tuple(sorted(self._by_chunk))
        if unresolved:
            raise ProducerCleanupError(unresolved) from None

    def release_after_session_close(self, session: ScopedControlSession) -> None:
        """Forget residual handles only after the scoped session confirms close."""

        if not isinstance(session, ScopedControlSession):
            raise TypeError("session-close release requires ScopedControlSession")
        self._require_bound_session(session)
        if not session.closed:
            raise RuntimeError("cannot release execution ownership before session close")
        self._by_chunk.clear()

    async def _cancel_and_confirm(
        self,
        session: ScopedControlSession,
        record: _ExecutionRecord,
        timeout_s: float,
    ) -> ChunkResult:
        handle = record.handle
        loop = asyncio.get_running_loop()
        deadline = loop.time() + _positive_seconds(timeout_s, "cancel confirmation timeout")
        try:
            ticket = await session.cancel(handle.chunk_id, _remaining(deadline))
            await ticket.async_result(_remaining(deadline))
        except Exception:
            # A rejected or concurrently completed chunk may make cancellation
            # fail even though its execution ticket is already terminal. The
            # terminal result, not the cancel outcome, decides ownership.
            pass
        submission = record.submission
        if submission is None:
            ticket = await session.query(handle.chunk_id, _remaining(deadline))
            if not isinstance(ticket, ChunkTicket):
                raise TypeError("execution query returned a non-canonical ticket")
            result = await ticket.async_result(_remaining(deadline))
        else:
            result = await submission.wait_result_async(_remaining(deadline))
        _validate_result_identity(handle, result)
        self._release(record)
        return result

    def _release(self, record: _ExecutionRecord) -> None:
        if self._by_chunk.get(record.handle.chunk_id) is record:
            self._by_chunk.pop(record.handle.chunk_id, None)

    def _bind_or_require_session(self, session: ScopedControlSession) -> None:
        if self._session is None:
            self._session = session
            self._session_id = session.session_id
            return
        self._require_bound_session(session)

    def _require_bound_session(self, session: ScopedControlSession) -> None:
        if self._session is None:
            if self._by_chunk:
                raise RuntimeError("execution owner has records without a scoped session")
            return
        if session is not self._session or session.session_id != self._session_id:
            raise RuntimeError("execution owner belongs to a different scoped control session")


def _validate_result_identity(handle: ExecutionHandle, result: object) -> ChunkResult:
    if not isinstance(result, ChunkResult):
        raise TypeError("execution terminal wait returned a non-canonical result")
    if result.chunk_id != handle.chunk_id:
        raise RuntimeError("execution terminal result chunk identity mismatch")
    if result.session_id != handle.session_id:
        raise RuntimeError("execution terminal result session identity mismatch")
    return result


def _positive_seconds(value: float, label: str) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise TypeError(f"{label} must be numeric")
    result = float(value)
    if not math.isfinite(result) or result <= 0.0:
        raise ValueError(f"{label} must be finite and positive")
    return result


def _remaining(deadline: float) -> float:
    remaining = deadline - asyncio.get_running_loop().time()
    if remaining <= 0.0:
        raise TimeoutError("producer cleanup deadline expired")
    return remaining


__all__ = ("BoundedExecutionOwner", "ExecutionHandle", "ProducerCleanupError")
