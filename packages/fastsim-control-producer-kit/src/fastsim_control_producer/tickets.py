"""Bounded admission and execution ownership for one producer session."""

from __future__ import annotations

import asyncio
import math
from contextlib import suppress
from dataclasses import dataclass

from fastsim.api import ScopedControlSession
from fastsim.control import (
    ActuatorResource,
    ChunkProgress,
    ChunkResult,
    ChunkTicket,
    ControlChunk,
    ControlSubmission,
    PreemptionPolicy,
)


@dataclass(frozen=True, slots=True)
class ExecutionHandle:
    chunk_id: str
    session_id: str
    resources: tuple[ActuatorResource, ...]


@dataclass(frozen=True, slots=True)
class ExecutionReplacement:
    """One admitted execution and the terminal execution it superseded."""

    replaced: ExecutionHandle
    replacement: ExecutionHandle
    replaced_result: ChunkResult

    def __post_init__(self) -> None:
        if not isinstance(self.replaced, ExecutionHandle):
            raise TypeError("execution replacement requires the replaced handle")
        if not isinstance(self.replacement, ExecutionHandle):
            raise TypeError("execution replacement requires the replacement handle")
        if not isinstance(self.replaced_result, ChunkResult):
            raise TypeError("execution replacement requires a canonical terminal result")
        if self.replaced.chunk_id == self.replacement.chunk_id:
            raise ValueError("execution replacement requires distinct chunk IDs")
        if self.replaced.session_id != self.replacement.session_id:
            raise ValueError("execution replacement handles must belong to one session")
        if self.replaced.resources != self.replacement.resources:
            raise ValueError("execution replacement handles must cover identical resources")
        _validate_result_identity(self.replaced, self.replaced_result)


@dataclass(slots=True)
class _ExecutionRecord:
    handle: ExecutionHandle
    run_id: str
    preemption: PreemptionPolicy
    submission: ControlSubmission | None = None
    replacement_chunk_id: str | None = None
    replaces_chunk_id: str | None = None
    cancel_pending: bool = False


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
        record = _ExecutionRecord(handle, chunk.run_id, chunk.execution.preemption)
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

    async def replace(
        self,
        session: ScopedControlSession,
        replaced: ExecutionHandle,
        chunk: ControlChunk,
        *,
        timeout_s: float,
    ) -> ExecutionReplacement:
        """Admit one same-resource successor and collect its predecessor.

        The successor is submitted through the same scoped session. FastSim Core,
        not this helper, performs the authority-boundary self-preemption. During
        that hand-off this owner permits one reserved successor per active root
        execution, so transient ticket ownership remains bounded by
        ``2 * max_inflight``.
        """

        if not isinstance(session, ScopedControlSession):
            raise TypeError("execution replacement requires ScopedControlSession")
        if not isinstance(replaced, ExecutionHandle):
            raise TypeError("execution replacement requires ExecutionHandle")
        if not isinstance(chunk, ControlChunk):
            raise TypeError("execution replacement requires ControlChunk")
        timeout = _positive_seconds(timeout_s, "replacement timeout")
        if chunk.session_id != session.session_id:
            raise RuntimeError("replacement chunk session differs from the scoped control session")
        self._require_bound_session(session)
        if self._cleanup_active:
            raise RuntimeError("producer cleanup is active")
        incumbent = self._by_chunk.get(replaced.chunk_id)
        if incumbent is None or incumbent.handle is not replaced:
            raise RuntimeError("replaced execution handle is not owned")
        if incumbent.replacement_chunk_id is not None:
            raise RuntimeError("replaced execution already has a pending replacement")
        if incumbent.replaces_chunk_id is not None:
            raise RuntimeError("a pending replacement cannot itself be replaced")
        if incumbent.cancel_pending:
            raise RuntimeError("replaced execution has a pending cancellation")
        if incumbent.submission is None:
            raise RuntimeError("replaced execution has not completed admission")
        if incumbent.preemption is not PreemptionPolicy.ALLOW:
            raise RuntimeError("replaced execution denies preemption")
        if chunk.execution.preemption is not PreemptionPolicy.ALLOW:
            raise RuntimeError("replacement execution must allow future preemption")
        if chunk.run_id != session.run_id or chunk.run_id != incumbent.run_id:
            raise RuntimeError("replacement chunk run differs from the owned execution")
        if chunk.chunk_id in self._by_chunk:
            raise RuntimeError("chunk ID is already owned")
        resources = tuple(chunk.resources)
        if resources != incumbent.handle.resources:
            raise RuntimeError("replacement chunk must cover the identical resources")
        if len(self._by_chunk) >= self._max_inflight * 2:
            raise RuntimeError("producer replacement bound is full")

        handle = ExecutionHandle(chunk.chunk_id, session.session_id, resources)
        successor = _ExecutionRecord(
            handle,
            chunk.run_id,
            chunk.execution.preemption,
            replaces_chunk_id=replaced.chunk_id,
        )
        incumbent.replacement_chunk_id = chunk.chunk_id
        # Both the successor reservation and its relationship are committed
        # before the first await. Concurrent callers can neither overbook the
        # transient slot nor form an unbounded replacement chain.
        self._by_chunk[chunk.chunk_id] = successor
        loop = asyncio.get_running_loop()
        deadline = loop.time() + timeout
        try:
            submission = await session.submit(chunk)
        except BaseException:
            with suppress(Exception):
                await self._cancel_and_confirm(session, successor, _remaining(deadline))
            raise
        if self._by_chunk.get(chunk.chunk_id) is not successor:
            raise RuntimeError("replacement ownership was reclaimed during submit")
        successor.submission = submission
        try:
            await submission.wait_admitted_async(_remaining(deadline))
        except BaseException:
            with suppress(Exception):
                await self._cancel_and_confirm(session, successor, _remaining(deadline))
            raise
        if self._by_chunk.get(chunk.chunk_id) is not successor:
            raise RuntimeError("replacement ownership was reclaimed during admission")
        if self._by_chunk.get(replaced.chunk_id) is not incumbent:
            raise RuntimeError("replaced execution ownership was reclaimed during admission")
        try:
            result = await incumbent.submission.wait_result_async(_remaining(deadline))
        except BaseException:
            # Both records remain visible and bounded. A caller may retry
            # cleanup, but it cannot accidentally submit an additional
            # successor while this relationship is unresolved.
            raise
        _validate_result_identity(replaced, result)
        self._release(incumbent)
        if self._by_chunk.get(chunk.chunk_id) is not successor:
            raise RuntimeError("replacement ownership was reclaimed while collecting its predecessor")
        return ExecutionReplacement(replaced, handle, result)

    def progress(self, handle: ExecutionHandle) -> ChunkProgress:
        """Read immutable canonical progress for one exactly owned execution."""

        if not isinstance(handle, ExecutionHandle):
            raise TypeError("execution progress requires ExecutionHandle")
        record = self._by_chunk.get(handle.chunk_id)
        if record is None or record.handle is not handle:
            raise RuntimeError("execution handle is not owned")
        submission = record.submission
        if submission is None:
            raise RuntimeError("execution submission is not yet available")
        progress = submission.execution.progress
        return _validate_progress_identity(handle, progress)

    async def wait_for_applied_frames(
        self,
        handle: ExecutionHandle,
        minimum_applied_frames: int,
        *,
        timeout_s: float | None,
    ) -> ChunkProgress:
        """Wait on Core's ticket event instead of polling execution progress."""

        if not isinstance(handle, ExecutionHandle):
            raise TypeError("execution progress wait requires ExecutionHandle")
        timeout = None if timeout_s is None else _positive_seconds(timeout_s, "progress wait timeout")
        record = self._by_chunk.get(handle.chunk_id)
        if record is None or record.handle is not handle:
            raise RuntimeError("execution handle is not owned")
        submission = record.submission
        if submission is None:
            raise RuntimeError("execution submission is not yet available")
        progress = await submission.execution.wait_for_applied_frames_async(
            minimum_applied_frames,
            timeout,
        )
        return _validate_progress_identity(handle, progress)

    async def cancel(
        self,
        session: ScopedControlSession,
        handle: ExecutionHandle,
        *,
        timeout_s: float,
    ) -> ChunkResult:
        """Cancel one owned execution without closing its producer session.

        Ownership is released only after canonical Control proves a terminal
        result.  A timeout or caller cancellation therefore keeps the record so
        the Host can retry or close the session conservatively.
        """

        if not isinstance(session, ScopedControlSession):
            raise TypeError("execution cancel requires ScopedControlSession")
        if not isinstance(handle, ExecutionHandle):
            raise TypeError("execution cancel requires ExecutionHandle")
        timeout = _positive_seconds(timeout_s, "execution cancel timeout")
        self._require_bound_session(session)
        if self._cleanup_active:
            raise RuntimeError("producer cleanup is active")
        record = self._by_chunk.get(handle.chunk_id)
        if record is None or record.handle is not handle:
            raise RuntimeError("execution handle is not owned")
        if record.replacement_chunk_id is not None or record.replaces_chunk_id is not None:
            raise RuntimeError("execution cancellation conflicts with a pending replacement")
        if record.submission is None:
            raise RuntimeError("execution submission is not yet available")
        if record.cancel_pending:
            raise RuntimeError("execution cancellation is already pending")
        record.cancel_pending = True
        try:
            return await self._cancel_and_confirm(session, record, timeout)
        except BaseException:
            if self._by_chunk.get(handle.chunk_id) is record:
                record.cancel_pending = False
            raise

    async def wait_terminal(self, handle: ExecutionHandle, *, timeout_s: float | None) -> ChunkResult:
        if not isinstance(handle, ExecutionHandle):
            raise TypeError("wait_terminal requires ExecutionHandle")
        timeout = None if timeout_s is None else _positive_seconds(timeout_s, "execution timeout")
        record = self._by_chunk.get(handle.chunk_id)
        if record is None or record.handle is not handle:
            raise RuntimeError("execution handle is not owned")
        if record.replacement_chunk_id is not None or record.replaces_chunk_id is not None:
            raise RuntimeError("execution terminal result belongs to a pending replacement")
        if record.cancel_pending:
            raise RuntimeError("execution cancellation is pending")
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
            cancel_ticket = await session.cancel(handle.chunk_id, _remaining(deadline))
            await cancel_ticket.async_result(_remaining(deadline))
        except Exception:
            # A rejected or concurrently completed chunk may make cancellation
            # fail even though its execution ticket is already terminal. The
            # terminal result, not the cancel outcome, decides ownership.
            pass
        submission = record.submission
        if submission is None:
            query_ticket = await session.query(handle.chunk_id, _remaining(deadline))
            if not isinstance(query_ticket, ChunkTicket):
                raise TypeError("execution query returned a non-canonical ticket")
            result = await query_ticket.async_result(_remaining(deadline))
        else:
            result = await submission.wait_result_async(_remaining(deadline))
        _validate_result_identity(handle, result)
        self._release(record)
        return result

    def _release(self, record: _ExecutionRecord) -> None:
        chunk_id = record.handle.chunk_id
        if self._by_chunk.get(chunk_id) is not record:
            return
        self._by_chunk.pop(chunk_id, None)
        if record.replacement_chunk_id is not None:
            successor = self._by_chunk.get(record.replacement_chunk_id)
            if successor is not None and successor.replaces_chunk_id == chunk_id:
                successor.replaces_chunk_id = None
        if record.replaces_chunk_id is not None:
            incumbent = self._by_chunk.get(record.replaces_chunk_id)
            if incumbent is not None and incumbent.replacement_chunk_id == chunk_id:
                incumbent.replacement_chunk_id = None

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


def _validate_progress_identity(handle: ExecutionHandle, progress: object) -> ChunkProgress:
    if not isinstance(progress, ChunkProgress):
        raise TypeError("execution progress read returned non-canonical progress")
    if progress.chunk_id != handle.chunk_id:
        raise RuntimeError("execution progress chunk identity mismatch")
    if progress.session_id != handle.session_id:
        raise RuntimeError("execution progress session identity mismatch")
    return progress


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


__all__ = ("BoundedExecutionOwner", "ExecutionHandle", "ExecutionReplacement", "ProducerCleanupError")
