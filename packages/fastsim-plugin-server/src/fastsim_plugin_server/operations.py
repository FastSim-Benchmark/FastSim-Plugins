"""Bounded asynchronous operation registry for HTTP v1."""

from __future__ import annotations

import asyncio
import hashlib
import json
import time
import uuid
from collections.abc import Awaitable, Callable
from contextlib import suppress
from dataclasses import dataclass
from enum import StrEnum
from typing import Any

from fastsim.api import ApplicationControlError


class OperationState(StrEnum):
    QUEUED = "queued"
    RUNNING = "running"
    CANCELLATION_REQUESTED = "cancellation_requested"
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELLED = "cancelled"

    @property
    def terminal(self) -> bool:
        return self in {self.SUCCEEDED, self.FAILED, self.CANCELLED}


class RegistryError(RuntimeError):
    code = "operation_registry_error"


class RegistryClosedError(RegistryError):
    code = "server_shutting_down"


class RegistryFullError(RegistryError):
    code = "operation_capacity_exhausted"


class OperationNotFoundError(RegistryError):
    code = "operation_not_found"


class OperationNotCancellableError(RegistryError):
    code = "operation_not_cancellable"


class IdempotencyConflictError(RegistryError):
    code = "idempotency_conflict"


CancelCallback = Callable[[], Awaitable[object]]
StatusCallback = Callable[[], Awaitable[dict[str, object]]]
Runner = Callable[["OperationContext"], Awaitable[dict[str, object] | None]]


@dataclass(slots=True)
class _Entry:
    operation_id: str
    kind: str
    created_at: float
    created_monotonic: float
    state: OperationState = OperationState.QUEUED
    started_at: float | None = None
    finished_at: float | None = None
    finished_monotonic: float | None = None
    error_code: str | None = None
    result: dict[str, object] | None = None
    cancel_requested: bool = False
    cancel_succeeded: bool | None = None
    cancel_callback: CancelCallback | None = None
    status_callback: StatusCallback | None = None
    task: asyncio.Task[None] | None = None
    cancellable: bool = True
    cancel_timeout_s: float = 10.0
    defer_cancel_until_attached: bool = False
    terminal_cancelled: bool = False
    idempotency_key: str | None = None
    fingerprint: str | None = None


class OperationContext:
    """Lets a submitted operation install its domain cancellation callback."""

    __slots__ = ("_entry",)

    def __init__(self, entry: _Entry) -> None:
        self._entry = entry

    @property
    def cancellation_requested(self) -> bool:
        return self._entry.cancel_requested

    @property
    def cancellation_succeeded(self) -> bool:
        return self._entry.cancel_succeeded is True

    async def attach_cancel(self, callback: CancelCallback) -> None:
        self._entry.cancel_callback = callback
        if self._entry.cancel_requested:
            await _invoke_cancel_callback(self._entry, callback)

    def attach_status(self, callback: StatusCallback) -> None:
        self._entry.status_callback = callback

    def mark_cancelled(self) -> None:
        """Record a domain-terminal cancellation, not merely a request race."""

        self._entry.terminal_cancelled = True


class OperationRegistry:
    """Owns bounded tasks, idempotency records, and explicit cancellation."""

    def __init__(self, *, capacity: int, terminal_ttl_s: float, cancel_timeout_s: float) -> None:
        self._capacity = capacity
        self._terminal_ttl_s = terminal_ttl_s
        self._cancel_timeout_s = cancel_timeout_s
        self._entries: dict[str, _Entry] = {}
        self._idempotency: dict[str, str] = {}
        self._closed = False
        self._lock = asyncio.Lock()

    async def submit(
        self,
        *,
        kind: str,
        runner: Runner,
        idempotency_key: str | None = None,
        fingerprint: str | None = None,
        cancellable: bool = True,
        defer_cancel_until_attached: bool = False,
    ) -> tuple[dict[str, object], bool]:
        async with self._lock:
            self._purge_expired_locked()
            if self._closed:
                raise RegistryClosedError("the operation registry is closed")
            if idempotency_key is not None:
                existing_id = self._idempotency.get(idempotency_key)
                if existing_id is not None:
                    existing = self._entries.get(existing_id)
                    if existing is not None:
                        if existing.fingerprint != fingerprint:
                            raise IdempotencyConflictError("the idempotency key was already used for another request")
                        return self._view_locked(existing), True
                    self._idempotency.pop(idempotency_key, None)
            self._evict_terminal_for_capacity_locked()
            if len(self._entries) >= self._capacity:
                raise RegistryFullError("the bounded operation registry is full")

            now_epoch = time.time()
            entry = _Entry(
                operation_id=str(uuid.uuid4()),
                kind=kind,
                created_at=now_epoch,
                created_monotonic=time.monotonic(),
                cancellable=cancellable,
                cancel_timeout_s=self._cancel_timeout_s,
                defer_cancel_until_attached=defer_cancel_until_attached,
                idempotency_key=idempotency_key,
                fingerprint=fingerprint,
            )
            self._entries[entry.operation_id] = entry
            if idempotency_key is not None:
                self._idempotency[idempotency_key] = entry.operation_id
            entry.task = asyncio.create_task(
                self._run(entry, runner),
                name=f"fastsim-http:{kind}:{entry.operation_id}",
            )
            return self._view_locked(entry), False

    async def get(self, operation_id: str) -> dict[str, object]:
        callback: StatusCallback | None = None
        async with self._lock:
            self._purge_expired_locked()
            entry = self._entries.get(operation_id)
            if entry is None:
                raise OperationNotFoundError(operation_id)
            view = self._view_locked(entry)
            if not entry.state.terminal:
                callback = entry.status_callback
        if callback is not None:
            status: dict[str, object] | None = None
            try:
                candidate = await _bounded_callback(callback, self._cancel_timeout_s)
            except Exception:
                pass
            else:
                if type(candidate) is dict:
                    status = candidate
            # The callback runs outside the registry lock and may unblock the
            # outer runner.  Snapshot the entry again so one response cannot
            # combine an old outer ``running`` state with a fresh terminal
            # application status.
            async with self._lock:
                self._purge_expired_locked()
                current = self._entries.get(operation_id)
                if current is None:
                    raise OperationNotFoundError(operation_id)
                view = self._view_locked(current)
            if status is not None:
                outer_terminal = OperationState(str(view["state"])).terminal
                inner_terminal = _application_status_terminal(status)
                if outer_terminal == inner_terminal:
                    view["application_status"] = status
        return view

    async def replay_idempotent(
        self,
        *,
        idempotency_key: str,
        fingerprint: str,
    ) -> dict[str, object] | None:
        """Return an existing exact replay without admitting new work."""

        async with self._lock:
            self._purge_expired_locked()
            operation_id = self._idempotency.get(idempotency_key)
            if operation_id is None:
                return None
            entry = self._entries.get(operation_id)
            if entry is None:
                self._idempotency.pop(idempotency_key, None)
                return None
            if entry.fingerprint != fingerprint:
                raise IdempotencyConflictError("the idempotency key was already used for another request")
            return self._view_locked(entry)

    async def cancel(self, operation_id: str) -> dict[str, object]:
        callback: CancelCallback | None = None
        task: asyncio.Task[None] | None = None
        async with self._lock:
            self._purge_expired_locked()
            entry = self._entries.get(operation_id)
            if entry is None:
                raise OperationNotFoundError(operation_id)
            if entry.state.terminal:
                return self._view_locked(entry)
            if not entry.cancellable:
                raise OperationNotCancellableError(operation_id)
            entry.cancel_requested = True
            entry.state = OperationState.CANCELLATION_REQUESTED
            callback = entry.cancel_callback
            if callback is None and not entry.defer_cancel_until_attached:
                task = entry.task
            view = self._view_locked(entry)

        if callback is not None:
            with suppress(Exception):
                await _invoke_cancel_callback(entry, callback)
        elif task is not None:
            task.cancel()
            entry.cancel_succeeded = True
        async with self._lock:
            current = self._entries.get(operation_id)
            return view if current is None else self._view_locked(current)

    async def cancel_kind(self, prefix: str, *, timeout_s: float) -> None:
        """Boundedly request cancellation for all active operations of one kind."""

        async with self._lock:
            operation_ids = tuple(
                entry.operation_id
                for entry in self._entries.values()
                if entry.kind.startswith(prefix) and entry.cancellable and not entry.state.terminal
            )
        if not operation_ids:
            return
        tasks = tuple(asyncio.create_task(self.cancel(operation_id)) for operation_id in operation_ids)
        await _bounded_tasks(tasks, timeout_s)

    async def shutdown(self, *, timeout_s: float) -> None:
        callback_entries: list[tuple[_Entry, CancelCallback]] = []
        tasks: list[asyncio.Task[None]] = []
        deadline = time.monotonic() + timeout_s
        async with self._lock:
            self._closed = True
            for entry in self._entries.values():
                if entry.state.terminal:
                    continue
                if entry.cancellable:
                    entry.cancel_requested = True
                    entry.state = OperationState.CANCELLATION_REQUESTED
                    if entry.cancel_callback is not None:
                        callback_entries.append((entry, entry.cancel_callback))
                if entry.task is not None:
                    tasks.append(entry.task)

        if callback_entries:
            remaining = max(1.0e-9, deadline - time.monotonic())
            callback_tasks = tuple(
                asyncio.create_task(self._ignore_cancel_failure(entry, callback))
                for entry, callback in callback_entries
            )
            await _bounded_tasks(callback_tasks, remaining)
        if tasks:
            remaining = max(0.0, deadline - time.monotonic())
            await _bounded_tasks(tuple(tasks), remaining)

    async def _run(self, entry: _Entry, runner: Runner) -> None:
        if not entry.cancel_requested:
            entry.state = OperationState.RUNNING
        entry.started_at = time.time()
        context = OperationContext(entry)
        try:
            entry.result = await runner(context)
        except asyncio.CancelledError:
            entry.state = OperationState.CANCELLED
            raise
        except Exception as exc:
            entry.error_code = _safe_error_code(exc)
            entry.state = OperationState.CANCELLED if entry.terminal_cancelled else OperationState.FAILED
        else:
            entry.state = OperationState.CANCELLED if entry.terminal_cancelled else OperationState.SUCCEEDED
        finally:
            entry.finished_at = time.time()
            entry.finished_monotonic = time.monotonic()

    async def _ignore_cancel_failure(self, entry: _Entry, callback: CancelCallback) -> None:
        try:
            await _invoke_cancel_callback(entry, callback)
        except Exception:
            return

    def _purge_expired_locked(self) -> None:
        now = time.monotonic()
        expired = [
            operation_id
            for operation_id, entry in self._entries.items()
            if entry.finished_monotonic is not None and now - entry.finished_monotonic >= self._terminal_ttl_s
        ]
        for operation_id in expired:
            self._remove_locked(operation_id)

    def _evict_terminal_for_capacity_locked(self) -> None:
        if len(self._entries) < self._capacity:
            return
        terminal = sorted(
            (entry for entry in self._entries.values() if entry.state.terminal),
            key=lambda entry: (
                entry.finished_monotonic if entry.finished_monotonic is not None else entry.created_monotonic,
                entry.operation_id,
            ),
        )
        for entry in terminal:
            self._remove_locked(entry.operation_id)
            if len(self._entries) < self._capacity:
                return

    def _remove_locked(self, operation_id: str) -> None:
        entry = self._entries.pop(operation_id)
        if entry.idempotency_key is not None:
            self._idempotency.pop(entry.idempotency_key, None)

    @staticmethod
    def _view_locked(entry: _Entry) -> dict[str, object]:
        view: dict[str, object] = {
            "operation_id": entry.operation_id,
            "kind": entry.kind,
            "state": entry.state.value,
            "created_at": entry.created_at,
            "cancellable": entry.cancellable,
            "cancel_requested": entry.cancel_requested,
        }
        if entry.cancel_succeeded is not None:
            view["cancel_succeeded"] = entry.cancel_succeeded
        if entry.started_at is not None:
            view["started_at"] = entry.started_at
        if entry.finished_at is not None:
            view["finished_at"] = entry.finished_at
        if entry.error_code is not None:
            view["error_code"] = entry.error_code
        if entry.state.terminal and entry.result is not None:
            view["result"] = dict(entry.result)
        return view


def request_fingerprint(route: str, body: object) -> str:
    """Fingerprint a route and recursively canonical JSON request body."""

    value = json.loads(body) if type(body) is str else body
    canonical_body = json.dumps(
        value,
        ensure_ascii=False,
        allow_nan=False,
        sort_keys=True,
        separators=(",", ":"),
    )
    digest = hashlib.sha256()
    digest.update(route.encode("utf-8"))
    digest.update(b"\0")
    digest.update(canonical_body.encode("utf-8"))
    return digest.hexdigest()


def _application_status_terminal(status: dict[str, object]) -> bool:
    if status.get("done") is True:
        return True
    raw = status.get("status", status.get("value"))
    return type(raw) is str and raw.lower() in {
        "cancelled",
        "canceled",
        "complete",
        "completed",
        "failed",
        "succeeded",
    }


async def _invoke_cancel_callback(entry: _Entry, callback: CancelCallback) -> None:
    result = await _bounded_callback(callback, entry.cancel_timeout_s)
    entry.cancel_succeeded = result if type(result) is bool else None


async def _bounded_callback(callback: Callable[[], Awaitable[object]], timeout_s: float) -> object:
    task: asyncio.Future[object] = asyncio.ensure_future(callback())
    done, pending = await asyncio.wait((task,), timeout=timeout_s)
    if pending:
        task.cancel()
        task.add_done_callback(_consume_task)
        raise TimeoutError("operation callback exceeded its bounded deadline")
    return task.result()


async def _bounded_tasks(tasks: tuple[asyncio.Task[Any], ...], timeout_s: float) -> None:
    if not tasks:
        return
    done, pending = await asyncio.wait(tasks, timeout=max(0.0, timeout_s))
    for task in done:
        _consume_task(task)
    for task in pending:
        task.cancel()
        task.add_done_callback(_consume_task)


def _consume_task(task: asyncio.Future[Any]) -> None:
    with suppress(BaseException):
        task.result()


def _safe_error_code(exc: Exception) -> str:
    if type(exc) is TimeoutError:
        return "operation_timeout"
    if type(exc) is ApplicationControlError:
        explicit_value = getattr(exc, "code", None)
        explicit = explicit_value.lower() if type(explicit_value) is str else ""
        if explicit and explicit.replace("_", "").isalnum() and len(explicit) <= 64:
            return f"application_{explicit}"
    return "operation_failed"


__all__ = (
    "IdempotencyConflictError",
    "OperationContext",
    "OperationNotCancellableError",
    "OperationNotFoundError",
    "OperationRegistry",
    "OperationState",
    "RegistryClosedError",
    "RegistryError",
    "RegistryFullError",
    "request_fingerprint",
)
