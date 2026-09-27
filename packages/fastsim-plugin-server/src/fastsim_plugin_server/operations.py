"""Bounded asynchronous operation registry for HTTP v1."""

from __future__ import annotations

import asyncio
import hashlib
import json
import re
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


class OperationDrainTimeoutError(RegistryError):
    code = "operation_drain_timeout"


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
    cancel_task: asyncio.Task[object] | None = None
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
            await asyncio.shield(_ensure_cancel_task(self._entry, callback))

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
        self._aux_tasks: set[asyncio.Task[Any]] = set()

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
                status_task = self._track_aux(
                    asyncio.create_task(
                        _bounded_callback(callback, self._cancel_timeout_s),
                        name=f"fastsim-http:status:{operation_id}",
                    )
                )
                candidate = await asyncio.shield(status_task)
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

    async def list_operations(
        self,
        *,
        offset: int,
        limit: int,
        state: OperationState | None = None,
        kind: str | None = None,
    ) -> dict[str, object]:
        """Return one deterministic bounded page of retained operation records."""

        if type(offset) is not int or not 0 <= offset <= 100_000:
            raise ValueError("operation offset must be between 0 and 100000")
        if type(limit) is not int or not 1 <= limit <= 200:
            raise ValueError("operation limit must be between 1 and 200")
        if state is not None and type(state) is not OperationState:
            raise TypeError("operation state filter must be an exact OperationState")
        if kind is not None and (type(kind) is not str or not 1 <= len(kind) <= 128):
            raise ValueError("operation kind filter must contain 1 to 128 characters")
        async with self._lock:
            self._purge_expired_locked()
            retained = tuple(
                entry
                for entry in self._entries.values()
                if (state is None or entry.state is state) and (kind is None or entry.kind == kind)
            )
            ordered = sorted(retained, key=lambda entry: (-entry.created_at, entry.operation_id))
            total = len(ordered)
            page = ordered[offset : offset + limit]
            next_offset = offset + len(page) if offset + len(page) < total else None
            return {
                "operations": [self._view_locked(entry) for entry in page],
                "offset": offset,
                "limit": limit,
                "total": total,
                "next_offset": next_offset,
            }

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
        callback_task: asyncio.Task[object] | None = None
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
            if callback is not None:
                callback_task = _ensure_cancel_task(entry, callback)
            elif not entry.defer_cancel_until_attached:
                task = entry.task
            view = self._view_locked(entry)

        if callback_task is not None:
            with suppress(Exception):
                await asyncio.shield(callback_task)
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
        tasks = tuple(self._track_aux(asyncio.create_task(self.cancel(operation_id))) for operation_id in operation_ids)
        pending = await _wait_tasks(tasks, timeout_s)
        if pending:
            await _cancel_tasks(pending, min(timeout_s, 1.0))
            raise OperationDrainTimeoutError("operation cancellation requests did not finish")

    async def cancel_and_drain_kind(self, prefix: str, *, timeout_s: float) -> None:
        """Cancel matching work and wait until each runner, including release, exits."""

        deadline = time.monotonic() + timeout_s
        await self.cancel_kind(prefix, timeout_s=max(1.0e-9, deadline - time.monotonic()))
        async with self._lock:
            runners = tuple(
                entry.task
                for entry in self._entries.values()
                if entry.kind.startswith(prefix) and entry.task is not None and not entry.task.done()
            )
        pending = await _wait_tasks(runners, max(0.0, deadline - time.monotonic()))
        if pending:
            raise OperationDrainTimeoutError("active operation runners did not drain before the deadline")

    async def shutdown(self, *, timeout_s: float) -> None:
        callback_tasks: list[asyncio.Task[object]] = []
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
                        callback_tasks.append(_ensure_cancel_task(entry, entry.cancel_callback))
                if entry.task is not None:
                    tasks.append(entry.task)

        if callback_tasks:
            remaining = max(1.0e-9, deadline - time.monotonic())
            pending_callbacks = await _wait_tasks(tuple(callback_tasks), remaining)
            if pending_callbacks:
                drained = await _cancel_tasks(pending_callbacks, min(timeout_s, 1.0))
                if not drained:
                    raise OperationDrainTimeoutError("operation cancellation callbacks did not drain")
        if tasks:
            remaining = max(0.0, deadline - time.monotonic())
            pending_runners = await _wait_tasks(tuple(tasks), remaining)
            if pending_runners:
                drained = await _cancel_tasks(pending_runners, min(timeout_s, 1.0))
                if not drained:
                    raise OperationDrainTimeoutError("operation runners did not drain during shutdown")
        auxiliary = tuple(task for task in self._aux_tasks if not task.done())
        if auxiliary:
            remaining = max(0.0, deadline - time.monotonic())
            pending_auxiliary = await _wait_tasks(auxiliary, remaining)
            if pending_auxiliary:
                drained = await _cancel_tasks(pending_auxiliary, min(timeout_s, 1.0))
                if not drained:
                    raise OperationDrainTimeoutError("operation auxiliary tasks did not drain during shutdown")

    def _track_aux(self, task: asyncio.Task[Any]) -> asyncio.Task[Any]:
        self._aux_tasks.add(task)
        task.add_done_callback(self._aux_tasks.discard)
        return task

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
            entry.result = _safe_error_result(exc)
            entry.state = OperationState.CANCELLED if entry.terminal_cancelled else OperationState.FAILED
        else:
            entry.state = OperationState.CANCELLED if entry.terminal_cancelled else OperationState.SUCCEEDED
        finally:
            entry.finished_at = time.time()
            entry.finished_monotonic = time.monotonic()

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


def _ensure_cancel_task(entry: _Entry, callback: CancelCallback) -> asyncio.Task[object]:
    """Return the one domain-cancellation task shared by all request races."""

    if entry.cancel_task is None:
        entry.cancel_task = asyncio.create_task(
            _invoke_cancel_callback(entry, callback),
            name=f"fastsim-http:cancel:{entry.operation_id}",
        )
    return entry.cancel_task


async def _bounded_callback(callback: Callable[[], Awaitable[object]], timeout_s: float) -> object:
    async with asyncio.timeout(timeout_s):
        return await callback()


async def _wait_tasks(
    tasks: tuple[asyncio.Task[Any], ...],
    timeout_s: float,
) -> tuple[asyncio.Task[Any], ...]:
    if not tasks:
        return ()
    done, pending = await asyncio.wait(tasks, timeout=max(0.0, timeout_s))
    for task in done:
        _consume_task(task)
    return tuple(pending)


async def _cancel_tasks(tasks: tuple[asyncio.Task[Any], ...], timeout_s: float) -> bool:
    for task in tasks:
        task.cancel()
    pending = await _wait_tasks(tasks, timeout_s)
    return not pending


def _consume_task(task: asyncio.Future[Any]) -> None:
    with suppress(BaseException):
        task.result()


def _safe_error_code(exc: Exception) -> str:
    if type(exc) is TimeoutError:
        return "operation_timeout"
    explicit_operation_code = getattr(exc, "operation_error_code", None)
    if (
        type(explicit_operation_code) is str
        and 1 <= len(explicit_operation_code) <= 64
        and explicit_operation_code[0].isalpha()
        and all(character.isalnum() or character == "_" for character in explicit_operation_code)
    ):
        return explicit_operation_code
    if type(exc) is ApplicationControlError:
        explicit_value = getattr(exc, "code", None)
        explicit = explicit_value.lower() if type(explicit_value) is str else ""
        if explicit and explicit.replace("_", "").isalnum() and len(explicit) <= 64:
            return f"application_{explicit}"
    return "operation_failed"


def _safe_error_result(exc: Exception) -> dict[str, object] | None:
    """Copy only the bounded diagnostic envelope emitted by trusted operations."""

    value = getattr(exc, "operation_error_result", None)
    if type(value) is not dict or not value or set(value) - {"message", "details", "diagnostics"}:
        return None
    result: dict[str, object] = {}
    message = value.get("message")
    if message is not None:
        if type(message) is not str or not 1 <= len(message.encode("utf-8")) <= 1024:
            return None
        result["message"] = _redact_operation_error_text(message, maximum=1024)

    details = value.get("details")
    if details is not None:
        copied_details = _safe_error_details(details)
        if copied_details is None:
            return None
        result["details"] = copied_details

    diagnostics = value.get("diagnostics")
    if diagnostics is None:
        return result or None
    if type(diagnostics) is not list or len(diagnostics) > 20:
        return None
    copied: list[dict[str, object]] = []
    for item in diagnostics:
        if type(item) is not dict or not {"code", "message", "path"} <= set(item):
            return None
        if set(item) - {"code", "message", "path", "line", "column"}:
            return None
        code, message, path = item.get("code"), item.get("message"), item.get("path")
        if (
            type(code) is not str
            or not 1 <= len(code) <= 64
            or type(message) is not str
            or not 1 <= len(message.encode("utf-8")) <= 1024
            or type(path) is not str
            or not 1 <= len(path.encode("utf-8")) <= 512
        ):
            return None
        copied_item: dict[str, object] = {
            "code": code,
            "message": _redact_operation_error_text(message, maximum=1024),
            "path": _redact_operation_error_text(path, maximum=512),
        }
        for field in ("line", "column"):
            candidate = item.get(field)
            if candidate is not None:
                if type(candidate) is not int or not 1 <= candidate <= 10_000_000:
                    return None
                copied_item[field] = candidate
        copied.append(copied_item)
    result["diagnostics"] = copied
    return result


def _safe_error_details(value: object) -> dict[str, object] | None:
    if type(value) is not dict or not value:
        return None
    allowed = {"phase", "operation", "cause_type", "failure_count", "cleanup_failure_count"}
    if set(value) - allowed:
        return None
    phase = value.get("phase")
    if type(phase) is not str or phase not in {"source", "compile", "open", "prepare", "start", "cleanup"}:
        return None
    result: dict[str, object] = {"phase": phase}
    for field, pattern, maximum in (
        ("operation", r"[A-Za-z][A-Za-z0-9_.:-]*", 128),
        ("cause_type", r"[A-Za-z][A-Za-z0-9_.]*", 128),
    ):
        candidate = value.get(field)
        if candidate is not None:
            if type(candidate) is not str or len(candidate) > maximum or re.fullmatch(pattern, candidate) is None:
                return None
            result[field] = candidate
    for field, lower, upper in (
        ("failure_count", 1, 128),
        ("cleanup_failure_count", 0, 127),
    ):
        candidate = value.get(field)
        if candidate is not None:
            if type(candidate) is not int or not lower <= candidate <= upper:
                return None
            result[field] = candidate
    return result


_SECRET_ASSIGNMENT = re.compile(
    r"(?i)(\b(?:api[_-]?key|access[_-]?token|refresh[_-]?token|token|secret|password|passwd|credential|signature|authorization)"
    r"\b[\"']?\s*(?:=|:)\s*)(?:\"(?:\\.|[^\"\\])*\"|'(?:\\.|[^'\\])*'|[^\s,;&]+)"
)
_AUTHORIZATION_VALUE = re.compile(r"(?i)\b(Bearer|Basic)\s+[A-Za-z0-9._~+/=-]+")
_URI_USERINFO = re.compile(r"(?i)\b([a-z][a-z0-9+.-]*://)[^/@\s]+@")


def _redact_operation_error_text(value: str, *, maximum: int) -> str:
    """Bound one trusted diagnostic string and remove common host/secret locators."""

    value = "".join(character if character >= " " and character != "\x7f" else " " for character in value)
    value = _URI_USERINFO.sub(r"\1<redacted>@", value)
    value = _AUTHORIZATION_VALUE.sub(r"\1 <redacted>", value)
    value = _SECRET_ASSIGNMENT.sub(r"\1<redacted>", value)
    value = re.sub(r"file://(?:localhost)?/[^\s\[\](){}'\";,]+", "<server-path>", value)
    value = re.sub(r"(?<![A-Za-z0-9_.-])/(?:[^\s\[\](){}'\";,]+)", "<server-path>", value)
    value = re.sub(r"\b[A-Za-z]:[\\/][^\s\[\](){}'\";,]+", "<server-path>", value)
    value = " ".join(value.split())
    payload = value.encode("utf-8", errors="replace")
    if len(payload) <= maximum:
        return value or "operation failed"
    bounded = payload[:maximum].decode("utf-8", errors="ignore").rstrip()
    return bounded or "operation failed"


__all__ = (
    "IdempotencyConflictError",
    "OperationContext",
    "OperationDrainTimeoutError",
    "OperationNotCancellableError",
    "OperationNotFoundError",
    "OperationRegistry",
    "OperationState",
    "RegistryClosedError",
    "RegistryError",
    "RegistryFullError",
    "request_fingerprint",
)
