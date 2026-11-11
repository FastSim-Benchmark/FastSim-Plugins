"""Bounded event admission, quotas and independent resource-aware action tasks."""

from __future__ import annotations

import asyncio
from collections import Counter
from collections.abc import Callable, Mapping
from dataclasses import asdict, dataclass
from typing import Protocol, cast

from ..blueprint.model import freeze_value, thaw_value
from ..evaluation.models import EvaluationSnapshot
from .measurements import fields, number


@dataclass(frozen=True, slots=True)
class TriggerEvent:
    event_id: str
    rule: str
    cycle: int
    snapshot: EvaluationSnapshot
    verdict: Mapping[str, object]

    def __post_init__(self) -> None:
        object.__setattr__(self, "verdict", freeze_value(self.verdict))

    def document(self) -> dict[str, object]:
        return {
            "event_id": self.event_id,
            "rule": self.rule,
            "cycle": self.cycle,
            "evidence": asdict(self.snapshot.evidence),
            "verdict": cast(dict[str, object], thaw_value(self.verdict)),
        }


class Action(Protocol):
    """One invocation. Cancellation must cooperate; close must be idempotent."""

    async def execute(self, event: TriggerEvent) -> object: ...
    async def close(self) -> None: ...


@dataclass(frozen=True, slots=True)
class ActionAdapter:
    factory: Callable[[], Action]
    resources: tuple[str, ...] = ()
    repeatable: bool = True
    concurrent: bool = False
    retain_until_close: bool = False

    def __post_init__(self) -> None:
        if type(self.resources) is not tuple or len(set(self.resources)) != len(self.resources):
            raise ValueError("resources must be a tuple of distinct resource identifiers")
        if any(type(v) is not bool for v in (self.repeatable, self.concurrent, self.retain_until_close)):
            raise ValueError("adapter capabilities must be booleans")
        if not callable(self.factory) or any(type(r) is not str or not r for r in self.resources):
            raise ValueError("action adapter needs a factory and nonempty resource identifiers")
        if self.retain_until_close and self.repeatable:
            raise ValueError("retained actions must be nonrepeatable")


@dataclass(frozen=True, slots=True)
class ExecutionPolicy:
    trigger: str = "once"
    initial: str = "wait_release"
    max_executions: int | None = 1
    busy: str = "queue"
    queue_limit: int = 32
    max_parallel: int = 1
    timeout_s: float | None = None
    quota_key: str | None = None

    def __post_init__(self) -> None:
        if self.quota_key is not None and (type(self.quota_key) is not str or not self.quota_key):
            raise ValueError("quota_key must be nonempty text")
        if self.trigger not in ("once", "rising") or self.initial not in ("wait_release", "fire"):
            raise ValueError("trigger must be once/rising; initial must be wait_release/fire")
        if self.busy not in ("queue", "reject", "coalesce", "parallel", "replace"):
            raise ValueError("unsupported busy policy")
        if self.max_executions is not None and (type(self.max_executions) is not int or self.max_executions < 1):
            raise ValueError("max_executions must be null or a positive integer")
        if self.trigger == "once" and self.max_executions != 1:
            raise ValueError("once trigger requires max_executions=1")
        for value, maximum in ((self.queue_limit, 10000), (self.max_parallel, 128)):
            if type(value) is not int or not 1 <= value <= maximum:
                raise ValueError("execution capacity must be a bounded positive integer")
        if self.max_parallel != 1 and self.busy != "parallel":
            raise ValueError("multiple parallel invocations require busy=parallel")
        if self.timeout_s is not None and number(self.timeout_s, minimum=0.0) <= 0:
            raise ValueError("action timeout_s must be positive (wall clock)")

    @classmethod
    def from_document(cls, document: object) -> ExecutionPolicy:
        d = fields(document, set(), set(cls.__dataclass_fields__))
        if d.get("trigger") == "rising":
            d.setdefault("max_executions", None)
        return cls(**d)


@dataclass(frozen=True, slots=True)
class _Request:
    event: TriggerEvent
    adapter: ActionAdapter
    policy: ExecutionPolicy


class Dispatcher:
    """One dispatcher owns resource names and run-lifetime quotas across rules.

    Accepted pending requests reserve quota. Starting consumes it permanently,
    including ambiguous failures/cancellation. Removing an unstarted request
    releases only its reservation; it cannot restore consumed quota.
    """

    def __init__(self, notify: Callable[[str, str, dict[str, object]], None], *, event_limit: int = 100000) -> None:
        if type(event_limit) is not int or not 1 <= event_limit <= 1000000:
            raise ValueError("event_limit must be in [1, 1000000]")
        self.notify, self.event_limit = notify, event_limit
        self.seen: set[str] = set()
        self.pending: list[_Request] = []
        self.active: dict[str, tuple[_Request, asyncio.Task[None]]] = {}
        self.held: dict[str, str] = {}
        self.poisoned: set[str] = set()
        self.quota_limits: dict[str, int | None] = {}
        self.latest_tasks: dict[str, asyncio.Task[None]] = {}
        self.used: Counter[str] = Counter()
        self.stats: dict[str, Counter[str]] = {}
        self.faults: dict[str, str] = {}
        self.retained: list[tuple[_Request, Action]] = []
        self.closed = False
        self._close_task: asyncio.Task[None] | None = None

    @staticmethod
    def _quota(request: _Request) -> str:
        return request.policy.quota_key or request.event.rule

    def _stats(self, rule: str) -> Counter[str]:
        return self.stats.setdefault(rule, Counter())

    def _emit(self, kind: str, request: _Request, **details: object) -> None:
        self.notify(kind, request.event.rule, {"event_id": request.event.event_id, **details})

    def _reject(self, request: _Request, reason: str) -> bool:
        self._stats(request.event.rule)["rejected"] += 1
        self._emit("event_rejected", request, reason=reason)
        return False

    def submit(self, event: TriggerEvent, adapter: ActionAdapter, policy: ExecutionPolicy) -> bool:
        request = _Request(event, adapter, policy)
        if event.event_id in self.seen:
            self._stats(event.rule)["duplicates"] += 1
            return False
        if len(self.seen) >= self.event_limit:
            return self._reject(request, "event_capacity")
        self.seen.add(event.event_id)
        self._stats(event.rule)["received"] += 1
        if self.closed or event.rule in self.faults:
            return self._reject(request, "closed_or_faulted")
        quota = self._quota(request)
        reserved = sum(
            self._quota(r) == quota and not (policy.busy == "replace" and r.event.rule == event.rule)
            for r in self.pending
        )
        limit = policy.max_executions
        if not adapter.repeatable:
            limit = 1 if limit is None else min(1, limit)
        if quota in self.quota_limits and self.quota_limits[quota] != limit:
            return self._reject(request, "quota_policy_conflict")
        self.quota_limits[quota] = limit
        if set(adapter.resources) & self.poisoned:
            return self._reject(request, "resource_fault")
        if limit is not None and self.used[quota] + reserved >= limit:
            return self._reject(request, "execution_limit")
        own_active = [r for r, _ in self.active.values() if r.event.rule == event.rule]
        own_pending = [r for r in self.pending if r.event.rule == event.rule]
        resources = set(adapter.resources)
        busy = bool(
            own_active
            or own_pending
            or resources & self.held.keys()
            or any(resources.intersection(r.adapter.resources) for r in self.pending)
        )
        if policy.busy == "reject" and busy:
            return self._reject(request, "busy")
        if policy.busy == "coalesce" and own_pending:
            self._stats(event.rule)["coalesced"] += 1
            self._emit("event_coalesced", request, into=own_pending[0].event.event_id)
            return False
        if policy.busy == "replace":
            self.cancel_rule(event.rule, reason="replaced")
        if len(own_pending) >= policy.queue_limit and policy.busy != "replace":
            return self._reject(request, "queue_capacity")
        self.pending.append(request)
        self._stats(event.rule)["accepted"] += 1
        self._emit("event_accepted", request)
        self._pump()
        return True

    def _pump(self) -> None:
        if self.closed:
            return
        earlier_resources: set[str] = set()
        for request in tuple(self.pending):
            rule, adapter, policy = request.event.rule, request.adapter, request.policy
            resources = set(adapter.resources)
            running = sum(r.event.rule == rule for r, _ in self.active.values())
            maximum = policy.max_parallel if policy.busy == "parallel" else 1
            if running >= maximum or resources & (self.held.keys() | earlier_resources):
                earlier_resources.update(resources)
                continue
            self.pending.remove(request)
            self.used[self._quota(request)] += 1
            self._stats(rule)["started"] += 1
            self.held.update(dict.fromkeys(resources, request.event.event_id))
            task = asyncio.create_task(self._run(request), name="reaction:" + request.event.event_id)
            self.active[request.event.event_id] = (request, task)
            self.latest_tasks[rule] = task
            task.add_done_callback(lambda task, request=request: self._finished(request, task))

    def _finished(self, request: _Request, task: asyncio.Task[None]) -> None:
        # Cancellation before the coroutine's first instruction bypasses its finally.
        if request.event.event_id in self.active:
            self.active.pop(request.event.event_id)
            for key in request.adapter.resources:
                if self.held.get(key) == request.event.event_id:
                    self.held.pop(key)
            if task.cancelled():
                self._stats(request.event.rule)["cancelled"] += 1
                self._emit("action_cancelled", request, reason="cancelled_before_start")
            self._pump()
        if not task.cancelled():
            task.exception()  # always retrieve exceptions, even before plugin stop
        # Completion is reported before _run's finally releases ownership. Publish
        # once more after that cleanup so persisted status cannot remain busy.
        self._emit("action_settled", request)

    async def _run(self, request: _Request) -> None:
        action: Action | None = None
        rule = request.event.rule
        retain = False
        try:
            self._emit("action_started", request, attempt=self.used[self._quota(request)])
            action = request.adapter.factory()
            async with asyncio.timeout(request.policy.timeout_s):
                result = await action.execute(request.event)
            if not request.adapter.retain_until_close:
                await action.close()
                action = None
            else:
                retain = True
            self._stats(rule)["completed"] += 1
            self._emit("action_completed", request, result=result)
        except asyncio.CancelledError:
            self._stats(rule)["cancelled"] += 1
            self._emit("action_cancelled", request)
            raise
        except Exception as error:
            self._stats(rule)["failed"] += 1
            self.faults[rule] = f"{type(error).__name__}: {error}"
            self._emit("action_failed", request, message=self.faults[rule])
            self.cancel_rule(rule, reason="action_failed", cancel_active=False)
        finally:
            try:
                if action is not None:
                    if retain and rule not in self.faults:
                        self.retained.append((request, action))
                    else:
                        await action.close()
            except Exception as error:
                self.faults[rule] = f"cleanup failed: {error}"
                self.poisoned.update(request.adapter.resources)
                self._emit("cleanup_failed", request, message=str(error))
                self.cancel_rule(rule, reason="cleanup_failed", cancel_active=False)
                for waiting in tuple(self.pending):
                    if set(waiting.adapter.resources) & self.poisoned:
                        self.pending.remove(waiting)
                        self._reject(waiting, "resource_fault")
            finally:
                self.active.pop(request.event.event_id, None)
                for key in request.adapter.resources:
                    if retain and rule not in self.faults:
                        continue
                    if self.held.get(key) == request.event.event_id:
                        if key in self.poisoned:
                            self.held[key] = "faulted"
                        else:
                            self.held.pop(key)
                self._pump()

    def cancel_rule(self, rule: str, *, reason: str, cancel_active: bool = True) -> None:
        for request in tuple(self.pending):
            if request.event.rule == rule:
                self.pending.remove(request)
                self._stats(rule)["cancelled_pending"] += 1
                self._emit("event_cancelled", request, reason=reason)
        if cancel_active:
            for request, task in tuple(self.active.values()):
                if request.event.rule == rule and not task.done() and not task.cancelling():
                    task.cancel()

    def status(self) -> dict[str, object]:
        return {
            "counts": {k: dict(v) for k, v in self.stats.items()},
            "used": dict(self.used),
            "pending": [r.event.event_id for r in self.pending],
            "active": sorted(self.active),
            "held_resources": dict(self.held),
            "poisoned_resources": sorted(self.poisoned),
            "faults": dict(self.faults),
            "closed": self.closed,
        }

    async def _close(self) -> None:
        for request in tuple(self.pending):
            self.cancel_rule(request.event.rule, reason="stopped")
        tasks = [task for _, task in self.active.values()]
        for task in tasks:
            if not task.done() and not task.cancelling():
                task.cancel()
        results = await asyncio.gather(*tasks, return_exceptions=True)
        cleanup = await asyncio.gather(*(a.close() for _, a in self.retained), return_exceptions=True)
        for (request, _), result in zip(self.retained, cleanup, strict=True):
            for resource in request.adapter.resources:
                if isinstance(result, BaseException):
                    self.poisoned.add(resource)
                    self.held[resource] = "faulted"
                elif self.held.get(resource) == request.event.event_id:
                    self.held.pop(resource)
        errors = [
            e
            for e in (*results, *cleanup)
            if isinstance(e, BaseException) and not isinstance(e, asyncio.CancelledError)
        ]
        if errors:
            raise BaseExceptionGroup("action cleanup failed", errors)

    async def close(self) -> None:
        self.closed = True
        if self._close_task is None:
            # Fence ready tasks before yielding to asynchronous cleanup. Otherwise
            # a just-released delay could submit an effect after close was called.
            for _, task in self.active.values():
                if not task.done() and not task.cancelling():
                    task.cancel()
            self._close_task = asyncio.create_task(self._close())
        cancelled = False
        while not self._close_task.done():
            try:
                await asyncio.shield(self._close_task)
            except asyncio.CancelledError:
                cancelled = True
        self._close_task.result()
        if cancelled:
            raise asyncio.CancelledError
