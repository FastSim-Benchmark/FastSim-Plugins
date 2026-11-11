"""Rule activations bridge condition state machines to background execution."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Protocol

from ..evaluation.models import EvaluationSnapshot, EvidenceStamp
from .conditions import Condition, Verdict
from .execution import ActionAdapter, Dispatcher, ExecutionPolicy, TriggerEvent
from .measurements import number


class ReactiveAction(Protocol):
    """Compatibility adapter for an existing snapshot-based, one-shot action."""

    async def execute(self, snapshot: EvaluationSnapshot) -> None: ...
    async def close(self) -> None: ...


class _SnapshotAction:
    def __init__(self, action: ReactiveAction) -> None:
        self.action, self.closed = action, False

    async def execute(self, event: TriggerEvent) -> object:
        return await self.action.execute(event.snapshot)

    async def close(self) -> None:
        if not self.closed:
            await self.action.close()
            self.closed = True


@dataclass(frozen=True, slots=True)
class Reaction:
    name: str
    condition: Condition | Callable[[EvaluationSnapshot], bool | None]
    action: ReactiveAction | ActionAdapter
    stable_ticks: int = 1
    execution: ExecutionPolicy = field(default_factory=ExecutionPolicy)
    rearm: Condition | None = None
    guard: Condition | None = None

    def __post_init__(self) -> None:
        if type(self.name) is not str or not self.name or type(self.stable_ticks) is not int or self.stable_ticks < 1:
            raise ValueError("reaction requires a name and positive stable_ticks")
        adapter = self.action
        if not isinstance(adapter, ActionAdapter):
            if self.execution.trigger != "once":
                raise ValueError("repeatable rules require an ActionAdapter invocation factory")
        elif not adapter.repeatable and self.execution.max_executions != 1:
            raise ValueError("nonrepeatable adapter requires max_executions=1")
        elif self.execution.busy == "parallel" and self.execution.max_parallel > 1 and not adapter.concurrent:
            raise ValueError("action adapter does not support concurrent invocations")


class ReactiveRuntime:
    """feed never waits for an action; one dispatcher owns quotas and resources.

    A rising rule first observes release unless initial=fire is explicit. Unknown
    evidence or a gap outside the sampling budget disarms edges. Strict physical
    tick continuity remains the default for direct callers. Condition reset
    preserves initial baselines and consumed execution quotas.
    """

    def __init__(
        self,
        reactions: tuple[Reaction, ...],
        *,
        notify: Callable[[str, str, dict[str, object]], None] | None = None,
        event_limit: int = 100000,
        trace_samples: bool = False,
        max_sample_gap_s: float | None = None,
    ) -> None:
        if max_sample_gap_s is not None:
            max_sample_gap_s = number(max_sample_gap_s, minimum=0.0)
            if not 0 < max_sample_gap_s <= 60:
                raise ValueError("max_sample_gap_s must be in (0, 60]")
        self.max_sample_gap_s = max_sample_gap_s
        if not reactions or len({r.name for r in reactions}) != len(reactions):
            raise ValueError("reactions must be nonempty and uniquely named")
        owned: set[int] = set()
        for rule in reactions:
            pending = [c for c in (rule.condition, rule.rearm, rule.guard) if isinstance(c, Condition)]
            while pending:
                condition = pending.pop()
                if id(condition) in owned:
                    raise ValueError("condition instances cannot be shared between activation scopes")
                owned.add(id(condition))
                pending.extend(condition.children)
        self.reactions = reactions
        self.trace_samples = trace_samples
        self.condition_states: dict[str, tuple[bool | None, str]] = {}
        self.guard_states: dict[str, tuple[bool | None, str]] = {}
        self.notify = notify or (lambda *_: None)
        self.dispatcher = Dispatcher(self.notify, event_limit=event_limit)
        self.tasks = self.dispatcher.latest_tasks
        self.previous: EvidenceStamp | None = None
        self.counts = dict.fromkeys((r.name for r in reactions), 0)
        self.cycles = dict.fromkeys(self.counts, 0)
        self.armed = {r.name: r.execution.trigger == "once" or r.execution.initial == "fire" for r in reactions}
        self.triggered: set[str] = set()
        self.faults = self.dispatcher.faults
        self.closed = False
        self.condition_faults: set[str] = set()
        self.adapters = {}
        for rule in reactions:
            if isinstance(rule.action, ActionAdapter):
                self.adapters[rule.name] = rule.action
            else:
                action = _SnapshotAction(rule.action)
                self.adapters[rule.name] = ActionAdapter(
                    lambda action=action: action, repeatable=False, retain_until_close=True
                )

        for rule in reactions:
            key = rule.execution.quota_key or rule.name
            limit = rule.execution.max_executions
            if not self.adapters[rule.name].repeatable:
                limit = 1
            if key in self.dispatcher.quota_limits and self.dispatcher.quota_limits[key] != limit:
                raise ValueError("shared quota declarations must have identical execution limits")
            self.dispatcher.quota_limits[key] = limit

    def invalidate(self) -> None:
        for rule in self.reactions:
            self.counts[rule.name] = 0
            if rule.execution.trigger == "rising":
                self.armed[rule.name] = False
            for condition in (rule.condition, rule.rearm, rule.guard):
                if isinstance(condition, Condition):
                    condition.invalidate()
            # Unknown evidence cannot justify continuing a guarded action.
            if rule.guard is not None:
                self.dispatcher.cancel_rule(rule.name, reason="guard_evidence_unavailable")

    def reset_rule(self, name: str) -> None:
        rule = next(r for r in self.reactions if r.name == name)
        self.dispatcher.cancel_rule(name, reason="condition_reset")
        for condition in (rule.condition, rule.rearm, rule.guard):
            if isinstance(condition, Condition):
                condition.reset()
        self.counts[name] = 0
        self.triggered.discard(name)
        self.condition_states.pop(name, None)
        self.armed[name] = rule.execution.trigger == "once" or rule.execution.initial == "fire"
        if name in self.condition_faults:
            self.condition_faults.remove(name)
            self.faults.pop(name, None)
        # Action faults and used execution quota are deliberately not cleared.
        self.notify("condition_reset", name, {"used": self.dispatcher.used[name]})

    def _evidence_failure(self, message: str) -> None:
        self.invalidate()
        self.closed = self.dispatcher.closed = True
        for rule in self.reactions:
            self.dispatcher.cancel_rule(rule.name, reason="evidence_failure")
        raise ValueError(message)

    def feed(self, snapshot: EvaluationSnapshot) -> None:
        if self.closed:
            return
        stamp, old = snapshot.evidence, self.previous
        if old is not None:
            if (stamp.run_id, stamp.generation) != (old.run_id, old.generation):
                self._evidence_failure("reaction evidence crossed a run or reset/restore boundary")
            if stamp == old:
                return
            if (
                any(
                    getattr(stamp, key) < getattr(old, key)
                    for key in (
                        "sequence",
                        "sim_tick",
                        "sim_time_s",
                        "world_revision",
                        "catalog_revision",
                        "attachment_revision",
                        "captured_monotonic_ns",
                    )
                )
                or stamp.sequence == old.sequence
            ):
                self._evidence_failure("reaction evidence regressed or conflicted")
            if stamp.sim_tick == old.sim_tick:
                return
            if self.max_sample_gap_s is not None and stamp.sim_time_s - old.sim_time_s > self.max_sample_gap_s:
                self.invalidate()
            elif stamp.sim_tick != old.sim_tick + 1:
                if self.max_sample_gap_s is None:
                    self.invalidate()
                else:
                    # Latest-state readers need not observe every physics tick.
                    # Preserve sampled edges, but never claim consecutive ticks.
                    self.counts = dict.fromkeys(self.counts, 0)
        self.previous = stamp
        for rule in self.reactions:
            if rule.name in self.faults:
                continue
            try:
                self._feed_rule(rule, snapshot)
            except Exception as error:
                self.counts[rule.name] = 0
                self.faults[rule.name] = str(error)
                self.dispatcher.cancel_rule(rule.name, reason="condition_failed")
                self.notify("condition_failed", rule.name, {"message": str(error)})

    def _feed_rule(self, rule: Reaction, snapshot: EvaluationSnapshot) -> None:
        name, policy = rule.name, rule.execution
        if rule.guard is not None:
            guard = rule.guard.evaluate(snapshot)
            changed = self.guard_states.get(name) != (guard.value, guard.status)
            self.guard_states[name] = (guard.value, guard.status)
            if guard.value is not True:
                self.dispatcher.cancel_rule(name, reason="guard_not_satisfied")
                self.counts[name] = 0
                if policy.trigger == "rising":
                    self.armed[name] = False
                if changed or self.trace_samples:
                    self.notify("guard_blocked", name, {"verdict": guard.document()})
                return
        if policy.trigger == "once" and name in self.triggered:
            return
        result = (
            rule.condition.evaluate(snapshot)
            if isinstance(rule.condition, Condition)
            else Verdict(rule.condition(snapshot))
        )
        if result.value is not None and type(result.value) is not bool:
            raise ValueError("condition must return bool or unknown")
        current = (result.value, result.status)
        if self.trace_samples or self.condition_states.get(name) != current:
            self.notify(
                "condition_sample", name, {"sim_tick": snapshot.evidence.sim_tick, "verdict": result.document()}
            )
        self.condition_states[name] = current
        if result.status == "timed_out":
            self.notify("condition_timeout", name, {})
            self.faults[name] = "condition timed out; explicit condition reset required"
            self.condition_faults.add(name)
            self.dispatcher.cancel_rule(name, reason="condition_timeout")
            return
        if policy.trigger == "rising" and not self.armed[name]:
            rearm = rule.rearm.evaluate(snapshot).value if rule.rearm is not None else result.value is False
            if rearm is True:
                self.armed[name] = True
                self.counts[name] = 0
                if rule.rearm is not None and isinstance(rule.condition, Condition):
                    rule.condition.reset()
                    rule.condition.activate(snapshot)
                self.notify("rearmed", name, {"sim_tick": snapshot.evidence.sim_tick})
            return
        if result.value is None:
            self.counts[name] = 0
            if policy.trigger == "rising":
                self.armed[name] = False
            return
        self.counts[name] = self.counts[name] + 1 if result.value else 0
        if self.counts[name] < rule.stable_ticks:
            return
        self.cycles[name] += 1
        event = TriggerEvent(
            f"{snapshot.evidence.run_id}:{snapshot.evidence.generation}:{name}:{self.cycles[name]}",
            name,
            self.cycles[name],
            snapshot,
            result.document(),
        )
        self.triggered.add(name)
        self.armed[name] = False
        self.counts[name] = 0
        self.notify("triggered", name, event.document())
        self.dispatcher.submit(event, self.adapters[name], policy)

    def status(self) -> dict[str, object]:
        return {**self.dispatcher.status(), "armed": dict(self.armed), "cycles": dict(self.cycles)}

    async def close(self) -> None:
        self.closed = True
        await self.dispatcher.close()


def joint_value(snapshot: EvaluationSnapshot, entity_id: str, joint_id: str, unit: str) -> float:
    matches = [j.position for j in snapshot.joints if (j.entity_id, j.joint_id, j.unit) == (entity_id, joint_id, unit)]
    if len(matches) != 1 or not math.isfinite(matches[0]):
        raise ValueError("joint condition requires one finite joint value with the declared unit")
    return matches[0]
