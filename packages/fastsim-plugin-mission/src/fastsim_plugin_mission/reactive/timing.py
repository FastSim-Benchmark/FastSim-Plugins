"""Simulation-time admission for actions without advancing or pausing physics."""

from __future__ import annotations

import asyncio
import math
from collections.abc import Callable

from ..evaluation.models import EvidenceStamp
from .execution import Action, ActionAdapter, TriggerEvent
from .measurements import number


class SimulationClock:
    """A host-fed, generation-fenced clock; no wall-clock countdown or polling task."""

    def __init__(self, initial: EvidenceStamp) -> None:
        self.latest = initial
        self.available = True
        self.failure: str | None = None
        self.changed = asyncio.Event()

    def _wake(self) -> None:
        self.changed.set()
        self.changed = asyncio.Event()

    def close(self, reason: str = "simulation clock closed") -> None:
        if self.failure is None:
            self.failure = reason
            self.available = False
            self._wake()

    def invalidate(self) -> None:
        self.available = False
        self._wake()

    def observe(self, stamp: EvidenceStamp) -> None:
        if self.failure is not None:
            raise ValueError(self.failure)
        old = self.latest
        if (stamp.run_id, stamp.generation) != (old.run_id, old.generation):
            self.close("simulation clock crossed a run or generation boundary")
            raise ValueError(self.failure)
        if (
            stamp.sequence < old.sequence
            or stamp.sim_tick < old.sim_tick
            or stamp.sim_time_s < old.sim_time_s
            or stamp.captured_monotonic_ns < old.captured_monotonic_ns
            or stamp.world_revision < old.world_revision
            or stamp.catalog_revision < old.catalog_revision
            or stamp.attachment_revision < old.attachment_revision
            or (stamp.catalog_revision == old.catalog_revision and stamp.catalog_sha256 != old.catalog_sha256)
            or (stamp.sequence == old.sequence and stamp != old)
        ):
            self.close("simulation clock evidence regressed or conflicted")
            raise ValueError(self.failure)
        if not self.available and stamp.sequence == old.sequence:
            return  # Recover only from a newly published, validated observation.
        if stamp != old:
            self.latest, self.available = stamp, True
            self._wake()

    async def wait_until(self, trigger: EvidenceStamp, deadline_s: float) -> EvidenceStamp:
        deadline_s = number(deadline_s, minimum=trigger.sim_time_s)
        while True:
            changed, current = self.changed, self.latest
            if self.failure is not None:
                raise ValueError(self.failure)
            if (current.run_id, current.generation) != (trigger.run_id, trigger.generation):
                raise ValueError("delayed action belongs to another run or generation")
            if self.available and current.sim_time_s >= deadline_s:
                return current
            await changed.wait()


class DelayedAction:
    """Hold the dispatcher's resources while waiting, before constructing the effect."""

    def __init__(
        self,
        adapter: ActionAdapter,
        clock: SimulationClock,
        delay_s: float,
        notify: Callable[[str, str, dict[str, object]], None],
    ) -> None:
        self.adapter, self.clock, self.delay_s, self.notify = adapter, clock, delay_s, notify
        self.action: Action | None = None
        self.closed = False
        self.started = False

    async def execute(self, event: TriggerEvent) -> object:
        if self.closed or self.started:
            raise ValueError("delayed invocation can execute exactly once")
        self.started = True
        deadline = event.snapshot.evidence.sim_time_s + self.delay_s
        if not math.isfinite(deadline) or deadline <= event.snapshot.evidence.sim_time_s:
            raise ValueError("delay cannot be represented by the simulation clock")
        details: dict[str, object] = {
            "event_id": event.event_id,
            "delay_simulation_s": self.delay_s,
            "trigger_sim_time_s": event.snapshot.evidence.sim_time_s,
            "deadline_sim_time_s": deadline,
        }
        self.notify("action_delay_waiting", event.rule, details)
        released = await self.clock.wait_until(event.snapshot.evidence, deadline)
        self.notify(
            "action_delay_elapsed",
            event.rule,
            {**details, "observed_sim_time_s": released.sim_time_s, "observed_sim_tick": released.sim_tick},
        )
        self.action = self.adapter.factory()
        return await self.action.execute(event)

    async def close(self) -> None:
        if not self.closed:
            if self.action is not None:
                await self.action.close()
            self.closed = True


def delayed_adapter(
    adapter: ActionAdapter,
    clock: SimulationClock | None,
    delay_s: float,
    *,
    notify: Callable[[str, str, dict[str, object]], None] | None = None,
) -> ActionAdapter:
    """Zero delay returns the original adapter; nonzero delay preserves its capabilities."""

    delay_s = number(delay_s, minimum=0.0)
    if delay_s > 3600:
        raise ValueError("delay_simulation_s must be in [0, 3600]")
    if delay_s == 0:
        return adapter
    if not isinstance(clock, SimulationClock):
        raise ValueError("nonzero delay requires a host-fed simulation clock")
    return ActionAdapter(
        lambda: DelayedAction(adapter, clock, delay_s, notify or (lambda *_: None)),
        adapter.resources,
        repeatable=adapter.repeatable,
        concurrent=adapter.concurrent,
        retain_until_close=adapter.retain_until_close,
    )
