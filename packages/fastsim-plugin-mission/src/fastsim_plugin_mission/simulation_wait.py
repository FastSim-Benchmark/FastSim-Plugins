"""Bounded simulation-clock waiting using committed public scene evidence."""
from __future__ import annotations

import asyncio
import math
from typing import Protocol

from fastsim_plugin_mission.evaluation.models import EvaluationReadError, EvaluationSnapshot, EvidenceStamp


class EvidenceSource(Protocol):
    async def snapshot(self) -> EvaluationSnapshot: ...


class EvidencePort(Protocol):
    @property
    def source(self) -> EvidenceSource: ...

    async def next_evidence(self, after: EvidenceStamp, timeout_s: float) -> None: ...


async def wait_simulation_duration(
    port: EvidencePort, duration_s: float, *, timeout_s: float,
) -> dict[str, object]:
    """Count only simulation progress; source fences reject resets and regressions.

    Notification waits own and close their subscriptions on cancellation. The
    wall-clock timeout bounds unavailable/paused simulation, never its duration.
    No control command or physics step is issued here.
    """
    for name, value in (("duration_s", duration_s), ("timeout_s", timeout_s)):
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")
    deadline = asyncio.get_running_loop().time() + timeout_s

    async def next_publication(after: EvidenceStamp) -> None:
        remaining = deadline - asyncio.get_running_loop().time()
        if remaining <= 0:
            raise TimeoutError('Simulation wait deadline expired')
        await port.next_evidence(after, remaining)

    async def fresh_evidence() -> EvidenceStamp:
        while True:
            try:
                return (await port.source.snapshot()).evidence
            except EvaluationReadError as error:
                # A delayed publication must never count as fresh success or
                # become a timer origin. Subscribe for a newer committed tick;
                # identity, regression and other read failures still propagate.
                if error.error.code != 'EVIDENCE_STALE' or error.evidence is None:
                    raise
                await next_publication(error.evidence)

    async with asyncio.timeout_at(deadline):
        start = current = await fresh_evidence()
        while current.sim_time_s - start.sim_time_s < duration_s:
            await next_publication(current)
            current = await fresh_evidence()
            if current.run_id != start.run_id or current.generation != start.generation:
                raise ValueError("Simulation wait crossed a run or generation boundary")
            if current.sim_time_s < start.sim_time_s:
                raise ValueError("Simulation wait observed regressed time")
        return {"duration_simulation_seconds": duration_s,
                "start_sim_time_s": start.sim_time_s, "end_sim_time_s": current.sim_time_s,
                "elapsed_simulation_seconds": current.sim_time_s - start.sim_time_s,
                "run_id": start.run_id, "generation": start.generation,
                "start_sequence": start.sequence, "end_sequence": current.sequence}
