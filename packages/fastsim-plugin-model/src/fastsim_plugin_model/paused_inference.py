"""Native inference-pause coordination through a scoped public Core service.

This module owns only its explicit lease. It never reaches into a simulator,
application facade, RuntimeKernel, or the default Model Host implementation.
"""

from __future__ import annotations

import asyncio
from dataclasses import asdict, dataclass

from fastsim.api.physics_pause import (
    PHYSICS_PAUSE_SERVICE_ID,
    PHYSICS_PAUSE_SERVICE_KEY,
    PhysicsPauseLease,
    PhysicsPauseService,
    PhysicsPauseSnapshot,
)
from fastsim.api.services import EventPublishService
from fastsim.control import ControlContext
from fastsim.plugins import PluginContractError, PluginRuntimeContext


@dataclass(frozen=True, slots=True)
class InferencePauseStatus:
    active: bool
    acquisitions: int
    executions: int
    releases: int
    verified_observations: int
    alignments: int
    alignment_steps: int
    last_generation: int | None
    last_tick: int | None
    last_sim_time_s: float | None
    last_error: str | None


class PausedInferenceCoordinator:
    """Bind model requests to held observations and native chunk boundaries."""

    def __init__(self, service: PhysicsPauseService, publisher: EventPublishService) -> None:
        if not isinstance(service, PhysicsPauseService) or service.service_id != PHYSICS_PAUSE_SERVICE_ID:
            raise PluginContractError("native-paused Host requires fastsim.physics.pause@1")
        if not isinstance(publisher, EventPublishService):
            raise PluginContractError("native-paused Host requires the public event publisher")
        self._service = service
        self._publisher = publisher
        self._lease: PhysicsPauseLease | None = None
        self._boundary: PhysicsPauseSnapshot | None = None
        self._acquisitions = self._executions = self._releases = self._verified = 0
        self._alignments = self._alignment_steps = 0
        self._last_error: str | None = None

    @classmethod
    def from_context(cls, context: PluginRuntimeContext) -> PausedInferenceCoordinator:
        return cls(context.services.require(PHYSICS_PAUSE_SERVICE_KEY), context.services.require("event.publish"))  # type: ignore[arg-type]

    @property
    def status(self) -> InferencePauseStatus:
        boundary = self._boundary
        return InferencePauseStatus(
            self._lease is not None,
            self._acquisitions,
            self._executions,
            self._releases,
            self._verified,
            self._alignments,
            self._alignment_steps,
            None if boundary is None else boundary.generation,
            None if boundary is None else boundary.tick,
            None if boundary is None else boundary.sim_time_s,
            self._last_error,
        )

    def _publish(self, stage: str, **details: object) -> None:
        self._publisher.publish(
            "model.inference.pause",
            {
                "schema": "fastsim-model-inference-pause/1",
                "stage": stage,
                **asdict(self.status),
                **details,
            },
        )

    async def acquire(self, channels: tuple[str, ...], *, generation: int, timeout_s: float) -> None:
        if self._lease is not None:
            if self._lease.generation == generation:
                return
            await self.release()
        self._lease = await self._service.acquire(channels, generation=generation, timeout_s=timeout_s)
        self._acquisitions += 1
        self._boundary = await self._service.snapshot(self._lease)
        self._publish("acquired")

    async def align(self, *, timeout_s: float) -> None:
        """Explicitly prepare observations; only this stage may warm up ticks."""
        lease = self._required_lease()
        before = await self._service.snapshot(lease)
        self._publish("aligning", before_tick=before.tick, before_sim_time_s=before.sim_time_s)
        after = await self._service.align(lease, timeout_s=timeout_s)
        if (after.run_id, after.generation) != (before.run_id, before.generation) or after.tick < before.tick:
            raise RuntimeError("physics observation alignment changed run or generation")
        self._boundary = after
        self._alignments += 1
        self._alignment_steps += after.tick - before.tick
        self._publish(
            "aligned",
            before_tick=before.tick,
            after_tick=after.tick,
            before_sim_time_s=before.sim_time_s,
            after_sim_time_s=after.sim_time_s,
            alignment_steps_this_cycle=after.tick - before.tick,
        )

    async def validate(self, context: ControlContext, *, stage: str = "verified") -> None:
        lease = self._required_lease()
        snapshot = await self._service.snapshot(lease)
        expected = (snapshot.run_id, snapshot.generation, snapshot.tick, snapshot.sim_time_s)
        actual = (context.run_id, context.generation, context.observation.sim_tick, context.observation.sim_time_s)
        if actual != expected:
            self._last_error = "physics_pause_observation_mismatch"
            self._publish("failed", actual_tick=context.observation.sim_tick, expected_tick=snapshot.tick)
            raise RuntimeError("model observation differs from its native paused physics boundary")
        self._boundary = snapshot
        self._verified += 1
        self._publish(stage)

    async def execute(self, session_id: str, chunk_id: str, *, timeout_s: float) -> None:
        self._publish("executing", chunk_id=chunk_id)
        self._boundary = await self._service.execute(self._required_lease(), session_id, chunk_id, timeout_s=timeout_s)
        self._executions += 1
        self._publish("boundary", chunk_id=chunk_id)

    async def release(self) -> None:
        lease = self._lease
        if lease is None:
            return
        # Shield the native release from caller cancellation. Core also revokes
        # owned leases on plugin shutdown/reset, covering abrupt lifecycle exits.
        task = asyncio.create_task(self._service.release(lease))
        try:
            await asyncio.wait_for(asyncio.shield(task), 5.0)
        except asyncio.CancelledError:
            await asyncio.wait_for(asyncio.shield(task), 5.0)
            self._lease = None
            self._releases += 1
            self._publish("released")
            raise
        except BaseException as error:
            self._last_error = f"pause_release:{type(error).__name__}"
            raise
        self._lease = None
        self._releases += 1
        self._publish("released")

    def _required_lease(self) -> PhysicsPauseLease:
        if self._lease is None:
            raise RuntimeError("inference has no active native pause lease")
        return self._lease
