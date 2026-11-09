"""Opt-in coherent arm planning through Core's public native pause lease."""
from __future__ import annotations

import asyncio
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from typing import TYPE_CHECKING

from fastsim.plugins import PluginContractError

if TYPE_CHECKING:
    from fastsim.api.physics_pause import PhysicsPauseLease


class PlanningPause:
    def __init__(self, service: object) -> None:
        try:
            from fastsim.api.physics_pause import PHYSICS_PAUSE_SERVICE_ID, PhysicsPauseService
        except ImportError as error:
            raise PluginContractError(
                "pause_during_arm_planning requires Core physics.pause@1 support"
            ) from error
        if not isinstance(service, PhysicsPauseService) or service.service_id != PHYSICS_PAUSE_SERVICE_ID:
            raise PluginContractError("pause_during_arm_planning requires fastsim.physics.pause@1")
        self.service = service
        self.lease: PhysicsPauseLease | None = None

    @asynccontextmanager
    async def hold(self, timeout_s: float) -> AsyncIterator[None]:
        if self.lease is not None:
            raise PluginContractError("paused arm planning requires sequential motions")
        lease = await self.service.acquire((), timeout_s=timeout_s)
        self.lease = lease
        try:
            yield
        finally:
            task = asyncio.create_task(self.service.release(lease))
            try:
                await asyncio.wait_for(asyncio.shield(task), 5.0)
            except asyncio.CancelledError:
                await asyncio.wait_for(asyncio.shield(task), 5.0)
                raise
            finally:
                self.lease = None

    async def execute(self, session_id: str, chunk_id: str, timeout_s: float) -> None:
        if self.lease is None:
            raise PluginContractError("paused arm submission has no active planning lease")
        await self.service.execute(self.lease, session_id, chunk_id, timeout_s=timeout_s)
