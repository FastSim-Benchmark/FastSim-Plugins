"""One expiring public Core observation ID for all Server performance readers."""

from __future__ import annotations

import asyncio
import uuid
from contextlib import suppress

from .performance import PerformanceCollector


class PerformanceObservationUnsupported(RuntimeError):
    pass


class PerformanceObservation:
    """Renew Core leases without polling or a permanently running task.

    Core renewal is an owner-loop deadline update; only first/last demand changes
    the provider. An expired Server timer cannot revoke a newer renewal.
    """

    def __init__(self, collector: PerformanceCollector, *, timeout_s: float) -> None:
        self.collector = collector
        self.observer_id = f"server_{uuid.uuid4().hex}"
        self.timeout_s = timeout_s
        self._application: object | None = None
        self._lock = asyncio.Lock()
        self._serial = 0
        self._closed = False
        self._tasks: set[asyncio.Task[None]] = set()
        collector.on_expire = self._expired

    async def renew(self, application: object, *, encoder_enabled: bool) -> int:
        async with self._lock:
            if self._closed:
                raise PerformanceObservationUnsupported("performance_observation_closed")
            observe = getattr(application, "observe_performance", None)
            stop = getattr(application, "stop_performance_observation", None)
            if not callable(observe) or not callable(stop) or not callable(getattr(application, "performance", None)):
                await self._release()
                raise PerformanceObservationUnsupported("performance_observation_unsupported")
            if self._application is not None and self._application is not application:
                await self._release()
            # Retain the candidate before awaiting: a timed-out/failed admission
            # may already have registered an ID and must be explicitly revoked.
            self._application = application
            try:
                async with asyncio.timeout(self.timeout_s):
                    await observe(self.observer_id, lease_seconds=5.0, timeout=self.timeout_s)
            except BaseException:
                await self._release()
                raise
            self._serial += 1
            self.collector.demand(encoder_enabled=encoder_enabled)
            return self._serial

    def _expired(self) -> None:
        if self._application is None or self._closed:
            return
        task = asyncio.create_task(self._expire(self._serial), name="fastsim-performance:release")
        self._tasks.add(task)
        task.add_done_callback(self._tasks.discard)

    async def _expire(self, serial: int) -> None:
        async with self._lock:
            if serial == self._serial:
                await self._release()

    async def release(self, *, expected_serial: int | None = None) -> None:
        if self._application is None and not self.collector.active:
            return
        async with self._lock:
            if expected_serial is None or expected_serial == self._serial:
                await self._release()

    async def _release(self) -> None:
        self._serial += 1
        self.collector._deactivate()
        application, self._application = self._application, None
        stop = getattr(application, "stop_performance_observation", None)
        if callable(stop):
            # A terminal Run may already have revoked all IDs. Core's own lease
            # expiry remains a fail-safe even if its event loop is unavailable.
            with suppress(Exception):
                async with asyncio.timeout(self.timeout_s):
                    await stop(self.observer_id, timeout=self.timeout_s)

    async def close(self) -> None:
        self._closed = True
        await self.release()
        self.collector.close()
        if self._tasks:
            await asyncio.gather(*tuple(self._tasks), return_exceptions=True)
