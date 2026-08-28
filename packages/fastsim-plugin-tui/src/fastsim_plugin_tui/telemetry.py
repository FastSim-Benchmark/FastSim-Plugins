"""Realtime-first, view-demanded FastSim terminal telemetry."""

from __future__ import annotations

import asyncio
from collections import deque
from collections.abc import Awaitable, Callable, Mapping
from contextlib import suppress
from dataclasses import replace
from time import monotonic
from typing import Protocol

from .client import FastSimHttpClient
from .errors import ClientFailure
from .models import ConsoleSnapshot, JsonObject, JsonValue
from .realtime import FastSimRealtimeClient, RealtimeSnapshot


class RealtimeFactory(Protocol):
    def __call__(
        self,
        client: FastSimHttpClient,
        *,
        discovery: JsonObject,
        capabilities: JsonObject,
        slot_generation: int,
    ) -> FastSimRealtimeClient: ...


VIEW_CHANNELS: dict[str, dict[str, JsonObject]] = {
    "dashboard": {
        "state": {"delta": True, "max_hz": 20.0},
        "control_state": {"delta": True, "max_hz": 20.0},
        "metrics": {"delta": True, "max_hz": 1.0},
    },
    "launch": {},
    "scene": {"scene": {"delta": True, "max_hz": 10.0}},
    "camera": {"scene": {"delta": True, "max_hz": 2.0}},
    "control": {
        "control_state": {"delta": True, "max_hz": 20.0},
        "control_applied": {"delta": False, "max_hz": 30.0},
    },
    "plugins": {"plugin": {"delta": True, "max_hz": 4.0}},
    "operations": {"operation": {"delta": True, "max_hz": 4.0}},
    "logs": {"log": {"delta": False, "max_hz": 4.0}},
    "metrics": {"metrics": {"delta": True, "max_hz": 1.0}},
}


class TelemetryService:
    """Own one realtime session and publish one replaceable console snapshot."""

    def __init__(
        self,
        client: FastSimHttpClient,
        *,
        realtime_factory: RealtimeFactory | None = None,
    ) -> None:
        self.client = client
        self._realtime_factory = realtime_factory or self._default_realtime
        self._realtime: FastSimRealtimeClient | None = None
        self._latest = ConsoleSnapshot()
        self._task: asyncio.Task[None] | None = None
        self._stop = asyncio.Event()
        self._refresh = asyncio.Event()
        self._condition = asyncio.Condition()
        self._errors: deque[str] = deque(maxlen=100)
        self._events: deque[JsonObject] = deque(maxlen=client.config.event_history_limit)
        self._logs: deque[JsonObject] = deque(maxlen=client.config.log_history_limit)
        self._applied: deque[JsonObject] = deque(maxlen=client.config.applied_history_limit)
        self._previous_tick: tuple[int, float] | None = None
        self._view = "dashboard"
        self._scene_cache: dict[int, JsonObject] = {}
        self._poll_cycle_failed = False
        self._event_after = 0
        self._log_after = 0

    @property
    def latest(self) -> ConsoleSnapshot:
        return self._latest

    @property
    def running(self) -> bool:
        return self._task is not None and not self._task.done()

    @property
    def active_channels(self) -> frozenset[str]:
        realtime = self._realtime
        return frozenset() if realtime is None else realtime.active_channels

    async def start(self) -> ConsoleSnapshot:
        if self.running:
            return self._latest
        self._stop.clear()
        self._refresh.clear()
        try:
            discovery, capabilities, launch = await self.client.connect()
            generation = _slot_generation({}, launch)
            if self.client.config.transport_mode == "realtime":
                realtime = self._realtime_factory(
                    self.client,
                    discovery=discovery,
                    capabilities=capabilities,
                    slot_generation=generation,
                )
                self._realtime = realtime
                await realtime.start()
                await realtime.set_channels(VIEW_CHANNELS[self._view])
                connection_state = realtime.latest.connection_state
            else:
                connection_state = "compatibility_poll"
            self._latest = replace(
                self._latest,
                connected=True,
                connection_state=connection_state,
                sequence=self._latest.sequence + 1,
                observed_at=monotonic(),
                live={"status": "live"},
                discovery=discovery,
                capabilities=capabilities,
                launch=launch,
            )
            if self.client.config.transport_mode == "realtime":
                self._task = asyncio.create_task(self._run_realtime(), name="fastsim-tui-telemetry")
            else:
                self._task = asyncio.create_task(self._run_poll(), name="fastsim-tui-compatibility-poll")
            return self._latest
        except BaseException:
            active_realtime = self._realtime
            self._realtime = None
            if active_realtime is not None:
                await active_realtime.stop()
            await self.client.close()
            raise

    async def stop(self) -> None:
        task = self._task
        self._task = None
        self._stop.set()
        self._refresh.set()
        realtime = self._realtime
        self._realtime = None
        if realtime is not None:
            await realtime.stop()
        if task is not None:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        await self.client.close()
        self._latest = replace(
            self._latest,
            connected=False,
            connection_state="disconnected",
            sequence=self._latest.sequence + 1,
            observed_at=monotonic(),
        )
        async with self._condition:
            self._condition.notify_all()

    async def set_view(self, view: str) -> None:
        if view not in VIEW_CHANNELS:
            raise ValueError(f"unknown TUI view: {view}")
        self._view = view
        realtime = self._realtime
        if realtime is not None:
            await realtime.set_channels(VIEW_CHANNELS[view])
        else:
            self._refresh.set()

    def refresh_now(self, *, metadata: bool = False) -> None:
        del metadata
        self._refresh.set()

    async def read_control_targets(self) -> JsonObject:
        return await self.client.control_targets()

    async def read_operation(self, operation_id: str) -> JsonObject:
        return await self.client.operation(operation_id)

    async def wait_for_update(self, after_sequence: int, timeout: float | None = None) -> ConsoleSnapshot:
        async def wait() -> ConsoleSnapshot:
            async with self._condition:
                await self._condition.wait_for(lambda: self._latest.sequence > after_sequence or not self.running)
                return self._latest

        if timeout is None:
            return await wait()
        async with asyncio.timeout(timeout):
            return await wait()

    async def _run_realtime(self) -> None:
        realtime = self._realtime
        assert realtime is not None
        sequence = realtime.latest.sequence
        try:
            await self._consume_realtime(realtime.latest)
            while not self._stop.is_set():
                snapshot = await realtime.wait_for_update(sequence)
                sequence = snapshot.sequence
                await self._consume_realtime(snapshot)
        except asyncio.CancelledError:
            raise
        except BaseException as exc:
            self._record_error(f"telemetry stopped: {type(exc).__name__}: {exc}")
            await self._publish(replace(self._latest, connected=False, connection_state="failed"))

    async def _consume_realtime(self, realtime: RealtimeSnapshot) -> None:
        streams = realtime.streams
        run_stream = streams.get("run")
        run = self._latest.run
        launch = self._latest.launch
        if isinstance(run_stream, dict):
            candidate = run_stream.get("run")
            if isinstance(candidate, dict):
                run = candidate
            candidate = run_stream.get("launch")
            if isinstance(candidate, dict):
                launch = candidate
        generation = _slot_generation(run, launch)
        state = _object_stream(streams, "state", self._latest.state)
        control_state = _object_stream(streams, "control_state", self._latest.control_state)
        scene_state = _object_stream(streams, "scene/state", self._latest.scene_state)
        catalog = _object_stream(streams, "scene/catalog", {})
        if catalog:
            self._scene_cache[generation] = catalog
        scene_catalog = self._scene_cache.get(generation, self._latest.scene_catalog)
        scenario = _object_stream(streams, "scene/scenario", self._latest.scenario)
        plugins = _object_stream(streams, "plugin/status", self._latest.plugins)
        metrics = _object_stream(streams, "metrics", self._latest.metrics)
        operations = _object_stream(streams, "operation", self._latest.operations)
        self._consume_event(streams.get("plugin/event"))
        self._consume_log(streams.get("log"))
        self._consume_applied(streams.get("control_applied"))
        for error in realtime.errors:
            self._record_error(error)
        measured = self._measure_tick_rate(state)
        ready_value = run.get("ready")
        ready = "ready" if ready_value is True else "not_ready"
        live = "live" if realtime.connection_state == "connected" else realtime.connection_state
        await self._publish(
            ConsoleSnapshot(
                connected=realtime.connection_state in {"connected", "degraded", "reconnecting"},
                connection_state=realtime.connection_state,
                sequence=self._latest.sequence + 1,
                observed_at=monotonic(),
                live={"status": live},
                ready={"status": ready, "application_opened": run.get("application_opened")},
                discovery=self._latest.discovery,
                capabilities=self._latest.capabilities,
                launch=launch,
                run=run,
                state=state,
                control_state=control_state,
                plugins=plugins,
                operations=operations,
                scene_catalog=scene_catalog,
                scene_state=scene_state,
                scenario=scenario,
                events=tuple(self._events),
                logs=tuple(self._logs),
                metrics=metrics,
                applied_control=tuple(self._applied),
                errors=tuple(self._errors),
                measured_tick_hz=measured,
                stream_sequences={key: value for key, value in realtime.stream_sequences.items()},
            )
        )

    async def _run_poll(self) -> None:
        """Explicit compatibility mode; never selected silently."""

        try:
            while not self._stop.is_set():
                await self._refresh_poll_once()
                self._refresh.clear()
                with suppress(TimeoutError):
                    await asyncio.wait_for(self._refresh.wait(), timeout=self.client.config.poll_interval_s)
        except asyncio.CancelledError:
            raise
        except BaseException as exc:
            self._record_error(f"compatibility poll stopped: {type(exc).__name__}: {exc}")
            await self._publish(replace(self._latest, connected=False, connection_state="failed"))

    async def _refresh_poll_once(self) -> None:
        self._poll_cycle_failed = False
        run = await self._safe("run", self.client.run_info)
        channels = VIEW_CHANNELS[self._view]
        state: JsonObject = {}
        control_state: JsonObject = {}
        metrics: JsonObject = {}
        operations: JsonObject = {}
        plugins: JsonObject = {}
        scene_catalog: JsonObject = {}
        scene_state: JsonObject = {}
        if "state" in channels:
            state = await self._safe("state", self.client.state)
        if "control_state" in channels:
            control_state = await self._safe("control state", self.client.control_state)
        if "metrics" in channels:
            metrics = await self._safe("metrics", self.client.process_metrics)
        if "operation" in channels:
            operations = await self._safe("operations", self.client.operations)
        if "plugin" in channels:
            plugins, events = await asyncio.gather(
                self._safe("plugins", self.client.plugin_status),
                self._safe("plugin events", lambda: self.client.plugin_events(after_sequence=self._event_after)),
            )
            rows = events.get("events")
            if isinstance(rows, list):
                for row in rows:
                    if isinstance(row, dict) and not _contains_identity(self._events, row):
                        self._events.append(row)
            next_after = events.get("next_after_sequence")
            if type(next_after) is int:
                self._event_after = max(self._event_after, next_after)
        if "log" in channels:
            logs = await self._safe("logs", lambda: self.client.logs(after_sequence=self._log_after))
            rows = logs.get("entries")
            if isinstance(rows, list):
                for row in rows:
                    if isinstance(row, dict) and not _contains_identity(self._logs, row):
                        self._logs.append(row)
            next_after = logs.get("next_after_sequence")
            if type(next_after) is int:
                self._log_after = max(self._log_after, next_after)
        if "scene" in channels:
            generation = _slot_generation(run, self._latest.launch)
            cached_catalog = self._scene_cache.get(generation) if generation > 0 else None
            if cached_catalog is None:
                scene_catalog, scene_state = await asyncio.gather(
                    self._safe("scene catalog", self.client.scene_catalog),
                    self._safe("scene state", self.client.scene_state),
                )
                if generation > 0 and scene_catalog:
                    self._scene_cache[generation] = scene_catalog
            else:
                scene_catalog = cached_catalog
                scene_state = await self._safe("scene state", self.client.scene_state)
        await self._publish(
            replace(
                self._latest,
                connected=True,
                connection_state="degraded" if self._poll_cycle_failed else "compatibility_poll",
                sequence=self._latest.sequence + 1,
                observed_at=monotonic(),
                run=run,
                state=state,
                control_state=control_state,
                metrics=metrics,
                operations=operations,
                plugins=plugins,
                scene_catalog=scene_catalog,
                scene_state=scene_state,
                events=tuple(self._events),
                logs=tuple(self._logs),
                measured_tick_hz=self._measure_tick_rate(state),
                errors=tuple(self._errors),
            )
        )

    async def _safe(self, label: str, call: Callable[[], Awaitable[JsonObject]]) -> JsonObject:
        try:
            return await call()
        except ClientFailure as exc:
            self._poll_cycle_failed = True
            self._record_error(f"{label}: {exc}")
            return {}

    def _consume_event(self, value: JsonValue | None) -> None:
        if not isinstance(value, dict):
            return
        rows = value.get("events")
        candidates = rows if isinstance(rows, list) else [value.get("event")]
        for event in candidates:
            if isinstance(event, dict) and not _contains_identity(self._events, event):
                self._events.append(event)

    def _consume_log(self, value: JsonValue | None) -> None:
        if not isinstance(value, dict):
            return
        rows = value.get("entries")
        candidates = rows if isinstance(rows, list) else [value.get("entry")]
        for entry in candidates:
            if isinstance(entry, dict) and not _contains_identity(self._logs, entry):
                self._logs.append(entry)

    def _consume_applied(self, value: JsonValue | None) -> None:
        if not isinstance(value, dict):
            return
        items = value.get("items")
        if isinstance(items, list):
            for item in items:
                if isinstance(item, dict) and not _contains_identity(self._applied, item):
                    self._applied.append(item)

    def _measure_tick_rate(self, state: JsonObject) -> float | None:
        nested = state.get("state")
        source = nested if isinstance(nested, dict) else state
        tick = source.get("tick") if isinstance(source, dict) else None
        now = monotonic()
        if type(tick) is not int:
            self._previous_tick = None
            return None
        previous = self._previous_tick
        self._previous_tick = (tick, now)
        if previous is None or tick < previous[0] or now <= previous[1]:
            return None
        return (tick - previous[0]) / (now - previous[1])

    def _record_error(self, value: str) -> None:
        if not self._errors or self._errors[-1] != value:
            self._errors.append(value)

    async def _publish(self, snapshot: ConsoleSnapshot) -> None:
        self._latest = snapshot
        async with self._condition:
            self._condition.notify_all()

    def _default_realtime(
        self,
        client: FastSimHttpClient,
        *,
        discovery: JsonObject,
        capabilities: JsonObject,
        slot_generation: int,
    ) -> FastSimRealtimeClient:
        return FastSimRealtimeClient(
            client,
            client.config,
            discovery=discovery,
            capabilities=capabilities,
            slot_generation=slot_generation,
        )


def _slot_generation(run: Mapping[str, object], launch: Mapping[str, object]) -> int:
    value = run.get("slot_generation", launch.get("generation", launch.get("slot_generation", 0)))
    return value if type(value) is int and value >= 0 else 0


def _object_stream(
    streams: Mapping[str, JsonValue],
    name: str,
    default: JsonObject,
) -> JsonObject:
    value = streams.get(name)
    return value if isinstance(value, dict) else default


def _contains_identity(values: deque[JsonObject], candidate: JsonObject) -> bool:
    sequence = candidate.get("sequence")
    run_id = candidate.get("run_id")
    if type(sequence) is int:
        return any(value.get("sequence") == sequence and value.get("run_id") == run_id for value in values)
    return candidate in values


__all__ = ("TelemetryService", "VIEW_CHANNELS")
