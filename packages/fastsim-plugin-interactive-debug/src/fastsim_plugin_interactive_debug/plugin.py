"""Demand-activated managed observer for an in-run debug session."""

from __future__ import annotations

import asyncio
import time
from collections import deque
from collections.abc import Mapping
from contextlib import suppress
from types import MappingProxyType
from typing import Any, cast

from fastsim.api.recording import RunCompletionRequest
from fastsim.api.scene import SceneQuery
from fastsim.plugins import (
    PluginBinding,
    PluginContractError,
    PluginRuntimeContext,
    PluginServiceUnavailableError,
    PluginStopReason,
)

from ._contract import PLUGIN_ID, PLUGIN_VERSION
from .config import InteractiveDebugConfig, parse_config
from .errors import DebugActionRejectedError, DebugCapabilityUnavailableError, InteractiveDebugError
from .expressions import breakpoint_matches, evaluate_watches, freeze_debug_value, missing_sentinel
from .inspection import (
    entity_inspection,
    scene_document,
    scene_metadata_document,
    scene_query_for_entity,
    scene_watch_plan,
)
from .model import (
    BreakpointAction,
    BreakpointHit,
    BreakpointOperator,
    DebugHistoryRecord,
    DebugLifecycle,
    DebugStatus,
    EntityInspection,
    WatchResult,
)

_SERVICE_IDS = {
    "event.publish": "fastsim.event.publish@1",
    "event.subscribe": "fastsim.event.subscribe@1",
    "run.info": "fastsim.run.info@1",
    "run.lifecycle": "fastsim.run.lifecycle@1",
    "scene.query": "fastsim.scene.query@3",
}


class InteractiveDebugPlugin:
    """Observe bounded public state without acquiring simulation authority."""

    def __init__(self, binding: PluginBinding) -> None:
        if not isinstance(binding, PluginBinding):
            raise PluginContractError("Interactive Debug plugin requires a canonical PluginBinding")
        if (binding.plugin_id, binding.plugin_version, binding.role) != (
            PLUGIN_ID,
            PLUGIN_VERSION,
            "interface",
        ):
            raise PluginContractError("Interactive Debug binding does not match its component contract")
        self._binding = binding
        self._config: InteractiveDebugConfig = parse_config(binding.config)
        self._context: PluginRuntimeContext | None = None
        self._services: dict[str, Any] = {}
        self._subscriptions: list[Any] = []
        self._tasks: list[asyncio.Task[None]] = []
        self._events: deque[DebugHistoryRecord] = deque(maxlen=self._config.history.events)
        self._states: deque[DebugHistoryRecord] = deque(maxlen=self._config.history.states)
        self._hits: deque[BreakpointHit] = deque(maxlen=self._config.history.breakpoint_hits)
        self._watch_results: tuple[WatchResult, ...] = ()
        self._previous_values: dict[str, object] = {}
        self._active_breakpoints: dict[str, bool] = {}
        self._run_info: Mapping[str, object] | None = None
        self._last_scene: Mapping[str, object] | None = None
        self._last_lifecycle: Mapping[str, object] | None = None
        self._scene_query: SceneQuery | None = None
        self._scene_metadata_only = False
        self._scene_subscription: Any | None = None
        self._scene_catalog: object | None = None
        self._scene_catalog_stamp: tuple[int, int, str, SceneQuery | None] | None = None
        self._application_state: str | None = None
        self._runtime_state: str | None = None
        self._lifecycle = DebugLifecycle.CREATED
        self._sequence = 0
        self._completion_sequence = 0
        self._last_error: str | None = None
        self._stop_lock = asyncio.Lock()

    @property
    def status(self) -> DebugStatus:
        run_info = self._run_info or {}
        lifecycle = self._last_lifecycle or {}
        scene = self._last_scene or {}
        runtime = lifecycle.get("runtime")
        runtime_mapping = runtime if isinstance(runtime, Mapping) else lifecycle
        runtime_generation = runtime_mapping.get("generation")
        runtime_tick = runtime_mapping.get("tick")
        runtime_time = runtime_mapping.get("sim_time_seconds")
        committed = lifecycle.get("committed")
        committed_mapping = committed if isinstance(committed, Mapping) else {}
        capabilities = set(self._services)
        if "scene.query" in capabilities:
            capabilities.update({"inspect.articulation", "inspect.object", "inspect.robot", "watches"})
        if "run.lifecycle" in capabilities:
            capabilities.add("run.request_completion")
        return DebugStatus(
            lifecycle=self._lifecycle,
            enabled=self._config.enabled,
            run_id=_optional_string(run_info.get("run_id")),
            plan_digest=_optional_string(run_info.get("plan_digest")),
            application_state=self._application_state,
            runtime_state=self._runtime_state,
            generation=_first_int(scene.get("generation"), committed_mapping.get("generation"), runtime_generation),
            tick=_first_int(scene.get("tick"), committed_mapping.get("sim_tick"), runtime_tick),
            sim_time_s=_first_float(
                scene.get("sim_time_s"),
                committed_mapping.get("sim_time_s"),
                runtime_time,
            ),
            monitoring=any(not task.done() for task in self._tasks),
            capabilities=tuple(sorted(capabilities, key=str.encode)),
            limitations=(
                "managed plugins cannot pause, resume, single-step, or reset the FastSim runtime",
                "managed plugins cannot request camera RGB frames or screenshots",
                "conditional breakpoints notify only; use InteractiveDebugSession for automatic pause",
                "semantic grasp/place actions and backend-native handles are intentionally unavailable",
            ),
            watches=self._watch_results,
            breakpoint_hits=tuple(self._hits),
            event_history_size=len(self._events),
            state_history_size=len(self._states),
            last_error=self._last_error,
        )

    @property
    def event_history(self) -> tuple[DebugHistoryRecord, ...]:
        return tuple(self._events)

    @property
    def state_history(self) -> tuple[DebugHistoryRecord, ...]:
        return tuple(self._states)

    async def prepare(self, context: PluginRuntimeContext) -> None:
        if self._lifecycle is not DebugLifecycle.CREATED:
            raise PluginContractError("Interactive Debug plugin was already prepared")
        if not isinstance(context, PluginRuntimeContext) or context.binding != self._binding:
            raise PluginContractError("Interactive Debug runtime context differs from the factory binding")
        self._context = context
        if not self._config.enabled:
            # The disabled path intentionally performs no service lookup, query,
            # subscription, publication, callback registration, or task creation.
            self._lifecycle = DebugLifecycle.PREPARED
            return
        if any(item.action is BreakpointAction.PAUSE and item.enabled for item in self._config.breakpoints):
            raise DebugCapabilityUnavailableError(
                "runtime.pause",
                "managed plugin breakpoints cannot pause FastSim; configure action: notify or use "
                "InteractiveDebugSession",
            )

        run_info_service = self._require("run.info")
        self._run_info = _mapping_value(run_info_service.get(), "run.info")
        streams = self._config.streams
        if streams.lifecycle:
            lifecycle = self._require("run.lifecycle")
            subscription = lifecycle.subscribe(
                capacity=streams.queue_capacity,
                max_item_bytes=streams.max_item_bytes,
                replay_history=True,
                from_record_sequence=1,
            )
            self._subscriptions.append(subscription)
            self._last_lifecycle = _mapping_value(lifecycle.snapshot, "run.lifecycle snapshot")
            self._application_state = _enum_text(
                self._last_lifecycle.get("application_state", self._last_lifecycle.get("state"))
            )
            initial_runtime = self._last_lifecycle.get("runtime")
            initial_runtime_mapping = initial_runtime if isinstance(initial_runtime, Mapping) else {}
            self._runtime_state = _enum_text(
                self._last_lifecycle.get("runtime_state", initial_runtime_mapping.get("state"))
            )
        if streams.plugin_events:
            events = self._require("event.subscribe")
            subscription = events.subscribe(
                capacity=streams.queue_capacity,
                max_item_bytes=streams.max_item_bytes,
                overload="drop_oldest",
                topics=(),
                replay_history=True,
                from_record_sequence=1,
            )
            self._subscriptions.append(subscription)
        if self._config.breakpoints:
            self._require("event.publish")
        watch_plan = scene_watch_plan(self._config.watches, full_scene=streams.scene)
        if watch_plan.required:
            scene = self._require("scene.query")
            self._scene_query = watch_plan.query
            self._scene_metadata_only = watch_plan.metadata_only
            subscription = scene.subscribe(query=self._scene_query, capacity=streams.queue_capacity)
            self._scene_subscription = subscription
            self._subscriptions.append(subscription)
            self._capture_scene("prepare")
        elif self._config.watches:
            self._evaluate_breakpoints(MappingProxyType({"run": self._run_info, "scene": None}))
        self._lifecycle = DebugLifecycle.PREPARED

    async def start(self) -> None:
        if self._lifecycle is not DebugLifecycle.PREPARED:
            raise PluginContractError("Interactive Debug plugin must be prepared before start")
        if self._config.enabled:
            subscription_index = 0
            if self._config.streams.lifecycle:
                consumer = self._consume_events(self._subscriptions[subscription_index], "lifecycle")
                self._tasks.append(self._task(consumer, "lifecycle"))
                subscription_index += 1
            if self._config.streams.plugin_events:
                consumer = self._consume_events(self._subscriptions[subscription_index], "plugin")
                self._tasks.append(self._task(consumer, "events"))
                subscription_index += 1
            if self._scene_subscription is not None:
                self._tasks.append(self._task(self._consume_scene(self._scene_subscription), "scene"))
        self._lifecycle = DebugLifecycle.STARTED

    async def stop(self, reason: PluginStopReason) -> None:
        if not isinstance(reason, PluginStopReason):
            raise PluginContractError("Interactive Debug stop reason must be canonical")
        async with self._stop_lock:
            if self._lifecycle in {DebugLifecycle.STOPPED, DebugLifecycle.CLOSED}:
                return
            tasks, self._tasks = self._tasks, []
            for task in tasks:
                task.cancel()
            if tasks:
                await asyncio.gather(*tasks, return_exceptions=True)
            subscriptions, self._subscriptions = self._subscriptions, []
            self._scene_subscription = None
            for subscription in subscriptions:
                with suppress(Exception):
                    subscription.close()
            self._lifecycle = DebugLifecycle.STOPPED

    async def close(self) -> None:
        if self._lifecycle is DebugLifecycle.CLOSED:
            return
        if self._lifecycle not in {DebugLifecycle.STOPPED, DebugLifecycle.CREATED}:
            await self.stop(PluginStopReason.RUNTIME_STOPPED)
        self._services.clear()
        self._scene_catalog = None
        self._scene_catalog_stamp = None
        self._context = None
        self._lifecycle = DebugLifecycle.CLOSED

    def inspect_entity(self, entity_id: str) -> EntityInspection:
        return self._inspect(entity_id)

    def inspect_object(self, entity_id: str) -> EntityInspection:
        return self._inspect(entity_id, expected_kind="object")

    def inspect_articulation(self, entity_id: str) -> EntityInspection:
        return self._inspect(entity_id, require_articulation=True)

    def inspect_robot(self, entity_id: str) -> EntityInspection:
        return self._inspect(entity_id, expected_kind="robot", require_articulation=True)

    async def pause(self) -> None:
        self._unavailable_control("runtime.pause")

    async def resume(self) -> None:
        self._unavailable_control("runtime.resume")

    async def single_step(self) -> None:
        self._unavailable_control("runtime.single_step")

    async def reset(self) -> None:
        self._unavailable_control("runtime.reset")

    async def request_screenshot(self, _entity_id: str) -> None:
        raise DebugCapabilityUnavailableError(
            "simulation.camera_rgb",
            "managed plugins are not granted simulation.query; use InteractiveDebugSession.request_screenshot",
        )

    def request_run_stop(self, *, confirm: bool = False, reason_code: str = "OPERATOR_DEBUG_STOP") -> object:
        """Request coordinated terminal completion through the public lifecycle service."""

        if confirm is not True:
            raise DebugActionRejectedError(
                "CONFIRMATION_REQUIRED",
                "run completion requires confirm=True",
                capability="run.request_completion",
            )
        if not self._config.enabled:
            raise DebugActionRejectedError("PLUGIN_DISABLED", "interactive debugging is disabled")
        lifecycle = self._services.get("run.lifecycle") or self._require("run.lifecycle")
        self._completion_sequence += 1
        request = RunCompletionRequest(
            request_id=f"interactive-debug-stop-{self._completion_sequence:08d}",
            outcome="cancelled",
            reason_code=reason_code,
            summary={"requested_by": "interactive_debug", "safe_terminal_completion": True},
        )
        receipt = lifecycle.request_completion(request)
        self._append_event("completion_request", freeze_debug_value(receipt))
        return receipt

    def _inspect(
        self,
        entity_id: str,
        *,
        expected_kind: str | None = None,
        require_articulation: bool = False,
    ) -> EntityInspection:
        if not self._config.enabled:
            raise DebugActionRejectedError("PLUGIN_DISABLED", "interactive debugging is disabled")
        scene = self._services.get("scene.query") or self._require("scene.query")
        query = scene_query_for_entity(entity_id)
        return entity_inspection(
            scene.catalog(query),
            scene.state(query),
            entity_id,
            expected_kind=expected_kind,
            require_articulation=require_articulation,
        )

    def _require(self, name: str) -> Any:
        existing = self._services.get(name)
        if existing is not None:
            return existing
        context = self._context
        if context is None:
            raise DebugCapabilityUnavailableError(name, "managed debug plugin has no active runtime context")
        try:
            service = context.services.require(name)
        except PluginServiceUnavailableError:
            raise DebugCapabilityUnavailableError(
                name,
                f"FastSim did not grant optional public service {name!r} to this plugin instance",
            ) from None
        expected = _SERVICE_IDS[name]
        if getattr(service, "service_id", None) != expected:
            raise DebugCapabilityUnavailableError(name, f"public service {name!r} does not match {expected!r}")
        self._services[name] = service
        return service

    def _capture_scene(self, source: str, envelope: Mapping[str, object] | None = None) -> None:
        scene = self._services["scene.query"]
        if self._scene_metadata_only:
            state_or_delta = envelope if envelope is not None else scene.state(self._scene_query)
            document = scene_metadata_document(state_or_delta)
        else:
            catalog, state = self._coherent_scene_values(scene)
            document = scene_document(catalog, state)
        self._last_scene = document
        self._sequence += 1
        self._states.append(
            DebugHistoryRecord(
                sequence=self._sequence,
                source=source,
                captured_monotonic_ns=time.monotonic_ns(),
                generation=_optional_int(document.get("generation")),
                tick=_optional_int(document.get("tick")),
                payload=document,
            )
        )
        self._evaluate_breakpoints(MappingProxyType({"run": self._run_info, "scene": document}))

    def _coherent_scene_values(self, scene: Any) -> tuple[object, object]:
        for _ in range(2):
            state = scene.state(self._scene_query)
            stamp = _scene_state_catalog_stamp(state, self._scene_query)
            if self._scene_catalog is not None and self._scene_catalog_stamp == stamp:
                return self._scene_catalog, state
            catalog = scene.catalog(self._scene_query)
            if _scene_catalog_stamp(catalog, self._scene_query) == stamp:
                self._scene_catalog = catalog
                self._scene_catalog_stamp = stamp
                return catalog, state
            self._scene_catalog = None
            self._scene_catalog_stamp = None
        raise InteractiveDebugError(
            "SCENE_SNAPSHOT_RACE",
            "scene catalog changed repeatedly while the debugger captured committed state",
        )

    def _evaluate_breakpoints(self, document: Mapping[str, object]) -> None:
        self._watch_results = evaluate_watches(self._config.watches, document)
        by_name = {result.name: result for result in self._watch_results}
        scene = document.get("scene")
        scene_mapping = scene if isinstance(scene, Mapping) else {}
        generation = _optional_int(scene_mapping.get("generation"))
        tick = _optional_int(scene_mapping.get("tick"))
        for definition in self._config.breakpoints:
            if not definition.enabled:
                continue
            result = by_name[definition.watch]
            previous = self._previous_values.get(definition.watch, missing_sentinel())
            matches = breakpoint_matches(definition, result, previous)
            active = self._active_breakpoints.get(definition.name, False)
            should_hit = matches and (definition.operator is BreakpointOperator.CHANGED or not active)
            self._active_breakpoints[definition.name] = matches
            if should_hit:
                hit = BreakpointHit(
                    name=definition.name,
                    watch=definition.watch,
                    action=definition.action,
                    captured_monotonic_ns=time.monotonic_ns(),
                    generation=generation,
                    tick=tick,
                    value=result.value,
                )
                self._hits.append(hit)
                self._append_event("breakpoint", freeze_debug_value(hit), generation=generation, tick=tick)
                publisher = self._services["event.publish"]
                publisher.publish(
                    "breakpoint.hit",
                    {
                        "name": definition.name,
                        "watch": definition.watch,
                        "generation": generation,
                        "tick": tick,
                    },
                )
        for result in self._watch_results:
            if result.available:
                self._previous_values[result.name] = result.value

    async def _consume_events(self, subscription: Any, source: str) -> None:
        try:
            while True:
                item = await subscription.get_async()
                payload = freeze_debug_value(item)
                if not isinstance(payload, Mapping):
                    payload = MappingProxyType({"value": payload})
                if source == "lifecycle":
                    self._last_lifecycle = payload
                    runtime_state = _enum_text(payload.get("runtime_state"))
                    if runtime_state is not None:
                        self._runtime_state = runtime_state
                    application_state = _enum_text(payload.get("application_state"))
                    if application_state is not None:
                        self._application_state = application_state
                    elif runtime_state in {"ready", "running", "paused", "stopped", "failed", "closed"}:
                        self._application_state = runtime_state
                generation, tick = _event_stamp(payload)
                self._append_event(source, payload, generation=generation, tick=tick)
        except asyncio.CancelledError:
            raise
        except Exception as error:
            self._background_failure(source, error)
            raise

    async def _consume_scene(self, subscription: Any) -> None:
        try:
            while True:
                delta = await subscription.get_async()
                payload = freeze_debug_value(delta)
                if not isinstance(payload, Mapping):
                    payload = MappingProxyType({"value": payload})
                generation, tick = _event_stamp(payload)
                self._append_event("scene", payload, generation=generation, tick=tick)
                self._capture_scene("scene", payload)
        except asyncio.CancelledError:
            raise
        except Exception as error:
            self._background_failure("scene", error)
            raise

    def _task(self, coroutine: Any, suffix: str) -> asyncio.Task[None]:
        return asyncio.create_task(
            coroutine,
            name=f"fastsim-interactive-debug-{self._binding.instance}-{suffix}",
        )

    def _append_event(
        self,
        source: str,
        payload: object,
        *,
        generation: int | None = None,
        tick: int | None = None,
    ) -> None:
        frozen = payload if isinstance(payload, Mapping) else freeze_debug_value(payload)
        if not isinstance(frozen, Mapping):
            frozen = MappingProxyType({"value": frozen})
        self._sequence += 1
        self._events.append(
            DebugHistoryRecord(
                sequence=self._sequence,
                source=source,
                captured_monotonic_ns=time.monotonic_ns(),
                generation=generation,
                tick=tick,
                payload=frozen,
            )
        )

    def _background_failure(self, source: str, error: BaseException) -> None:
        self._last_error = _error_text(error)
        self._lifecycle = DebugLifecycle.FAILED
        self._append_event("error", MappingProxyType({"source": source, "message": self._last_error}))

    def _unavailable_control(self, capability: str) -> None:
        raise DebugCapabilityUnavailableError(
            capability,
            f"managed plugins are not granted {capability}; use InteractiveDebugSession with FastSimApplication",
        )


def _mapping_value(value: object, label: str) -> Mapping[str, object]:
    frozen = freeze_debug_value(value)
    if not isinstance(frozen, Mapping):
        raise InteractiveDebugError("SERVICE_CONTRACT_INVALID", f"{label} did not return a public mapping value")
    return frozen


def _event_stamp(value: Mapping[str, object]) -> tuple[int | None, int | None]:
    generation = _optional_int(value.get("generation"))
    tick = _first_int(value.get("sim_tick"), value.get("tick"))
    committed = value.get("committed")
    if isinstance(committed, Mapping):
        generation = generation if generation is not None else _optional_int(committed.get("generation"))
        tick = tick if tick is not None else _first_int(committed.get("sim_tick"), committed.get("tick"))
    return generation, tick


def _scene_state_catalog_stamp(value: object, query: SceneQuery | None) -> tuple[int, int, str, SceneQuery | None]:
    return _catalog_stamp_values(
        getattr(value, "generation", None),
        getattr(value, "catalog_revision", None),
        getattr(value, "catalog_content_sha256", None),
        query,
    )


def _scene_catalog_stamp(value: object, query: SceneQuery | None) -> tuple[int, int, str, SceneQuery | None]:
    return _catalog_stamp_values(
        getattr(value, "generation", None),
        getattr(value, "catalog_revision", None),
        getattr(value, "content_sha256", None),
        query,
    )


def _catalog_stamp_values(
    generation: object,
    revision: object,
    digest: object,
    query: SceneQuery | None,
) -> tuple[int, int, str, SceneQuery | None]:
    if type(generation) is not int or type(revision) is not int or type(digest) is not str:
        raise InteractiveDebugError("SCENE_CONTRACT_INVALID", "scene catalog stamp is invalid")
    return generation, revision, digest, query


def _optional_string(value: object) -> str | None:
    return value if type(value) is str else None


def _optional_int(value: object) -> int | None:
    return value if type(value) is int else None


def _first_int(*values: object) -> int | None:
    return next((value for value in values if type(value) is int), None)


def _first_float(*values: object) -> float | None:
    value = next((value for value in values if type(value) in {int, float}), None)
    return float(cast(int | float, value)) if value is not None else None


def _enum_text(value: object) -> str | None:
    if type(value) is str:
        return value
    enum_value = getattr(value, "value", None)
    return enum_value if type(enum_value) is str else None


def _error_text(error: BaseException) -> str:
    try:
        return f"{type(error).__name__}: {error!s}"[:1024]
    except Exception:
        return "Exception: <unprintable>"


__all__ = ("InteractiveDebugPlugin",)
