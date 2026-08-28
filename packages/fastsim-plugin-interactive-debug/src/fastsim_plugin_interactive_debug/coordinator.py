"""Local interactive coordinator over FastSim's public application facade."""

from __future__ import annotations

import asyncio
import hashlib
import inspect
import math
import time
from collections import deque
from collections.abc import Mapping
from contextlib import suppress
from types import MappingProxyType
from typing import Any, cast

from .errors import (
    DebugActionRejectedError,
    DebugCapabilityUnavailableError,
    DebugExpressionError,
    InteractiveDebugError,
)
from .expressions import breakpoint_matches, evaluate_watches, freeze_debug_value, missing_sentinel
from .inspection import (
    SceneWatchPlan,
    entity_inspection,
    scene_document,
    scene_metadata_document,
    scene_query_for_entity,
    scene_watch_plan,
)
from .model import (
    BreakpointAction,
    BreakpointDefinition,
    BreakpointHit,
    BreakpointOperator,
    DebugEvidenceBundle,
    DebugHistoryRecord,
    DebugLifecycle,
    DebugStatus,
    EntityInspection,
    ScreenshotCapture,
    ScreenshotMetadata,
    WatchDefinition,
    WatchResult,
)

_MAX_STEP_COUNT = 10_000


class InteractiveDebugSession:
    """Coordinate one operator-owned ``FastSimApplication`` without backend access.

    The session never takes ownership of the application. :meth:`close` only
    stops its monitor; callers retain responsibility for the application.
    """

    def __init__(
        self,
        application: object,
        *,
        event_history: int = 256,
        state_history: int = 128,
        breakpoint_history: int = 128,
        monitor_interval_s: float = 0.1,
        full_scene_history: bool = False,
    ) -> None:
        if application is None:
            raise TypeError("interactive debug session requires a public FastSim application")
        self._application = application
        self._events: deque[DebugHistoryRecord] = deque(maxlen=_capacity(event_history, "event_history", 65_536))
        self._states: deque[DebugHistoryRecord] = deque(maxlen=_capacity(state_history, "state_history", 16_384))
        self._hits: deque[BreakpointHit] = deque(maxlen=_capacity(breakpoint_history, "breakpoint_history", 16_384))
        self._monitor_interval_s = _interval(monitor_interval_s)
        if type(full_scene_history) is not bool:
            raise TypeError("full_scene_history must be boolean")
        self._full_scene_history = full_scene_history
        self._watches: dict[str, WatchDefinition] = {}
        self._breakpoints: dict[str, BreakpointDefinition] = {}
        self._watch_results: tuple[WatchResult, ...] = ()
        self._previous_values: dict[str, object] = {}
        self._active_breakpoints: dict[str, bool] = {}
        self._last_document: Mapping[str, object] | None = None
        self._last_snapshot: Mapping[str, object] | None = None
        self._scene_catalog: object | None = None
        self._scene_catalog_stamp: tuple[int, int, str, object] | None = None
        self._seen_plugin_events: set[tuple[str, int]] = set()
        self._sequence = 0
        self._lifecycle = DebugLifecycle.CREATED
        self._monitor_task: asyncio.Task[None] | None = None
        self._operation_lock = asyncio.Lock()
        self._last_error: str | None = None

    @property
    def status(self) -> DebugStatus:
        snapshot = self._last_snapshot or {}
        runtime = snapshot.get("runtime")
        runtime_mapping = runtime if isinstance(runtime, Mapping) else {}
        return DebugStatus(
            lifecycle=self._lifecycle,
            enabled=True,
            run_id=_optional_string(snapshot.get("run_id")),
            plan_digest=_optional_string(snapshot.get("plan_digest")),
            application_state=_enum_text(snapshot.get("state")),
            runtime_state=_enum_text(runtime_mapping.get("state")),
            generation=_optional_int(runtime_mapping.get("generation")),
            tick=_optional_int(runtime_mapping.get("tick")),
            sim_time_s=_optional_float(runtime_mapping.get("sim_time_seconds")),
            monitoring=self._monitor_task is not None and not self._monitor_task.done(),
            capabilities=self.capabilities,
            limitations=(
                "breakpoints are evaluated at public snapshot boundaries, not inside a physics tick",
                "semantic grasp/place actions and backend-native handles are intentionally unavailable",
            ),
            watches=self._watch_results,
            breakpoint_hits=tuple(self._hits),
            event_history_size=len(self._events),
            state_history_size=len(self._states),
            last_error=self._last_error,
        )

    @property
    def capabilities(self) -> tuple[str, ...]:
        capabilities = [
            name for name in ("pause", "reset", "resume", "single_step", "stop") if _callable(self._application, name)
        ]
        if _callable(self._application, "snapshot"):
            capabilities.extend(("evidence.bundle", "status"))
        scene = _safe_attribute(self._application, "scene")
        if scene is not None and _callable(scene, "catalog") and _callable(scene, "state"):
            capabilities.extend(("inspect.articulation", "inspect.object", "inspect.robot", "watches"))
        if _callable(self._application, "camera_rgb"):
            capabilities.append("screenshot.rgb")
        if _callable(self._application, "plugin_events"):
            capabilities.append("events.plugin")
        return tuple(sorted(capabilities, key=str.encode))

    @property
    def event_history(self) -> tuple[DebugHistoryRecord, ...]:
        return tuple(self._events)

    @property
    def state_history(self) -> tuple[DebugHistoryRecord, ...]:
        return tuple(self._states)

    def add_watch(self, name: str, path: str) -> WatchDefinition:
        watch = WatchDefinition(name=name, path=path)
        self._watches[name] = watch
        self._watches = dict(sorted(self._watches.items(), key=lambda item: item[0].encode()))
        return watch

    def remove_watch(self, name: str) -> bool:
        if any(item.watch == name for item in self._breakpoints.values()):
            raise DebugActionRejectedError(
                "WATCH_IN_USE",
                f"watch {name!r} is still referenced by a breakpoint",
            )
        return self._watches.pop(name, None) is not None

    def add_breakpoint(
        self,
        name: str,
        *,
        watch: str,
        operator: BreakpointOperator | str,
        expected: object = None,
        action: BreakpointAction | str = BreakpointAction.PAUSE,
        enabled: bool = True,
    ) -> BreakpointDefinition:
        if watch not in self._watches:
            raise DebugExpressionError("WATCH_NOT_FOUND", f"breakpoint references unknown watch {watch!r}")
        try:
            canonical_operator = operator if type(operator) is BreakpointOperator else BreakpointOperator(operator)
            canonical_action = action if type(action) is BreakpointAction else BreakpointAction(action)
        except (TypeError, ValueError):
            raise DebugExpressionError("INVALID_BREAKPOINT", "breakpoint operator or action is invalid") from None
        definition = BreakpointDefinition(
            name=name,
            watch=watch,
            operator=canonical_operator,
            expected=freeze_debug_value(expected),
            action=canonical_action,
            enabled=enabled,
        )
        self._breakpoints[name] = definition
        self._breakpoints = dict(sorted(self._breakpoints.items(), key=lambda item: item[0].encode()))
        return definition

    def remove_breakpoint(self, name: str) -> bool:
        self._active_breakpoints.pop(name, None)
        return self._breakpoints.pop(name, None) is not None

    async def attach(self) -> DebugStatus:
        """Capture the first coherent public snapshot without starting physics."""

        return await self.refresh(source="attach")

    async def refresh(self, *, source: str = "manual") -> DebugStatus:
        if self._lifecycle is DebugLifecycle.CLOSED:
            raise DebugActionRejectedError("SESSION_CLOSED", "interactive debug session is closed")
        async with self._operation_lock:
            await self._capture(source=source, allow_breakpoint_pause=True)
            if self._lifecycle is DebugLifecycle.CREATED:
                self._lifecycle = DebugLifecycle.PREPARED
            return self.status

    async def pause(self, timeout: float | None = None) -> DebugStatus:
        return await self._lifecycle_action("pause", timeout=timeout)

    async def resume(self, timeout: float | None = None) -> DebugStatus:
        return await self._lifecycle_action("resume", timeout=timeout)

    async def step(self, count: int = 1, timeout: float | None = None) -> DebugStatus:
        if type(count) is not int or not 1 <= count <= _MAX_STEP_COUNT:
            raise DebugActionRejectedError(
                "INVALID_STEP_COUNT",
                f"step count must be an exact integer in [1,{_MAX_STEP_COUNT}]",
            )
        async with self._operation_lock:
            for _ in range(count):
                await self._invoke("single_step", timeout=timeout)
                hit = await self._capture(source="single_step", allow_breakpoint_pause=True)
                if hit:
                    break
            if self._lifecycle is DebugLifecycle.CREATED:
                self._lifecycle = DebugLifecycle.PREPARED
            return self.status

    async def reset(self, *, confirm: bool = False, timeout: float | None = None) -> DebugStatus:
        if confirm is not True:
            raise DebugActionRejectedError(
                "CONFIRMATION_REQUIRED",
                "reset requires confirm=True because it replaces the current simulation generation",
                capability="reset",
            )
        self._active_breakpoints.clear()
        self._previous_values.clear()
        self._scene_catalog = None
        self._scene_catalog_stamp = None
        return await self._lifecycle_action("reset", timeout=timeout)

    async def stop(self, *, confirm: bool = False, timeout: float | None = None) -> DebugStatus:
        if confirm is not True:
            raise DebugActionRejectedError(
                "CONFIRMATION_REQUIRED",
                "stop requires confirm=True because it tears down the live Run",
                capability="stop",
            )
        await self.stop_monitoring()
        return await self._lifecycle_action("stop", timeout=timeout)

    async def start_monitoring(self, *, interval_s: float | None = None) -> DebugStatus:
        if self._lifecycle is DebugLifecycle.CLOSED:
            raise DebugActionRejectedError("SESSION_CLOSED", "interactive debug session is closed")
        if self._monitor_task is not None and not self._monitor_task.done():
            return self.status
        if interval_s is not None:
            self._monitor_interval_s = _interval(interval_s)
        await self.refresh(source="monitor_start")
        self._monitor_task = asyncio.create_task(self._monitor(), name="fastsim-interactive-debug-monitor")
        self._lifecycle = DebugLifecycle.STARTED
        return self.status

    async def stop_monitoring(self) -> DebugStatus:
        task = self._monitor_task
        self._monitor_task = None
        if task is not None:
            task.cancel()
            with suppress(asyncio.CancelledError):
                await task
        if self._lifecycle is DebugLifecycle.STARTED:
            self._lifecycle = DebugLifecycle.PREPARED
        return self.status

    async def inspect_entity(self, entity_id: str) -> EntityInspection:
        return await self._inspect(entity_id)

    async def inspect_object(self, entity_id: str) -> EntityInspection:
        return await self._inspect(entity_id, expected_kind="object")

    async def inspect_articulation(self, entity_id: str) -> EntityInspection:
        return await self._inspect(entity_id, require_articulation=True)

    async def inspect_robot(self, entity_id: str) -> EntityInspection:
        return await self._inspect(entity_id, expected_kind="robot", require_articulation=True)

    async def request_screenshot(
        self,
        entity_id: str,
        *,
        timeout: float | None = None,
    ) -> ScreenshotCapture:
        frame = await self._invoke("camera_rgb", entity_id, timeout=timeout)
        fields = {
            "run_id": _safe_attribute(frame, "run_id"),
            "entity_id": _safe_attribute(frame, "entity_id"),
            "width": _safe_attribute(frame, "width_px"),
            "height": _safe_attribute(frame, "height_px"),
            "generation": _safe_attribute(frame, "generation"),
            "tick": _safe_attribute(frame, "sim_tick"),
            "sim_time_s": _safe_attribute(frame, "sim_time_s"),
            "data": _safe_attribute(frame, "data"),
            "dtype": _safe_attribute(frame, "dtype"),
            "encoding": _safe_attribute(frame, "encoding"),
        }
        if (
            type(fields["entity_id"]) is not str
            or type(fields["width"]) is not int
            or type(fields["height"]) is not int
            or type(fields["generation"]) is not int
            or type(fields["tick"]) is not int
            or type(fields["data"]) is not bytes
            or fields["dtype"] != "uint8"
            or fields["encoding"] != "rgb24"
        ):
            raise InteractiveDebugError("SCREENSHOT_CONTRACT_INVALID", "camera_rgb returned an invalid public frame")
        data = fields["data"]
        width = fields["width"]
        height = fields["height"]
        generation = fields["generation"]
        tick = fields["tick"]
        entity_id_value = fields["entity_id"]
        expected_length = width * height * 3
        if len(data) != expected_length:
            raise InteractiveDebugError(
                "SCREENSHOT_CONTRACT_INVALID",
                "camera_rgb byte length differs from its RGB24 dimensions",
            )
        metadata = ScreenshotMetadata(
            run_id=fields["run_id"] if type(fields["run_id"]) is str else None,
            entity_id=entity_id_value,
            width=width,
            height=height,
            generation=generation,
            tick=tick,
            sim_time_s=_optional_float(fields["sim_time_s"]),
            media_type="application/octet-stream; encoding=rgb24",
            byte_length=len(data),
            sha256=hashlib.sha256(data).hexdigest(),
        )
        self._append_event("screenshot", freeze_debug_value(metadata))
        return ScreenshotCapture(metadata=metadata, rgb24=data)

    async def capture_evidence(
        self,
        *,
        camera_entity_id: str | None = None,
    ) -> DebugEvidenceBundle:
        """Capture state, watches, breakpoints, histories and an optional RGB frame."""

        await self.refresh(source="evidence")
        screenshot = None
        if camera_entity_id is not None:
            if type(camera_entity_id) is not str or not camera_entity_id:
                raise DebugActionRejectedError(
                    "INVALID_CAMERA_ENTITY",
                    "camera_entity_id must be non-empty text when provided",
                )
            screenshot = await self.request_screenshot(camera_entity_id)
        return DebugEvidenceBundle(
            captured_monotonic_ns=time.monotonic_ns(),
            status=self.status,
            watches=self._watch_results,
            breakpoint_hits=tuple(self._hits),
            events=tuple(self._events),
            states=tuple(self._states),
            screenshot=screenshot,
        )

    async def close(self) -> DebugStatus:
        if self._lifecycle is DebugLifecycle.CLOSED:
            return self.status
        await self.stop_monitoring()
        self._scene_catalog = None
        self._scene_catalog_stamp = None
        self._lifecycle = DebugLifecycle.CLOSED
        return self.status

    async def __aenter__(self) -> InteractiveDebugSession:
        await self.attach()
        return self

    async def __aexit__(self, *_: object) -> None:
        await self.close()

    async def _lifecycle_action(self, action: str, *, timeout: float | None) -> DebugStatus:
        async with self._operation_lock:
            result = await self._invoke(action, timeout=timeout)
            if action == "stop":
                frozen = freeze_debug_value(result)
                if not isinstance(frozen, Mapping):
                    raise InteractiveDebugError(
                        "SNAPSHOT_CONTRACT_INVALID",
                        "application stop must return a public ApplicationSnapshot",
                    )
                self._last_snapshot = frozen
                previous_scene = self._last_document.get("scene") if self._last_document is not None else None
                document = MappingProxyType({"application": frozen, "scene": previous_scene})
                self._last_document = document
                generation, tick = _document_stamp(document)
                self._append_state("stop", document, generation=generation, tick=tick)
                if self._lifecycle is DebugLifecycle.CREATED:
                    self._lifecycle = DebugLifecycle.PREPARED
                return self.status
            await self._capture(source=action, allow_breakpoint_pause=action != "pause")
            if self._lifecycle is DebugLifecycle.CREATED:
                self._lifecycle = DebugLifecycle.PREPARED
            return self.status

    async def _capture(self, *, source: str, allow_breakpoint_pause: bool) -> bool:
        snapshot = await self._invoke("snapshot")
        frozen_snapshot = freeze_debug_value(snapshot)
        if not isinstance(frozen_snapshot, Mapping):
            raise InteractiveDebugError("SNAPSHOT_CONTRACT_INVALID", "application snapshot must be a public dataclass")
        self._last_snapshot = frozen_snapshot

        scene_value: object = None
        scene_client = _safe_attribute(self._application, "scene")
        watch_plan = scene_watch_plan(tuple(self._watches.values()), full_scene=self._full_scene_history)
        if (
            watch_plan.required
            and scene_client is not None
            and _callable(scene_client, "catalog")
            and _callable(scene_client, "state")
        ):
            scene_value = await self._capture_scene(scene_client, watch_plan)
        document = MappingProxyType({"application": frozen_snapshot, "scene": scene_value})
        self._last_document = document
        generation, tick = _document_stamp(document)
        self._append_state(source, document, generation=generation, tick=tick)
        await self._collect_plugin_events()
        hit = await self._evaluate_breakpoints(document, allow_pause=allow_breakpoint_pause)
        self._last_error = None
        return hit

    async def _capture_scene(self, scene_client: object, plan: SceneWatchPlan) -> Mapping[str, object]:
        state_method = _safe_attribute(scene_client, "state")
        assert callable(state_method)
        if plan.metadata_only:
            state = await _maybe_await(state_method(plan.query))
            return scene_metadata_document(state)
        catalog_method = _safe_attribute(scene_client, "catalog")
        assert callable(catalog_method)
        for _ in range(2):
            state = await _maybe_await(state_method(plan.query))
            stamp = _scene_state_catalog_stamp(state, plan.query)
            if self._scene_catalog is not None and self._scene_catalog_stamp == stamp:
                return scene_document(self._scene_catalog, state)
            catalog = await _maybe_await(catalog_method(plan.query))
            if _scene_catalog_stamp(catalog, plan.query) == stamp:
                self._scene_catalog = catalog
                self._scene_catalog_stamp = stamp
                return scene_document(catalog, state)
            self._scene_catalog = None
            self._scene_catalog_stamp = None
        raise InteractiveDebugError(
            "SCENE_SNAPSHOT_RACE",
            "scene catalog changed repeatedly while the debugger captured committed state",
        )

    async def _evaluate_breakpoints(self, document: Mapping[str, object], *, allow_pause: bool) -> bool:
        self._watch_results = evaluate_watches(tuple(self._watches.values()), document)
        by_name = {result.name: result for result in self._watch_results}
        generation, tick = _document_stamp(document)
        pause_requested = False
        any_hit = False
        for definition in self._breakpoints.values():
            if not definition.enabled:
                self._active_breakpoints[definition.name] = False
                continue
            result = by_name[definition.watch]
            previous = self._previous_values.get(definition.watch, missing_sentinel())
            matches = breakpoint_matches(definition, result, previous)
            was_active = self._active_breakpoints.get(definition.name, False)
            should_hit = matches and (definition.operator is BreakpointOperator.CHANGED or not was_active)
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
                any_hit = True
                pause_requested = pause_requested or definition.action is BreakpointAction.PAUSE
        for result in self._watch_results:
            if result.available:
                self._previous_values[result.name] = result.value
        application_state = _enum_text(self._last_snapshot.get("state") if self._last_snapshot else None)
        if pause_requested and allow_pause and application_state != "paused":
            paused_snapshot = await self._invoke("pause")
            frozen = freeze_debug_value(paused_snapshot)
            if isinstance(frozen, Mapping):
                self._last_snapshot = frozen
            self._append_event("breakpoint_pause", MappingProxyType({"reason": "conditional_breakpoint"}))
        return any_hit

    async def _collect_plugin_events(self) -> None:
        if not _callable(self._application, "plugin_events"):
            return
        events = await self._invoke("plugin_events")
        if type(events) is not tuple:
            raise InteractiveDebugError("EVENT_CONTRACT_INVALID", "plugin_events must return an immutable tuple")
        for event in events:
            instance = _safe_attribute(event, "instance")
            sequence = _safe_attribute(event, "sequence")
            if type(instance) is not str or type(sequence) is not int:
                raise InteractiveDebugError("EVENT_CONTRACT_INVALID", "plugin event identity is invalid")
            identity = (instance, sequence)
            if identity in self._seen_plugin_events:
                continue
            self._seen_plugin_events.add(identity)
            payload = freeze_debug_value(event)
            assert isinstance(payload, Mapping)
            self._append_event("plugin", payload)
        event_limit = self._events.maxlen or 1
        while len(self._seen_plugin_events) > max(1024, event_limit * 4):
            self._seen_plugin_events.pop()

    async def _inspect(
        self,
        entity_id: str,
        *,
        expected_kind: str | None = None,
        require_articulation: bool = False,
    ) -> EntityInspection:
        scene_client = _safe_attribute(self._application, "scene")
        if scene_client is None or not _callable(scene_client, "catalog") or not _callable(scene_client, "state"):
            raise DebugCapabilityUnavailableError(
                "scene.query",
                "entity inspection requires the public FastSim application scene client",
            )
        query = scene_query_for_entity(entity_id)
        catalog_method = _safe_attribute(scene_client, "catalog")
        state_method = _safe_attribute(scene_client, "state")
        assert callable(catalog_method) and callable(state_method)
        catalog = await _maybe_await(catalog_method(query))
        state = await _maybe_await(state_method(query))
        return entity_inspection(
            catalog,
            state,
            entity_id,
            expected_kind=expected_kind,
            require_articulation=require_articulation,
        )

    async def _invoke(self, capability: str, *args: object, timeout: float | None = None) -> Any:
        method = _safe_attribute(self._application, capability)
        if not callable(method):
            raise DebugCapabilityUnavailableError(capability)
        kwargs = {} if timeout is None else {"timeout": timeout}
        try:
            return await _maybe_await(method(*args, **kwargs))
        except InteractiveDebugError:
            raise
        except (AttributeError, NotImplementedError) as error:
            raise DebugCapabilityUnavailableError(capability, str(error)[:1024]) from None

    async def _monitor(self) -> None:
        try:
            while True:
                try:
                    await self.refresh(source="monitor")
                except asyncio.CancelledError:
                    raise
                except Exception as error:
                    self._last_error = _error_text(error)
                    self._append_event("monitor_error", MappingProxyType({"message": self._last_error}))
                await asyncio.sleep(self._monitor_interval_s)
        finally:
            current = asyncio.current_task()
            if self._monitor_task is current:
                self._monitor_task = None

    def _append_state(
        self,
        source: str,
        payload: Mapping[str, object],
        *,
        generation: int | None,
        tick: int | None,
    ) -> None:
        self._sequence += 1
        self._states.append(
            DebugHistoryRecord(
                sequence=self._sequence,
                source=source,
                captured_monotonic_ns=time.monotonic_ns(),
                generation=generation,
                tick=tick,
                payload=payload,
            )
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


def _capacity(value: object, label: str, maximum: int) -> int:
    if type(value) is not int or not 1 <= value <= maximum:
        raise ValueError(f"{label} must be an exact integer in [1,{maximum}]")
    return value


def _interval(value: object) -> float:
    if type(value) not in {int, float}:
        raise ValueError("monitor_interval_s must be finite and in [0.01,60]")
    numeric = cast(int | float, value)
    result = float(numeric)
    if not math.isfinite(result) or not 0.01 <= result <= 60.0:
        raise ValueError("monitor_interval_s must be finite and in [0.01,60]")
    return result


def _safe_attribute(value: object, name: str) -> object | None:
    try:
        result: object = getattr(value, name)
        return result
    except Exception:
        return None


def _callable(value: object, name: str) -> bool:
    return callable(_safe_attribute(value, name))


async def _maybe_await(value: object) -> Any:
    return await value if inspect.isawaitable(value) else value


def _optional_string(value: object) -> str | None:
    return value if type(value) is str else None


def _optional_int(value: object) -> int | None:
    return value if type(value) is int else None


def _optional_float(value: object) -> float | None:
    if type(value) not in {int, float}:
        return None
    numeric = cast(int | float, value)
    return float(numeric) if math.isfinite(float(numeric)) else None


def _enum_text(value: object) -> str | None:
    if type(value) is str:
        return value
    enum_value = _safe_attribute(value, "value")
    return enum_value if type(enum_value) is str else None


def _document_stamp(document: Mapping[str, object]) -> tuple[int | None, int | None]:
    scene = document.get("scene")
    if isinstance(scene, Mapping):
        return _optional_int(scene.get("generation")), _optional_int(scene.get("tick"))
    application = document.get("application")
    if not isinstance(application, Mapping):
        return None, None
    runtime = application.get("runtime")
    if not isinstance(runtime, Mapping):
        return None, None
    return _optional_int(runtime.get("generation")), _optional_int(runtime.get("tick"))


def _scene_state_catalog_stamp(value: object, query: object) -> tuple[int, int, str, object]:
    return _catalog_stamp_values(
        _safe_attribute(value, "generation"),
        _safe_attribute(value, "catalog_revision"),
        _safe_attribute(value, "catalog_content_sha256"),
        query,
    )


def _scene_catalog_stamp(value: object, query: object) -> tuple[int, int, str, object]:
    return _catalog_stamp_values(
        _safe_attribute(value, "generation"),
        _safe_attribute(value, "catalog_revision"),
        _safe_attribute(value, "content_sha256"),
        query,
    )


def _catalog_stamp_values(
    generation: object,
    revision: object,
    digest: object,
    query: object,
) -> tuple[int, int, str, object]:
    if type(generation) is not int or type(revision) is not int or type(digest) is not str:
        raise InteractiveDebugError("SCENE_CONTRACT_INVALID", "scene catalog stamp is invalid")
    return generation, revision, digest, query


def _error_text(error: BaseException) -> str:
    try:
        return f"{type(error).__name__}: {error!s}"[:1024]
    except Exception:
        return "Exception: <unprintable>"


__all__ = ("InteractiveDebugSession",)
