"""Managed `plugin://fastsim/replay` lifecycle."""

from __future__ import annotations

import asyncio
import importlib
import inspect
import tempfile
import threading
import time
from collections.abc import Awaitable, Iterator, Mapping
from contextlib import suppress
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal, Protocol, cast

from fastsim_recording_format.appearance import read_appearance_assets, restore_appearance

from ._contract import (
    ARTIFACT_FORMAT,
    ARTIFACT_ID,
    FLUID_REPLAY_SERVICE_ID,
    PLUGIN_ID,
    PLUGIN_VERSION,
    RENDER_STATE_APPLY_SERVICE_ID,
)
from .command import (
    AuthoredCommand,
    CommandReplayRunner,
    ControlServicePort,
    TargetDescriptorPort,
    load_authored_commands,
    load_source_terminal_sim_time,
    validate_target_contract,
    verify_simulation_contract,
)
from .config import RenderExecutionConfig, ReplayConfig
from .errors import ReplayCancelled, ReplayCompatibilityError
from .fluid import load_fluid_schedule
from .model import RecordedRenderStateFrame, ReplayCompletionRequest
from .offline import ReplayReader
from .render_contract import verify_render_contract, verify_structural_render_contract
from .render_state import load_render_state_schedule, to_core_render_state_envelope
from .visibility import visibility_receipts

CompletionOutcome = Literal["succeeded", "failed", "cancelled"]


class BindingPort(Protocol):
    plugin_id: str
    plugin_version: str
    role: str
    config: Mapping[str, Any]


class PluginServicesPort(Protocol):
    def require(self, name: str) -> object: ...

    def __iter__(self) -> Iterator[str]: ...


class RuntimeContextPort(Protocol):
    binding: object
    services: PluginServicesPort


class ResolvedArtifactPort(Protocol):
    artifact_id: str
    format: str
    sha256: str
    size_bytes: int
    local_path: str


class ArtifactReadPort(Protocol):
    async def resolve(self, artifact_id: str) -> ResolvedArtifactPort: ...


class ControlTargetsPort(Protocol):
    descriptors: tuple[TargetDescriptorPort, ...]


class RunLifecyclePort(Protocol):
    def request_completion(self, request: object) -> object | Awaitable[object]: ...


class RunManifestPort(Protocol):
    def get(self) -> object: ...


class EventPublishPort(Protocol):
    def publish(self, topic: str, payload: Mapping[str, object]) -> object: ...


class FluidReplayPort(Protocol):
    service_id: str

    def load(self, schedule: tuple[object, ...]) -> None: ...


class RenderStateApplyPort(Protocol):
    service_id: str

    supports_render_quality: bool

    async def load_async(
        self, frame: object, timeout: float | None = None, *,
        enable_global_illumination: bool | None = None,
        enable_ambient_occlusion: bool | None = None,
    ) -> object: ...


class ReplayPlugin:
    """Resolve and verify during prepare; perform command I/O only after start."""

    def __init__(self, binding: object) -> None:
        if (
            getattr(binding, "plugin_id", None),
            getattr(binding, "plugin_version", None),
            getattr(binding, "role", None),
        ) != (PLUGIN_ID, PLUGIN_VERSION, "control_producer"):
            raise ValueError("Replay plugin binding does not match its frozen component contract")
        self._binding = cast(BindingPort, binding)
        self._runner: CommandReplayRunner | None = None
        self._render_apply: RenderStateApplyPort | None = None
        self._appearance = None
        self._appearance_directory = None
        self._render_schedule: tuple[RecordedRenderStateFrame, ...] | None = None
        self._render_config: RenderExecutionConfig | None = None
        self._render_selection: Mapping[str, object] = {}
        self._mode: str | None = None
        self._source_sha256: str | None = None
        self._loader: _ReplaySourceLoader | None = None
        self._task: asyncio.Task[None] | None = None
        self._lifecycle: RunLifecyclePort | None = None
        self._events: EventPublishPort | None = None
        self._completion_lock = asyncio.Lock()
        self._stop_lock = asyncio.Lock()
        self._close_lock = asyncio.Lock()
        self._completion_requested = False
        self._pending_completion: tuple[CompletionOutcome, str, dict[str, Any]] | None = None
        self._prepared = False
        self._started = False
        self._stopped = False
        self._closed = False

    async def prepare(self, context: object) -> None:
        if self._prepared:
            raise RuntimeError("Replay plugin prepare may run exactly once")
        if getattr(context, "binding", None) != self._binding:
            raise ValueError("Replay runtime context differs from the factory binding")
        services = getattr(context, "services", None)
        if services is None or not callable(getattr(services, "require", None)):
            raise TypeError("Replay requires the public PluginServices catalog")
        service_catalog = cast(PluginServicesPort, services)
        artifact_service = cast(ArtifactReadPort, service_catalog.require("artifact.read"))
        lifecycle = cast(RunLifecyclePort, service_catalog.require("run.lifecycle"))
        manifest_service = cast(RunManifestPort, service_catalog.require("run.manifest"))
        events = cast(EventPublishPort, service_catalog.require("event.publish"))

        config = _parse_config(getattr(self._binding, "config", None))
        resolved = await artifact_service.resolve(ARTIFACT_ID)
        _validate_resolved_artifact(resolved, config)

        # The artifact service has admitted the pinned bytes. Read finalized
        # index evidence and selected commands/frames before opening a session.
        loader = _ReplaySourceLoader(
            resolved.local_path,
            config.input_max_bytes,
            config.source_sha256,
            mode=config.mode,
            render=config.render,
            artifact_verified=True,
        )
        self._loader = loader
        try:
            loaded = await loader.load()
        finally:
            if not loader.worker_alive:
                self._loader = None
        target_manifest = manifest_service.get()
        if config.render.source_data != "none":
            _require_source_merge_consumer(target_manifest, compact=config.render.timeline == "compact")
        if config.mode == "render":
            if config.render.compatibility == "structural":
                if loaded.appearance_assets is None:
                    raise ReplayCompatibilityError("structural render requires recorded native appearance geometry evidence")
                verify_structural_render_contract(loaded.source_manifest, target_manifest)
            else:
                verify_render_contract(loaded.source_manifest, target_manifest, config.render.component_overrides)
        else:
            verify_simulation_contract(loaded.source_manifest, target_manifest)
        self._lifecycle = lifecycle
        self._events = events
        self._mode = config.mode
        self._source_sha256 = config.source_sha256
        if config.mode == "render":
            assert loaded.render_state_schedule is not None
            render_apply = cast(RenderStateApplyPort, service_catalog.require("render.state.apply"))
            if getattr(render_apply, "service_id", None) != RENDER_STATE_APPLY_SERVICE_ID:
                raise ReplayCompatibilityError("target render.state.apply service has an incompatible service_id")
            if not callable(getattr(render_apply, "load_async", None)):
                raise ReplayCompatibilityError("target render.state.apply service has no asynchronous load port")
            if getattr(render_apply, "supports_render_quality", False) is not True:
                raise ReplayCompatibilityError("target render.state.apply service does not support explicit GI/AO render quality")
            if (config.render.visibility_overrides
                    and getattr(render_apply, "supports_render_visibility", False) is not True):
                raise ReplayCompatibilityError("target render.state.apply does not support render visibility")
            if loaded.appearance_assets is not None:
                self._appearance_directory = tempfile.TemporaryDirectory(prefix="fastsim-replay-appearance-")
                index, resources = loaded.appearance_assets
                self._appearance = restore_appearance(index, resources, Path(self._appearance_directory.name))
            self._render_apply = render_apply
            self._render_schedule = cast(tuple[RecordedRenderStateFrame, ...], loaded.render_state_schedule)
            self._render_config = config.render
            self._render_selection = loaded.render_selection or {}
            if config.render.visibility_overrides:
                self._render_selection = {
                    **self._render_selection,
                    "render_visibility_requested": [dict(v) for v in config.render.visibility_overrides],
                }
            if config.render.component_overrides:
                self._render_selection = {
                    **self._render_selection,
                    "component_overrides": [
                        {"source_sha256": source, "target_sha256": target}
                        for source, target in config.render.component_overrides
                    ],
                }
            self._prepared = True
            self._publish(
                "prepared",
                {
                    "schema": "fastsim-replay-provenance/1",
                    "mode": "render",
                    "source_fsr_sha256": config.source_sha256,
                    "render_state_frames": len(self._render_schedule),
                    "render_quality_requested": {
                        "enable_global_illumination": config.render.enable_global_illumination,
                        "enable_ambient_occlusion": config.render.enable_ambient_occlusion,
                    },
                    **({"source_data": config.render.source_data, "source_local_path": resolved.local_path, "timeline": config.render.timeline} if config.render.source_data != "none" else {}),
                    **self._render_selection,
                },
            )
            return

        commands = loaded.commands
        source_terminal_sim_time_s = loaded.source_terminal_sim_time_s
        fluid_schedule = loaded.fluid_schedule
        assert commands is not None
        control = cast(ControlServicePort, service_catalog.require("control"))
        targets = cast(ControlTargetsPort, service_catalog.require("control.targets"))
        fluid_replay: FluidReplayPort | None = None
        if fluid_schedule is not None:
            if "fluid.replay" not in tuple(service_catalog):
                raise ReplayCompatibilityError(
                    "recording contains fluid.emissions but target run has no fluid.replay service"
                )
            fluid_replay = cast(FluidReplayPort, service_catalog.require("fluid.replay"))
            if getattr(fluid_replay, "service_id", None) != FLUID_REPLAY_SERVICE_ID:
                raise ReplayCompatibilityError("target fluid.replay service has an incompatible service_id")
        descriptors = tuple(targets.descriptors)
        validate_target_contract(commands, descriptors)
        self._runner = CommandReplayRunner(
            control=control,
            target_descriptors=descriptors,
            commands=commands,
            config=config.execution,
            source_terminal_sim_time_s=source_terminal_sim_time_s,
        )
        if fluid_replay is not None:
            assert fluid_schedule is not None
            fluid_replay.load(fluid_schedule)
        self._prepared = True
        self._publish(
            "prepared",
            {
                "authored_chunks": len(commands),
                "fluid_emission_batches": 0 if fluid_schedule is None else len(fluid_schedule),
            },
        )

    async def start(self) -> None:
        if not self._prepared or (self._runner is None and self._render_apply is None):
            raise RuntimeError("Replay plugin must be prepared before start")
        if self._started:
            raise RuntimeError("Replay plugin start may run exactly once")
        self._started = True
        self._task = asyncio.create_task(self._run(), name="fastsim-replay")

    async def stop(self, reason: object) -> None:
        async with self._stop_lock:
            if self._stopped:
                return
            loader = self._loader
            if loader is not None:
                await loader.cancel_and_join()
                self._loader = None
            task = self._task
            runner = self._runner
            if runner is not None:
                await runner.cancel()
            if task is not None:
                if not task.done():
                    task.cancel()
                    with suppress(asyncio.CancelledError):
                        await task
                elif not task.cancelled():
                    task.exception()
            reason_value = getattr(reason, "value", str(reason))
            if reason_value in {"superseded", "runtime_stopped"}:
                await self._request_completion(
                    outcome="cancelled",
                    reason_code="REPLAY_CANCELLED",
                    summary={"stop_reason": reason_value},
                )
            self._stopped = True

    async def close(self) -> None:
        async with self._close_lock:
            if self._closed:
                return
            if not self._stopped:
                await self.stop("runtime_stopped")
            self._runner = None
            self._render_apply = None
            if self._appearance_directory is not None:
                self._appearance_directory.cleanup()
                self._appearance_directory = None
            self._render_schedule = None
            self._render_config = None
            self._mode = None
            self._source_sha256 = None
            self._loader = None
            self._task = None
            self._lifecycle = None
            self._events = None
            self._closed = True

    async def _run(self) -> None:
        if self._mode == "render":
            await self._run_render()
            return
        assert self._runner is not None
        try:
            summary = await self._runner.run()
        except asyncio.CancelledError:
            raise
        except ReplayCancelled:
            await self._request_completion(
                outcome="cancelled",
                reason_code="REPLAY_CANCELLED",
                summary={},
            )
        except Exception as error:
            with suppress(Exception):
                self._publish("failed", {"error_type": type(error).__name__})
            await self._request_completion(
                outcome="failed",
                reason_code="REPLAY_FAILED",
                summary={"error_type": type(error).__name__},
            )
        else:
            values = {
                "source_first_sequence": summary.source_first_sequence,
                "source_last_sequence": summary.source_last_sequence,
                "submitted": summary.submitted,
                "terminal": summary.terminal,
            }
            try:
                self._publish("completed", values)
            except Exception as error:
                await self._request_completion(
                    outcome="failed",
                    reason_code="REPLAY_FAILED",
                    summary={"error_type": type(error).__name__},
                )
            else:
                await self._request_completion(
                    outcome="succeeded",
                    reason_code="REPLAY_COMPLETED",
                    summary=values,
                )

    async def _run_render(self) -> None:
        service = self._render_apply
        schedule = self._render_schedule
        config = self._render_config
        source_sha256 = self._source_sha256
        assert service is not None and schedule is not None and config is not None
        assert source_sha256 is not None
        applied = 0
        deadline = time.monotonic() + config.completion_timeout_s
        try:
            for frame in schedule:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    raise TimeoutError("Replay render trajectory exceeded render.completion_timeout_s")
                quality = (
                    {"enable_global_illumination": config.enable_global_illumination,
                     "enable_ambient_occlusion": config.enable_ambient_occlusion}
                    if applied == 0 else {}
                )
                if applied == 0 and self._appearance is not None:
                    quality["appearance"] = self._appearance
                    if config.compatibility == "structural":
                        quality["structural_compatibility"] = True
                if applied == 0 and config.visibility_overrides:
                    quality["visibility_overrides"] = config.visibility_overrides
                result = await service.load_async(to_core_render_state_envelope(frame), remaining, **quality)
                status = getattr(result, "status", None)
                status_value = getattr(status, "value", status)
                if status_value != "applied":
                    code = getattr(getattr(result, "error_code", None), "value", None)
                    message = getattr(result, "message", None)
                    detail = code if type(code) is str else "RENDER_STATE_REJECTED"
                    if type(message) is str and message:
                        detail = f"{detail}: {message}"
                    raise ReplayCompatibilityError(f"target rejected render-state frame: {detail}")
                if applied == 0 and config.visibility_overrides:
                    receipts = visibility_receipts(
                        config.visibility_overrides, getattr(result, "render_visibility_overrides", None)
                    )
                    self._render_selection = {**self._render_selection, "render_visibility_applied": receipts}
                    self._publish("render_visibility_applied", {
                        "source_fsr_sha256": source_sha256, "overrides": receipts,
                    })
                if applied == 0 and self._appearance is not None:
                    self._publish("appearance_restored", {
                        "source_fsr_sha256": source_sha256,
                        "conversion_notes": list(getattr(result, "appearance_conversion_notes", ())),
                        "material_count": len(self._appearance["materials"]),
                        "binding_count": len(self._appearance["bindings"]),
                        "light_count": len(self._appearance["lights"]),
                    })
                applied += 1
                if config.source_data == "retained_frames":
                    self._publish("frame_applied", {
                        "schema": "fastsim-replay-frame-map/1",
                        "source_record_sequence": frame.record_sequence,
                        "source_generation": frame.generation,
                        "source_tick": frame.sim_tick,
                        "source_sim_time_s": frame.sim_time_s,
                        "target_generation": getattr(result, "target_generation"),
                        "target_tick": getattr(result, "target_sim_tick"),
                        **({
                            "render_visibility_requested": [dict(v) for v in config.visibility_overrides],
                            "render_visibility_applied": receipts,
                        } if applied == 1 and config.visibility_overrides else {}),
                    })
        except asyncio.CancelledError:
            raise
        except Exception as error:
            with suppress(Exception):
                self._publish("failed", {"error_type": type(error).__name__, "mode": "render"})
            await self._request_completion(
                outcome="failed",
                reason_code="REPLAY_FAILED",
                summary={
                    "error_type": type(error).__name__,
                    "mode": "render",
                    "render_state_frames_applied": applied,
                    **self._render_selection,
                    "source_fsr_sha256": source_sha256,
                },
            )
        else:
            values = {
                "mode": "render",
                "source_fsr_sha256": source_sha256,
                "source_first_sequence": schedule[0].sequence,
                "source_last_sequence": schedule[-1].sequence,
                "source_first_sim_time_s": schedule[0].sim_time_s,
                "source_last_sim_time_s": schedule[-1].sim_time_s,
                "render_state_frames_applied": applied,
                **self._render_selection,
            }
            try:
                self._publish("completed", values)
            except Exception as error:
                await self._request_completion(
                    outcome="failed",
                    reason_code="REPLAY_FAILED",
                    summary={"error_type": type(error).__name__, **values},
                )
            else:
                await self._request_completion(
                    outcome="succeeded",
                    reason_code="REPLAY_COMPLETED",
                    summary=values,
                )

    async def _request_completion(
        self,
        *,
        outcome: CompletionOutcome,
        reason_code: str,
        summary: Mapping[str, Any],
    ) -> None:
        async with self._completion_lock:
            if self._completion_requested:
                return
            lifecycle = self._lifecycle
            if lifecycle is None:
                return
            pending = self._pending_completion
            if pending is None:
                pending = (outcome, reason_code, dict(summary))
                self._pending_completion = pending
            pending_outcome, pending_reason_code, pending_summary = pending
            request = _completion_request(
                outcome=pending_outcome,
                reason_code=pending_reason_code,
                summary=pending_summary,
            )
            result = lifecycle.request_completion(request)
            if inspect.isawaitable(result):
                await result
            self._completion_requested = True
            self._pending_completion = None

    def _publish(self, topic: str, payload: Mapping[str, object]) -> None:
        events = self._events
        if events is not None:
            events.publish(topic, payload)


def _load_verified_source(
    local_path: str,
    max_bytes: int,
    expected_sha256: str,
    cancel_event: threading.Event,
    mode: str,
    render: RenderExecutionConfig,
    *,
    artifact_verified: bool = False,
) -> _LoadedReplaySource:
    with ReplayReader.open(
        local_path,
        max_bytes=max_bytes,
        expected_sha256=expected_sha256,
        _cancel_event=cancel_event,
        validation="finalized",
        _artifact_verified=artifact_verified,
    ) as reader:
        if mode == "render":
            selection: dict[str, object] = {}
            schedule = load_render_state_schedule(reader, render, selection_summary=selection)
            return _LoadedReplaySource(
                commands=None,
                source_manifest=reader.manifest,
                source_terminal_sim_time_s=None,
                fluid_schedule=None,
                render_state_schedule=schedule,
                render_selection=selection,
                appearance_assets=read_appearance_assets(reader),
            )
        commands = load_authored_commands(reader)
        return _LoadedReplaySource(
            commands=commands,
            source_manifest=reader.manifest,
            source_terminal_sim_time_s=load_source_terminal_sim_time(reader, commands),
            fluid_schedule=load_fluid_schedule(reader),
            render_state_schedule=None,
        )


@dataclass(frozen=True, slots=True)
class _LoadedReplaySource:
    commands: tuple[AuthoredCommand, ...] | None
    source_manifest: Mapping[str, Any]
    source_terminal_sim_time_s: float | None
    fluid_schedule: tuple[object, ...] | None
    render_state_schedule: tuple[object, ...] | None
    render_selection: Mapping[str, object] | None = None
    appearance_assets: tuple[bytes, dict[str, bytes]] | None = None


class _ReplaySourceLoader:
    """One Replay-instance worker; cancellation never relies on a global executor."""

    _JOIN_TIMEOUT_S = 5.0
    _POLL_SECONDS = 0.001

    def __init__(
        self,
        local_path: str,
        max_bytes: int,
        expected_sha256: str,
        *,
        mode: str,
        render: RenderExecutionConfig,
        artifact_verified: bool = False,
    ) -> None:
        self._local_path = local_path
        self._max_bytes = max_bytes
        self._expected_sha256 = expected_sha256
        self._mode = mode
        self._render = render
        self._artifact_verified = artifact_verified
        self._cancel_event = threading.Event()
        self._done_event = threading.Event()
        self._result: _LoadedReplaySource | None = None
        self._error: BaseException | None = None
        self._started = False
        self._thread = threading.Thread(
            target=self._run,
            name=f"fastsim-replay-loader-{id(self):x}",
            daemon=False,
        )

    @property
    def worker_alive(self) -> bool:
        return self._thread.is_alive()

    @property
    def worker_name(self) -> str:
        return self._thread.name

    async def load(
        self,
    ) -> _LoadedReplaySource:
        if self._started:
            raise RuntimeError("Replay source loader may run exactly once")
        self._started = True
        self._thread.start()
        try:
            await self._wait_done(self._JOIN_TIMEOUT_S if self._cancel_event.is_set() else None)
        except asyncio.CancelledError:
            await self.cancel_and_join()
            raise
        self._thread.join(timeout=0.0)
        error = self._error
        if error is not None:
            raise error
        result = self._result
        if result is None:
            raise RuntimeError("Replay source loader ended without a result")
        return result

    async def cancel_and_join(self) -> None:
        self._cancel_event.set()
        if not self._started:
            return
        await self._wait_done(self._JOIN_TIMEOUT_S)
        self._thread.join(timeout=0.0)
        if self._thread.is_alive():
            raise RuntimeError("Replay source loader did not stop within its bounded join")

    async def _wait_done(self, timeout_s: float | None) -> None:
        deadline = None if timeout_s is None else time.monotonic() + timeout_s
        while not self._done_event.is_set():
            if deadline is not None and time.monotonic() >= deadline:
                raise RuntimeError("Replay source loader did not stop within its bounded join")
            await asyncio.sleep(self._POLL_SECONDS)

    def _run(self) -> None:
        try:
            self._result = _load_verified_source(
                self._local_path,
                self._max_bytes,
                self._expected_sha256,
                self._cancel_event,
                self._mode,
                self._render,
                artifact_verified=self._artifact_verified,
            )
        except BaseException as error:
            self._error = error
        finally:
            self._done_event.set()


def _parse_config(value: object) -> ReplayConfig:
    return ReplayConfig.from_mapping(value)


def _validate_resolved_artifact(
    resolved: ResolvedArtifactPort,
    config: ReplayConfig,
) -> None:
    max_bytes = config.input_max_bytes
    expected_sha256 = config.source_sha256
    if getattr(resolved, "artifact_id", None) != ARTIFACT_ID:
        raise ValueError("artifact.read returned a different artifact identity")
    if getattr(resolved, "format", None) != ARTIFACT_FORMAT:
        raise ValueError("recording artifact format must be fastsim.fsr")
    if getattr(resolved, "sha256", None) != expected_sha256:
        raise ValueError("recording artifact digest differs from the compiled selector")
    size = getattr(resolved, "size_bytes", None)
    if type(size) is not int or size < 0 or size > max_bytes:
        raise ValueError("recording artifact exceeds input.max_bytes")
    path = getattr(resolved, "local_path", None)
    if type(path) is not str or not path.startswith("/"):
        raise ValueError("artifact.read must return an absolute verified local path")


def _completion_request(
    *,
    outcome: CompletionOutcome,
    reason_code: str,
    summary: Mapping[str, Any],
) -> object:
    request_id = f"replay-{outcome}"
    module = importlib.import_module("fastsim.api.recording")
    request_type = getattr(module, "RunCompletionRequest", None)
    if request_type is None:
        return ReplayCompletionRequest(
            request_id=request_id,
            outcome=outcome,
            reason_code=reason_code,
            summary=summary,
        )
    return request_type(
        request_id=request_id,
        outcome=outcome,
        reason_code=reason_code,
        summary=summary,
    )


__all__ = ("ReplayPlugin",)


def _require_source_merge_consumer(manifest: object, *, compact: bool = False) -> None:
    def field(item: object, name: str) -> object:
        return item.get(name) if isinstance(item, Mapping) else getattr(item, name, None)

    plugins = field(manifest, "plugins") or ()
    minimum = (0, 3, 17) if compact else (0, 3, 15)
    compatible = []
    for item in plugins:
        if field(item, "identity") != "plugin://fastsim/record":
            continue
        version = str(field(item, "version"))
        parts = version.split(".")
        if len(parts) == 3 and all(part.isdigit() for part in parts) and tuple(map(int, parts)) >= minimum:
            compatible.append(item)
    if len(compatible) != 1:
        raise ReplayCompatibilityError(f"retained_frames requires exactly one Record >={'.'.join(map(str, minimum))} consumer")
