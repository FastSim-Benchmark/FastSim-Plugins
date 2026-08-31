"""Managed `plugin://fastsim/replay` lifecycle."""

from __future__ import annotations

import asyncio
import importlib
import inspect
import math
import threading
import time
from collections.abc import Awaitable, Iterator, Mapping
from contextlib import suppress
from typing import Any, Literal, Protocol, cast

from ._contract import (
    ARTIFACT_FORMAT,
    ARTIFACT_ID,
    FLUID_REPLAY_SERVICE_ID,
    MAX_INPUT_BYTES_HARD,
    PLUGIN_ID,
    PLUGIN_VERSION,
)
from .command import (
    AuthoredCommand,
    CommandReplayRunner,
    ControlServicePort,
    ReplayExecutionConfig,
    TargetDescriptorPort,
    load_authored_commands,
    load_source_terminal_sim_time,
    validate_target_contract,
    verify_simulation_contract,
)
from .errors import ReplayCancelled, ReplayCompatibilityError
from .fluid import load_fluid_schedule
from .model import ReplayCompletionRequest
from .offline import ReplayReader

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
        control = cast(ControlServicePort, service_catalog.require("control"))
        targets = cast(ControlTargetsPort, service_catalog.require("control.targets"))
        lifecycle = cast(RunLifecyclePort, service_catalog.require("run.lifecycle"))
        manifest_service = cast(RunManifestPort, service_catalog.require("run.manifest"))
        events = cast(EventPublishPort, service_catalog.require("event.publish"))

        config = _parse_config(getattr(self._binding, "config", None))
        resolved = await artifact_service.resolve(ARTIFACT_ID)
        _validate_resolved_artifact(resolved, config)

        # The full FSR inventory, footer, every authored payload and compatibility
        # check complete before open_session() can be reached.
        loader = _ReplaySourceLoader(
            resolved.local_path,
            config[1],
            config[2],
        )
        self._loader = loader
        try:
            commands, source_manifest, source_terminal_sim_time_s, fluid_schedule = await loader.load()
        finally:
            if not loader.worker_alive:
                self._loader = None
        target_manifest = manifest_service.get()
        verify_simulation_contract(source_manifest, target_manifest)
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
            config=config[0],
            source_terminal_sim_time_s=source_terminal_sim_time_s,
        )
        self._lifecycle = lifecycle
        self._events = events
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
        if not self._prepared or self._runner is None:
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
            self._loader = None
            self._task = None
            self._lifecycle = None
            self._events = None
            self._closed = True

    async def _run(self) -> None:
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
) -> tuple[tuple[AuthoredCommand, ...], Mapping[str, Any], float | None, tuple[object, ...] | None]:
    with ReplayReader.open(
        local_path,
        max_bytes=max_bytes,
        expected_sha256=expected_sha256,
        _cancel_event=cancel_event,
    ) as reader:
        commands = load_authored_commands(reader)
        terminal_sim_time_s = load_source_terminal_sim_time(reader, commands)
        fluid_schedule = load_fluid_schedule(reader)
        return commands, reader.manifest, terminal_sim_time_s, fluid_schedule


class _ReplaySourceLoader:
    """One Replay-instance worker; cancellation never relies on a global executor."""

    _JOIN_TIMEOUT_S = 5.0
    _POLL_SECONDS = 0.001

    def __init__(self, local_path: str, max_bytes: int, expected_sha256: str) -> None:
        self._local_path = local_path
        self._max_bytes = max_bytes
        self._expected_sha256 = expected_sha256
        self._cancel_event = threading.Event()
        self._done_event = threading.Event()
        self._result: (
            tuple[tuple[AuthoredCommand, ...], Mapping[str, Any], float | None, tuple[object, ...] | None]
            | None
        ) = None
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
    ) -> tuple[tuple[AuthoredCommand, ...], Mapping[str, Any], float | None, tuple[object, ...] | None]:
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
            )
        except BaseException as error:
            self._error = error
        finally:
            self._done_event.set()


def _parse_config(value: object) -> tuple[ReplayExecutionConfig, int, str]:
    if not isinstance(value, Mapping):
        raise TypeError("Replay config must be a mapping")
    if frozenset(value) != {"execution", "input", "source", "timing"}:
        raise ValueError("Replay config must contain exactly source/timing/execution/input")
    source = _section(value, "source", {"sha256", "uri"})
    timing = _section(value, "timing", {"mode", "speed"})
    execution = _section(value, "execution", {"chunk_timeout_s", "max_in_flight", "mode"})
    input_config = _section(value, "input", {"max_bytes"})
    uri = source["uri"]
    sha256 = source["sha256"]
    max_bytes = input_config["max_bytes"]
    if uri != f"artifact://{ARTIFACT_ID}":
        raise ValueError("compiled Replay source.uri must be artifact://recording")
    if type(sha256) is not str or len(sha256) != 64 or any(character not in "0123456789abcdef" for character in sha256):
        raise ValueError("Replay source.sha256 must be a lowercase SHA-256")
    if type(max_bytes) is not int or not (1 <= max_bytes <= MAX_INPUT_BYTES_HARD):
        raise ValueError("Replay input.max_bytes exceeds the deployment hard cap")
    config = ReplayExecutionConfig(
        timing_mode=timing["mode"],
        speed=_finite_number(timing["speed"], "timing.speed"),
        execution_mode=execution["mode"],
        chunk_timeout_s=_finite_number(execution["chunk_timeout_s"], "execution.chunk_timeout_s"),
        max_in_flight=execution["max_in_flight"],
    )
    return config, max_bytes, sha256


def _section(config: Mapping[str, Any], key: str, fields: set[str]) -> Mapping[str, Any]:
    value = config.get(key)
    if not isinstance(value, Mapping) or frozenset(value) != fields:
        raise ValueError(f"Replay config.{key} has invalid fields")
    return value


def _finite_number(value: object, label: str) -> float:
    if type(value) not in {int, float}:
        raise ValueError(f"Replay {label} must be a finite exact number")
    numeric = cast(int | float, value)
    if not math.isfinite(numeric):
        raise ValueError(f"Replay {label} must be a finite exact number")
    return float(numeric)


def _validate_resolved_artifact(
    resolved: ResolvedArtifactPort,
    config: tuple[ReplayExecutionConfig, int, str],
) -> None:
    _, max_bytes, expected_sha256 = config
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
