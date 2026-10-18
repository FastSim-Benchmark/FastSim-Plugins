from __future__ import annotations

import asyncio
import json
import os
import sys
import threading
import time
from collections.abc import Mapping
from contextlib import suppress
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from fastsim.api import (
    ControlAxisDescriptor,
    ControlCommandSpaceDescriptor,
    ControlControllerExecutionDescriptor,
    ControlTargetDescriptor,
    ScopedControlSession,
)
from fastsim.control import (
    ActuatorResource,
    AppliedControlFrame,
    AuthorityActuationPort,
    ChunkProgress,
    ChunkResult,
    ChunkStatus,
    ControlAuthorityDriver,
    ControlChunk,
    ControlChunkExecutor,
    ControlContext,
    ControllerId,
    ControlService,
    ControlSessionError,
    ResourceSet,
    SessionPolicy,
    TerminalPolicy,
    TrackResult,
    WorldDependencyStamp,
    default_passthrough_registry,
)
from fastsim.plan import FrozenDict, freeze
from fastsim.plugins import PluginBinding, PluginRuntimeContext, PluginServices, PluginStopReason
from fastsim.runtime import (
    BackendObservationProvider,
    BackendTick,
    EntityId,
    Freshness,
    ObservationDescriptor,
    ObservationKey,
    ObservationSample,
    ObservationSnapshot,
    RuntimeKernel,
    WorldStateSnapshot,
)
from fastsim_control_producer import (
    ExecutionHandle,
    ExecutionReplacement,
    GenerationToken,
    GenerationUpdate,
    ProducerState,
)
from fastsim_model_reference_remote.adapter import adapter_factory
from fastsim_model_reference_remote.transport import transport_factory
from fastsim_model_transport_spi import InferenceRequest, InferenceResponse

import fastsim_plugin_model.plugin as model_plugin_module
from fastsim_plugin_model import PLUGIN_VERSION
from fastsim_plugin_model.config import LockedComponentReference
from fastsim_plugin_model.discovery import ModelComponentLoader
from fastsim_plugin_model.plugin import ModelPlugin

_ARM = ActuatorResource("robots.droid", "arm")
_CHANNEL = "robot.joint_position"
_INITIAL = (0.0, -0.2, 0.0, -1.8, 0.0, 1.6, 0.7, 0.01, 0.01, 0.0, 0.0, 0.0, 0.0)
_TARGET_1 = (0.25, -0.50, 0.20, -2.10, 0.15, 2.10, 0.50)
_TARGET_2 = (-0.20, -0.35, -0.25, -2.40, -0.10, 2.55, 0.85)
_INSTALLED_CONFORMANCE = os.environ.get("FASTSIM_MODEL_CONFORMANCE_INSTALLED") == "1"


class _Backend:
    def __init__(self) -> None:
        self.tick = 0
        self.sim_time = 0.0
        self.joints = np.asarray(_INITIAL, dtype=np.float64)

    def prepare(self, plan: object, *, seed: int) -> BackendTick:
        del plan, seed
        return BackendTick(0, 0.0)

    def reset(self, *, seed: int) -> BackendTick:
        del seed
        self.tick = 0
        self.sim_time = 0.0
        self.joints = np.asarray(_INITIAL, dtype=np.float64)
        return BackendTick(0, 0.0)

    def step(self) -> BackendTick:
        self.tick += 1
        self.sim_time = self.tick / 60.0
        return BackendTick(self.tick, self.sim_time)

    def read_observation(self, entity_id: str, provider_key: str) -> object:
        assert (entity_id, provider_key) == ("robots.droid", _CHANNEL)
        return self.joints.copy()

    def close(self) -> None:
        return None


class _DependencyProvider:
    def current(self, *, generation: int, scopes: tuple[str, ...]) -> WorldDependencyStamp:
        return WorldDependencyStamp(
            generation,
            "scene-static",
            "collision-static",
            tuple((scope, f"revision-{scope}") for scope in scopes),
        )


class _Actuation(AuthorityActuationPort):
    def __init__(self, backend: _Backend) -> None:
        self.backend = backend
        self.applied: list[tuple[int, str, tuple[float, ...]]] = []

    def apply_control(self, frame: AppliedControlFrame) -> None:
        command = frame.commands[0]
        self.backend.joints[:7] = np.asarray(command.values, dtype=np.float64)
        self.applied.append((frame.apply_tick, frame.chunk_id, command.values))

    def apply_terminal(self, resources: ResourceSet, policy: TerminalPolicy) -> None:
        del resources, policy

    def controller_converged(self, controller: ControllerId, resource: ActuatorResource) -> bool:
        del controller, resource
        return False


class _AsyncSession:
    def __init__(self, root: object) -> None:
        self._root = root
        assert isinstance(self, ScopedControlSession)

    @property
    def session_id(self) -> str:
        return self._root.session_id  # type: ignore[attr-defined,no-any-return]

    @property
    def run_id(self) -> str:
        return self._root.run_id  # type: ignore[attr-defined,no-any-return]

    @property
    def source_id(self) -> str:
        return self._root.source_id  # type: ignore[attr-defined,no-any-return]

    @property
    def closed(self) -> bool:
        return self._root.closed  # type: ignore[attr-defined,no-any-return]

    @property
    def state(self):
        return self._root.state  # type: ignore[attr-defined,no-any-return]

    async def submit(self, chunk: ControlChunk, *, planning_submission: object | None = None):
        return await self._root.submit_async(chunk, planning_submission=planning_submission)  # type: ignore[attr-defined,no-any-return]

    async def cancel(self, chunk_id: str, timeout: float | None = None):
        return await self._root.cancel_async(chunk_id, timeout)  # type: ignore[attr-defined,no-any-return]

    async def heartbeat(self, timeout: float | None = None):
        return await self._root.heartbeat_async(timeout)  # type: ignore[attr-defined,no-any-return]

    async def observe(self, timeout: float | None = None):
        return await self._root.observe_async(timeout)  # type: ignore[attr-defined,no-any-return]

    async def query(self, chunk_id: str, timeout: float | None = None):
        return await self._root.query_async(chunk_id, timeout)  # type: ignore[attr-defined,no-any-return]

    async def close(self, timeout: float | None = None) -> None:
        await self._root.close_async(timeout)  # type: ignore[attr-defined]


class _ControlService:
    service_id = "fastsim.control@1"

    def __init__(self, session: _AsyncSession) -> None:
        self.session = session

    async def open_session(self, timeout: float | None = None) -> _AsyncSession:
        del timeout
        return self.session


class _Targets:
    service_id = "fastsim.control.targets@1"

    def __init__(self) -> None:
        axes = tuple(ControlAxisDescriptor(f"joint{index}", ("rad",)) for index in range(1, 8))
        command = ControlCommandSpaceDescriptor(
            "joint.position@1",
            ("joint.passthrough@1",),
            axes,
            "forbidden",
            None,
            None,
            {},
            unit_rule="exact",
            supports_linear=True,
        )
        self.target = ControlTargetDescriptor(
            binding_role="robot",
            entity_id="robots.droid",
            resource_group="arm",
            controller_ids=("joint.passthrough@1",),
            controller_executions=(
                ControlControllerExecutionDescriptor("joint.passthrough@1", (TerminalPolicy.HOLD.value,), False),
            ),
            command_space_ids=("joint.position@1",),
            command_spaces=(command,),
            max_command_rate_hz=60.0,
        )

    @property
    def descriptors(self) -> tuple[ControlTargetDescriptor, ...]:
        return (self.target,)

    def get(self, binding_role: str, resource_group: str) -> ControlTargetDescriptor:
        if (binding_role, resource_group) != ("robot", "arm"):
            raise KeyError((binding_role, resource_group))
        return self.target


class _DirectLoader(ModelComponentLoader):
    def load_adapter(self, reference: LockedComponentReference):
        del reference
        return adapter_factory()

    def load_transport(self, reference: LockedComponentReference):
        del reference
        return transport_factory()


class _ObserveOnlyKernel:
    def __init__(self, context: ControlContext, token: GenerationToken) -> None:
        self._context = context
        self._update = GenerationUpdate(token, False)
        self.observe_calls = 0

    @property
    def state(self) -> ProducerState:
        return ProducerState.PREPARED

    async def observe(self) -> tuple[ControlContext, GenerationUpdate]:
        self.observe_calls += 1
        return self._context, self._update

    async def close(self) -> None:
        return None


class _FailClosedKernel:
    def __init__(self) -> None:
        self._state = ProducerState.STARTED
        self.cancel_calls = 0
        self.stop_calls = 0

    @property
    def state(self) -> ProducerState:
        return self._state

    async def observe(self) -> tuple[ControlContext, GenerationUpdate]:
        raise RuntimeError("injected worker failure")

    async def cancel(self, handle: ExecutionHandle):
        del handle
        self.cancel_calls += 1
        raise RuntimeError("injected cancel failure")

    async def stop(self) -> None:
        self.stop_calls += 1
        self._state = ProducerState.STOPPED


class _WrappedAdapter:
    def __init__(self, mutation: str | None = None) -> None:
        self._delegate = adapter_factory().create({"joint_indices": tuple(range(7)), "horizon_frames": 40})
        self._mutation = mutation
        self.decode_calls = 0

    @property
    def descriptor(self):
        return self._delegate.descriptor

    def build_request(self, observation, **kwargs):
        request = self._delegate.build_request(observation, **kwargs)
        if self._mutation == "request_id":
            return replace(request, request_id="adapter-owned-request")
        if self._mutation == "trace_id":
            return replace(request, trace_id="adapter-owned-trace")
        if self._mutation == "created_monotonic_ns":
            return replace(request, created_monotonic_ns=request.created_monotonic_ns + 1)
        if self._mutation == "deadline_monotonic_ns":
            return replace(request, deadline_monotonic_ns=request.deadline_monotonic_ns + 1)
        if self._mutation == "payload_codec":
            return replace(request, payload_codec="adapter.codec@1")
        return request

    def decode_response(self, response, *, observation):
        self.decode_calls += 1
        return self._delegate.decode_response(response, observation=observation)

    def reset(self, *, run_id: str, generation: int) -> None:
        self._delegate.reset(run_id=run_id, generation=generation)

    def close(self) -> None:
        self._delegate.close()


class _TrackedAdapter(_WrappedAdapter):
    def __init__(self) -> None:
        super().__init__()
        self.closed = False

    def close(self) -> None:
        self.closed = True
        super().close()


class _TrackedAdapterFactory:
    def __init__(self, adapter: _TrackedAdapter) -> None:
        self._adapter = adapter

    @property
    def descriptor(self):
        return adapter_factory().descriptor

    def create(self, config):
        del config
        return self._adapter


class _FailingTransportFactory:
    @property
    def descriptor(self):
        return transport_factory().descriptor

    def create(self, config):
        del config
        raise RuntimeError("injected transport create failure")


class _PrepareRollbackLoader(ModelComponentLoader):
    def __init__(self, adapter: _TrackedAdapter) -> None:
        self._adapter = adapter

    def load_adapter(self, reference: LockedComponentReference):
        del reference
        return _TrackedAdapterFactory(self._adapter)

    def load_transport(self, reference: LockedComponentReference):
        del reference
        return _FailingTransportFactory()


class _BlockingAdapter(_WrappedAdapter):
    def __init__(self, release: threading.Event) -> None:
        super().__init__()
        self._release = release

    def build_request(self, observation, **kwargs):
        self._release.wait()
        return super().build_request(observation, **kwargs)


class _LateClosable:
    def __init__(self) -> None:
        self.closed = threading.Event()

    def close(self) -> None:
        self.closed.set()


class _LateCloseFailure:
    def close(self) -> None:
        raise RuntimeError("injected late close failure")


class _CountingTransport:
    def __init__(self, *, response_codec: str | None = None) -> None:
        self.infer_calls = 0
        self._response_codec = response_codec

    @property
    def descriptor(self):
        return transport_factory().descriptor

    async def open(self) -> None:
        return None

    async def infer(self, request: InferenceRequest) -> InferenceResponse:
        self.infer_calls += 1
        if self._response_codec is None:
            raise AssertionError("transport inference must not run for an invalid Host envelope")
        return InferenceResponse(
            response_id=f"response-{request.request_id}",
            request_id=request.request_id,
            trace_id=request.trace_id,
            run_id=request.run_id,
            generation=request.generation,
            observation_id=request.observation_id,
            produced_monotonic_ns=1,
            payload_codec=self._response_codec,
            payload={"unexpected": True},
        )

    async def cancel(self, request_id: str, timeout_s: float | None = None) -> bool:
        del request_id, timeout_s
        return False

    async def close(self) -> None:
        return None


class _CancellationResistantTransport(_CountingTransport):
    def __init__(self) -> None:
        super().__init__()
        self.release = asyncio.Event()

    async def infer(self, request: InferenceRequest) -> InferenceResponse:
        self.infer_calls += 1
        while not self.release.is_set():
            try:
                await self.release.wait()
            except asyncio.CancelledError:
                continue
        return InferenceResponse(
            response_id=f"late-{request.request_id}",
            request_id=request.request_id,
            trace_id=request.trace_id,
            run_id=request.run_id,
            generation=request.generation,
            observation_id=request.observation_id,
            produced_monotonic_ns=1,
            payload_codec=self.descriptor.response_codecs[0],
            payload={"late": True},
        )


class _ValidReferenceTransport(_CountingTransport):
    def __init__(self, *, delay_s: float = 0.0) -> None:
        super().__init__(response_codec=adapter_factory().descriptor.response_codecs[0])
        self._delay_s = delay_s

    async def infer(self, request: InferenceRequest) -> InferenceResponse:
        self.infer_calls += 1
        if self._delay_s > 0.0:
            await asyncio.sleep(self._delay_s)
        assert isinstance(request.payload, Mapping)
        horizon = int(request.payload["horizon_frames"])
        frame_dt_s = float(request.payload["frame_dt_s"])
        frames = tuple(
            {
                "time_from_start_s": index * frame_dt_s,
                "values": (0.0,) * 7,
                "units": ("rad",) * 7,
            }
            for index in range(horizon)
        )
        return InferenceResponse(
            response_id=f"response-{request.request_id}",
            request_id=request.request_id,
            trace_id=request.trace_id,
            run_id=request.run_id,
            generation=request.generation,
            observation_id=request.observation_id,
            produced_monotonic_ns=time.monotonic_ns(),
            payload_codec=request.payload_codec,
            payload={"request_index": request.payload["request_index"], "frames": frames},
        )


class _BlockingDecodeAdapter(_WrappedAdapter):
    def __init__(self, started: threading.Event, release: threading.Event) -> None:
        super().__init__()
        self._started = started
        self._release = release

    def decode_response(self, response, *, observation):
        self._started.set()
        self._release.wait()
        return super().decode_response(response, observation=observation)


class _SwitchableObserveKernel(_ObserveOnlyKernel):
    def switch(self, context: ControlContext, token: GenerationToken) -> None:
        self._context = context
        self._update = GenerationUpdate(token, True)


class _ThresholdProgressKernel(_ObserveOnlyKernel):
    def __init__(self, context: ControlContext, token: GenerationToken, applied_frames: list[int]) -> None:
        super().__init__(context, token)
        self._applied_frames = iter(applied_frames)
        self.progress_calls = 0

    def progress(self, handle: ExecutionHandle) -> ChunkProgress:
        self.progress_calls += 1
        return ChunkProgress(
            chunk_id=handle.chunk_id,
            session_id=handle.session_id,
            status=ChunkStatus.RUNNING,
            accepted_sequence=1,
            accepted_tick=1,
            scheduled_tick=1,
            started_tick=1,
            latest_applied_tick=20 + self.progress_calls,
            planned_frames=40,
            applied_frames=next(self._applied_frames),
            applied_batches=self.progress_calls,
        )


class _EventProgressKernel(_ObserveOnlyKernel):
    def __init__(self, context: ControlContext, token: GenerationToken) -> None:
        super().__init__(context, token)
        self.event_wait_calls = 0

    def progress(self, handle: ExecutionHandle) -> ChunkProgress:
        del handle
        raise AssertionError("event-capable Core must not be polled")

    async def wait_for_applied_frames(
        self,
        handle: ExecutionHandle,
        minimum_applied_frames: int,
        *,
        timeout_s: float | None,
    ) -> ChunkProgress:
        assert minimum_applied_frames == 20
        assert timeout_s is None
        self.event_wait_calls += 1
        return ChunkProgress(
            chunk_id=handle.chunk_id,
            session_id=handle.session_id,
            status=ChunkStatus.RUNNING,
            accepted_sequence=1,
            accepted_tick=1,
            scheduled_tick=1,
            started_tick=1,
            latest_applied_tick=21,
            planned_frames=40,
            applied_frames=20,
            applied_batches=20,
        )


class _ReplacementAtThresholdKernel(_ObserveOnlyKernel):
    def __init__(self, context: ControlContext, token: GenerationToken, *, applied_frames: int) -> None:
        super().__init__(context, token)
        self._applied_frames = applied_frames

    def build(self, candidate, *, generation_token):
        del generation_token
        return SimpleNamespace(chunk_id=candidate.candidate_id)

    async def replace(self, replaced: ExecutionHandle, chunk: object) -> ExecutionReplacement:
        replacement = ExecutionHandle(chunk.chunk_id, replaced.session_id, replaced.resources)  # type: ignore[attr-defined]
        result = ChunkResult(
            chunk_id=replaced.chunk_id,
            session_id=replaced.session_id,
            status=ChunkStatus.PREEMPTED,
            accepted_sequence=1,
            accepted_tick=1,
            started_tick=1,
            finished_tick=1 + self._applied_frames,
            planned_frames=40,
            applied_batches=self._applied_frames,
            applied_frames=self._applied_frames,
            track_results=(
                TrackResult("arm", 40, self._applied_frames, self._applied_frames, self._applied_frames - 1),
            ),
            final_observation=None,
        )
        return ExecutionReplacement(replaced, replacement, result)


def _locked(descriptor: object, config: dict[str, object]) -> dict[str, object]:
    component_id = descriptor.component_id  # type: ignore[attr-defined]
    if component_id.startswith("model-adapter://"):
        entry_point_group = "fastsim.model_adapters"
    else:
        assert component_id.startswith("model-transport://")
        entry_point_group = "fastsim.model_transports"
    return {
        "schema": "fastsim-config-component-lock/1",
        "identity": component_id,
        "version": descriptor.component_version,  # type: ignore[attr-defined]
        "variant": "*",
        "manifest_sha256": "c" * 64,
        "api_version": descriptor.api_version,  # type: ignore[attr-defined]
        "capability_digest": descriptor.capability_digest,  # type: ignore[attr-defined]
        "distribution": descriptor.distribution,
        "distribution_version": descriptor.distribution_version,  # type: ignore[attr-defined]
        "entry_point_group": entry_point_group,
        "entry_point_name": descriptor.entry_point_name,  # type: ignore[attr-defined]
        "entry_point_value": descriptor.entry_point_value,  # type: ignore[attr-defined]
        "config": config,
    }


def _binding(
    endpoint: str,
    *,
    mode: str = "receding_horizon",
    max_requests: int = 2,
    inference_timeout_s: float = 2.0,
) -> PluginBinding:
    adapter = adapter_factory().descriptor
    transport = transport_factory().descriptor
    blocks = {
        "component": {
            "identity": "plugin://fastsim/model",
            "version": PLUGIN_VERSION,
            "variant": "default",
            "manifest_sha256": "a" * 64,
        },
        "requirements": {},
        "bindings": {"robot": "robots.droid"},
        "access": {},
        "session": {},
        "config": {
            "policy": _locked(adapter, {"joint_indices": tuple(range(7)), "horizon_frames": 40}),
            "transport": _locked(transport, {"endpoint": endpoint}),
            "observations": {"mode": "explicit", "channels": {"joint_state": _CHANNEL}},
            "scheduling": {
                "mode": mode,
                "inference_timeout_s": inference_timeout_s,
                "execution_timeout_s": None,
                "poll_interval_s": 0.001,
                "trigger_after_applied_frames": 20,
                "horizon_frames": 40,
                "max_requests": max_requests,
            },
        },
    }
    frozen = {name: freeze(value) for name, value in blocks.items()}
    assert all(isinstance(value, FrozenDict) for value in frozen.values())
    return PluginBinding(
        instance="model",
        component=frozen["component"],  # type: ignore[arg-type]
        role="control_producer",
        requirements=frozen["requirements"],  # type: ignore[arg-type]
        bindings=frozen["bindings"],  # type: ignore[arg-type]
        access=frozen["access"],  # type: ignore[arg-type]
        session=frozen["session"],  # type: ignore[arg-type]
        config=frozen["config"],  # type: ignore[arg-type]
    )


async def _start_service(
    tmp_path: Path,
    *,
    delay_first_s: float = 0.0,
) -> tuple[asyncio.subprocess.Process, str]:
    ready = tmp_path / "ready.json"
    env = dict(os.environ)
    if not _INSTALLED_CONFORMANCE:
        source_root = Path(__file__).resolve().parents[2]
        subprocess_sources = (
            source_root / "fastsim-model-reference-remote" / "src",
            source_root / "fastsim-control-source-spi" / "src",
            source_root / "fastsim-model-adapter-spi" / "src",
            source_root / "fastsim-model-transport-spi" / "src",
        )
        existing_pythonpath = env.get("PYTHONPATH")
        path_entries = tuple(str(path) for path in subprocess_sources)
        if existing_pythonpath:
            path_entries = (*path_entries, existing_pythonpath)
        env["PYTHONPATH"] = os.pathsep.join(path_entries)
    process = await asyncio.create_subprocess_exec(
        sys.executable,
        "-m",
        "fastsim_model_reference_remote.service",
        "--host",
        "127.0.0.1",
        "--port",
        "0",
        "--ready-file",
        str(ready),
        "--delay-first-s",
        str(delay_first_s),
        stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.PIPE,
        env=env,
    )
    for _ in range(500):
        if ready.exists():
            payload = json.loads(ready.read_text(encoding="utf-8"))
            return process, str(payload["endpoint"])
        if process.returncode is not None:
            stdout, stderr = await process.communicate()
            raise RuntimeError(f"reference service failed: {stdout!r} {stderr!r}")
        await asyncio.sleep(0.002)
    process.terminate()
    await process.wait()
    raise TimeoutError("reference model service did not publish readiness")


async def _until(predicate, *, timeout_s: float = 2.0) -> None:
    loop = asyncio.get_running_loop()
    deadline = loop.time() + timeout_s
    while not predicate():
        if loop.time() >= deadline:
            raise TimeoutError("condition was not reached")
        await asyncio.sleep(0.001)


def _unit_context(*, generation: int = 1, sequence: int = 1) -> ControlContext:
    captured = time.monotonic_ns()
    sample = ObservationSample(
        key=ObservationKey(_CHANNEL),
        entity_id=EntityId("robots.droid"),
        value=_INITIAL,
        schema="robot.joint-position@1",
        schema_version="1",
        shape=(13,),
        dtype="float64",
        frame="none",
        unit="rad",
        provider="unirobosim.isaaclab",
        provider_version="1.0.0",
        run_id="run-model-unit",
        generation=generation,
        sim_tick=sequence,
        sim_time_s=sequence / 60.0,
        sequence=sequence,
        captured_monotonic_ns=captured,
        provenance={},
        freshness=Freshness.FRESH,
    )
    observation = ObservationSnapshot(
        "run-model-unit",
        generation,
        sequence,
        sequence / 60.0,
        sequence,
        captured,
        "fastsim-observation/1",
        {_CHANNEL: sample},
    )
    world = WorldStateSnapshot(
        "run-model-unit",
        generation,
        sequence,
        sequence / 60.0,
        sequence,
        captured,
        "fastsim-world-state/1",
        {},
    )
    return ControlContext(
        "run-model-unit",
        generation,
        world,
        observation,
        WorldDependencyStamp(generation, f"scene-unit-{generation}", f"collision-unit-{generation}"),
        (_CHANNEL,),
    )


def _unit_plugin(adapter: _WrappedAdapter, transport: _CountingTransport, *, timeout_s: float = 0.05):
    context = _unit_context()
    token = GenerationToken(context.run_id, context.generation, context.observation_ref.observation_id, 1)
    plugin = ModelPlugin(
        _binding("tcp://127.0.0.1:1", mode="sequential", max_requests=1, inference_timeout_s=timeout_s),
        loader=_DirectLoader(),
    )
    adapter.reset(run_id=context.run_id, generation=context.generation)
    plugin._adapter = adapter  # type: ignore[assignment]
    plugin._transport = transport  # type: ignore[assignment]
    plugin._kernel = _ObserveOnlyKernel(context, token)  # type: ignore[assignment]
    plugin._request_codec = adapter.descriptor.request_codecs[0]
    plugin._response_codec = adapter.descriptor.response_codecs[0]
    return plugin, context, token


@pytest.mark.parametrize(
    "mutation",
    ("request_id", "trace_id", "created_monotonic_ns", "deadline_monotonic_ns", "payload_codec"),
)
def test_adapter_cannot_override_host_owned_request_envelope(mutation: str) -> None:
    async def scenario() -> None:
        transport = _CountingTransport()
        plugin, context, token = _unit_plugin(_WrappedAdapter(mutation), transport)
        with pytest.raises(ValueError, match="Host-owned"):
            await plugin._infer(context, token)
        assert transport.infer_calls == 0
        assert plugin.status.requests == 0
        assert plugin.status.submitted_chunks == 0

    asyncio.run(scenario())


def test_transport_response_codec_must_equal_the_host_negotiated_codec() -> None:
    async def scenario() -> None:
        adapter = _WrappedAdapter()
        transport = _CountingTransport(response_codec="transport.codec@1")
        plugin, context, token = _unit_plugin(adapter, transport)
        with pytest.raises(ValueError, match="Host-negotiated"):
            await plugin._infer(context, token)
        assert transport.infer_calls == 1
        assert adapter.decode_calls == 0
        assert plugin.status.responses == 0

    asyncio.run(scenario())


def test_nonresponsive_inference_is_bounded_and_retained_as_an_orphan(monkeypatch: pytest.MonkeyPatch) -> None:
    async def scenario() -> None:
        transport = _CancellationResistantTransport()
        plugin, context, token = _unit_plugin(_WrappedAdapter(), transport, timeout_s=0.005)
        try:
            started = asyncio.get_running_loop().time()
            with pytest.raises(TimeoutError, match="deadline"):
                await plugin._infer(context, token)
            assert asyncio.get_running_loop().time() - started < 0.2
            assert plugin.status.active_orphaned_tasks == 1
            assert plugin.status.orphaned_tasks_total == 1
        finally:
            transport.release.set()
        await _until(lambda: plugin.status.active_orphaned_tasks == 0, timeout_s=0.2)
        assert plugin.status.orphaned_tasks_total == 1

    monkeypatch.setattr(model_plugin_module, "_TRANSPORT_CANCEL_TIMEOUT_S", 0.01)
    asyncio.run(scenario())


def test_slow_inference_does_not_poll_full_observations_every_millisecond() -> None:
    async def scenario() -> None:
        adapter = _WrappedAdapter()
        plugin, context, token = _unit_plugin(adapter, _ValidReferenceTransport(delay_s=0.02), timeout_s=0.2)
        kernel = plugin._kernel
        assert isinstance(kernel, _ObserveOnlyKernel)
        cycle = await plugin._infer(context, token)
        assert not isinstance(cycle, model_plugin_module._GenerationReset)
        assert kernel.observe_calls == 2
        assert plugin.status.responses == 1
        await plugin.close()

    asyncio.run(scenario())


def test_reset_during_decode_discards_stale_response_after_second_generation_fence() -> None:
    async def scenario() -> None:
        decode_started = threading.Event()
        decode_release = threading.Event()
        adapter = _BlockingDecodeAdapter(decode_started, decode_release)
        plugin, context, token = _unit_plugin(adapter, _ValidReferenceTransport(), timeout_s=0.2)
        kernel = _SwitchableObserveKernel(context, token)
        plugin._kernel = kernel  # type: ignore[assignment]
        infer_task = asyncio.create_task(plugin._infer(context, token))
        assert await asyncio.to_thread(decode_started.wait, 0.5)
        reset_context = _unit_context(generation=2, sequence=2)
        reset_token = GenerationToken(
            reset_context.run_id,
            reset_context.generation,
            reset_context.observation_ref.observation_id,
            2,
        )
        kernel.switch(reset_context, reset_token)
        decode_release.set()
        cycle = await infer_task
        assert isinstance(cycle, model_plugin_module._GenerationReset)
        assert cycle.context is reset_context
        assert cycle.generation_token == reset_token
        assert kernel.observe_calls == 2
        assert plugin.status.stale_responses == 1
        assert plugin.status.responses == 0
        assert plugin.status.submitted_chunks == 0
        assert plugin.status.last_error_code is None
        await plugin.close()

    asyncio.run(scenario())


def test_receding_horizon_threshold_accepts_progress_jump_from_19_to_21() -> None:
    async def scenario() -> None:
        plugin, context, token = _unit_plugin(_WrappedAdapter(), _CountingTransport())
        kernel = _ThresholdProgressKernel(context, token, [19, 21])
        plugin._kernel = kernel  # type: ignore[assignment]
        handle = ExecutionHandle("threshold-chunk", "model-session", (_ARM,))
        result = await plugin._wait_for_progress_trigger(handle, context)
        assert isinstance(result, model_plugin_module._ProgressTrigger)
        assert kernel.progress_calls == 2
        assert kernel.observe_calls == 1
        assert plugin.status.progress_overruns == 0
        await plugin.close()

    asyncio.run(scenario())


def test_receding_horizon_uses_core_progress_event_without_polling() -> None:
    async def scenario() -> None:
        plugin, context, token = _unit_plugin(_WrappedAdapter(), _CountingTransport())
        kernel = _EventProgressKernel(context, token)
        plugin._kernel = kernel  # type: ignore[assignment]
        handle = ExecutionHandle("event-chunk", "model-session", (_ARM,))
        result = await plugin._wait_for_progress_trigger(handle, context)
        assert isinstance(result, model_plugin_module._ProgressTrigger)
        assert kernel.event_wait_calls == 1
        assert kernel.observe_calls == 1
        assert plugin.status.progress_overruns == 0
        await plugin.close()

    asyncio.run(scenario())


def test_receding_horizon_accepts_canonical_preemption_after_crossed_threshold() -> None:
    async def scenario() -> None:
        plugin, context, token = _unit_plugin(_WrappedAdapter(), _ValidReferenceTransport())
        cycle = await plugin._infer(context, token)
        assert isinstance(cycle, model_plugin_module._InferenceCycle)
        kernel = _ReplacementAtThresholdKernel(context, token, applied_frames=21)
        plugin._kernel = kernel  # type: ignore[assignment]
        predecessor = ExecutionHandle("predecessor", "model-session", (_ARM,))
        successor = await plugin._submit_cycle(cycle, replaced=predecessor)
        assert successor.chunk_id == cycle.batch.batch_id
        assert plugin.status.progress_overruns == 0
        assert plugin.status.preempted_chunks == 1
        assert plugin.status.last_preempted_applied_frames == 21
        await plugin.close()

    asyncio.run(scenario())


def test_synchronous_adapter_call_is_bounded_without_blocking_the_host_loop(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    async def scenario() -> None:
        release = threading.Event()
        plugin, context, token = _unit_plugin(_BlockingAdapter(release), _CountingTransport())
        try:
            started = asyncio.get_running_loop().time()
            with pytest.raises(TimeoutError, match="Host-owned"):
                await plugin._infer(context, token)
            assert asyncio.get_running_loop().time() - started < 0.2
            assert plugin.status.requests == 0
            assert plugin.status.active_orphaned_tasks == 1
            assert plugin.status.orphaned_tasks_total == 1
        finally:
            release.set()
        await _until(lambda: plugin.status.active_orphaned_tasks == 0, timeout_s=0.2)
        await plugin.close()

    monkeypatch.setattr(model_plugin_module, "_TRANSPORT_LIFECYCLE_TIMEOUT_S", 0.01)
    asyncio.run(scenario())


def test_late_synchronous_factory_result_is_closed_after_timeout() -> None:
    async def scenario() -> None:
        release = threading.Event()
        component = _LateClosable()
        plugin = ModelPlugin(_binding("tcp://127.0.0.1:1"), loader=_DirectLoader())

        def create() -> _LateClosable:
            release.wait()
            return component

        with pytest.raises(TimeoutError, match="Host-owned"):
            await plugin._await_sync_external(
                create,
                name="late-model-component",
                timeout_s=0.01,
                late_result_disposer=model_plugin_module._dispose_unopened_component,
            )
        assert plugin.status.active_orphaned_tasks == 1
        release.set()
        await _until(lambda: component.closed.is_set() and plugin.status.active_orphaned_tasks == 0)
        plugin._shutdown_sync_executor()

    asyncio.run(scenario())


def test_prepare_rolls_back_adapter_when_transport_creation_fails() -> None:
    async def scenario() -> None:
        adapter = _TrackedAdapter()
        binding = _binding("tcp://127.0.0.1:1")
        plugin = ModelPlugin(binding, loader=_PrepareRollbackLoader(adapter))
        context = PluginRuntimeContext("run-model", "a" * 64, binding, PluginServices())
        with pytest.raises(RuntimeError, match="transport create failure"):
            await plugin.prepare(context)
        assert adapter.closed
        assert plugin.status.cleanup_failures == ()
        await plugin.close()
        assert plugin.state is ProducerState.CLOSED

    asyncio.run(scenario())


def test_late_synchronous_factory_disposal_failure_is_observable() -> None:
    async def scenario() -> None:
        release = threading.Event()
        plugin = ModelPlugin(_binding("tcp://127.0.0.1:1"), loader=_DirectLoader())

        def create() -> _LateCloseFailure:
            release.wait()
            return _LateCloseFailure()

        with pytest.raises(TimeoutError, match="Host-owned"):
            await plugin._await_sync_external(
                create,
                name="late-model-close-failure",
                timeout_s=0.01,
                late_result_disposer=model_plugin_module._dispose_unopened_component,
            )
        release.set()
        await _until(lambda: plugin.status.active_orphaned_tasks == 0)
        assert plugin.status.cleanup_failures == ("late_result_dispose:RuntimeError",)
        assert plugin.status.last_error_code == "late_result_dispose:RuntimeError"
        await plugin.close()
        assert plugin.state is ProducerState.CLOSED

    asyncio.run(scenario())


def test_worker_cancel_failure_escalates_to_kernel_stop() -> None:
    async def scenario() -> None:
        kernel = _FailClosedKernel()
        plugin = ModelPlugin(_binding("tcp://127.0.0.1:1"), loader=_DirectLoader())
        handle = ExecutionHandle("active-model-chunk", "model-session", (_ARM,))
        plugin._kernel = kernel  # type: ignore[assignment]
        plugin._active = handle
        plugin._status.active_chunk_id = handle.chunk_id
        with pytest.raises(RuntimeError, match="injected worker failure"):
            await plugin._run()
        status = plugin.status
        assert status.lifecycle == ProducerState.STOPPED.value
        assert status.last_error_code == "RuntimeError;cancel_failed:RuntimeError"
        assert status.active_chunk_id is None
        assert kernel.cancel_calls == 1
        assert kernel.stop_calls == 1

    asyncio.run(scenario())


async def _terminate_service(process: asyncio.subprocess.Process) -> None:
    """Stop the reference service without cancelling its subprocess waiter."""

    if process.returncode is None:
        process.terminate()
    try:
        await _until(lambda: process.returncode is not None, timeout_s=2.0)
    except TimeoutError:
        if process.returncode is None:
            process.kill()
        await _until(lambda: process.returncode is not None, timeout_s=2.0)
    await process.communicate()


async def _wait_chunk_admitted(session: _AsyncSession, chunk_id: str, *, timeout_s: float = 2.0):
    """Return only after authority has retained the canonical ChunkTicket."""

    loop = asyncio.get_running_loop()
    deadline = loop.time() + timeout_s
    while True:
        remaining = deadline - loop.time()
        if remaining <= 0.0:
            raise TimeoutError(f"chunk {chunk_id!r} was not admitted")
        try:
            return await session.query(chunk_id, remaining)
        except ControlSessionError as error:
            if f"unknown chunk {chunk_id!r}" not in str(error):
                raise
            await asyncio.sleep(0.001)


def test_out_of_process_model_host_real_core_exact_40_20_preemption(tmp_path: Path) -> None:
    async def scenario() -> None:
        service_process, endpoint = await _start_service(tmp_path)
        backend = _Backend()
        actuation = _Actuation(backend)
        holder: dict[str, RuntimeKernel] = {}
        executor = ControlChunkExecutor(
            "run-model",
            controller_registry=default_passthrough_registry(),
            dependency_provider=_DependencyProvider(),
            authority_submitter=lambda command, **kwargs: holder["runtime"].submit_authority(command, **kwargs),
        )
        runtime = RuntimeKernel(
            SimpleNamespace(runtime={"seed": 7, "physics_hz": 60.0}),
            backend,
            run_id="run-model",
            authority_participants=(ControlAuthorityDriver(executor, actuation).participant_spec(),),
        )
        holder["runtime"] = runtime
        descriptor = ObservationDescriptor(
            key=ObservationKey(_CHANNEL),
            entity_id=EntityId("robots.droid"),
            schema="joint.position@1",
            shape=(13,),
            dtype="float64",
            frame="none",
            unit="rad",
            provider="unirobosim.joint-state",
            provider_version="1",
        )
        runtime.observations.register(BackendObservationProvider(descriptor))
        executor.request_start().result(1.0)
        runtime.prepare(timeout=1.0)
        runtime.start(timeout=1.0)
        # Deterministic authority-clock mode is selected once for the whole
        # vertical. The Model Host has no runtime pause API and cannot use a
        # sim tick, task counter, or fixture callback as its preemption trigger.
        runtime.pause(timeout=1.0)
        runtime.reset(timeout=1.0)
        root = (
            ControlService(executor)
            .bind_session_factory(
                SessionPolicy(
                    principal_id="plugin:model",
                    source_id="model",
                    allowed_resources=ResourceSet((_ARM,)),
                    observation_channels=(_CHANNEL,),
                    precedence_tier=0,
                    may_preempt=True,
                    max_observation_age_sim_s=0.25,
                )
            )
            .open_session()
        )
        session = _AsyncSession(root)
        binding = _binding(endpoint)
        plugin = ModelPlugin(binding) if _INSTALLED_CONFORMANCE else ModelPlugin(binding, loader=_DirectLoader())
        context = PluginRuntimeContext(
            "run-model",
            "b" * 64,
            binding,
            PluginServices({"control": _ControlService(session), "control.targets": _Targets()}),
        )
        try:
            await plugin.prepare(context)
            await plugin.start()

            # Admission is an authority mutation, so advance only until the
            # first canonical chunk has been admitted.
            for _ in range(10):
                await asyncio.to_thread(runtime.single_step, timeout=1.0)
                await asyncio.sleep(0.003)
                if plugin.status.admitted_chunks == 1:
                    break
            assert plugin.status.admitted_chunks == 1

            # Drive solely against the retained canonical ticket. Once it reaches
            # exactly 20, physics remains paused while the Host starts request two.
            predecessor = await _wait_chunk_admitted(session, "response-model-g2-r1")
            while predecessor.progress.applied_frames < 20:
                await asyncio.to_thread(runtime.single_step, timeout=1.0)
                assert predecessor.progress.applied_frames <= 20
            assert predecessor.progress.status is ChunkStatus.RUNNING
            await _until(lambda: plugin.status.requests == 2)

            # A successful query is the authority-admission barrier. No status
            # counter or wall-clock delay stands in for retained ticket state.
            await _until(lambda: plugin.status.responses == 2)
            successor = await _wait_chunk_admitted(session, "response-model-g2-r2")
            assert successor.progress.status is ChunkStatus.QUEUED
            assert successor.progress.applied_frames == 0
            assert predecessor.progress.status is ChunkStatus.RUNNING
            assert predecessor.progress.applied_frames == 20
            await asyncio.to_thread(runtime.single_step, timeout=1.0)
            await _until(lambda: plugin.status.preempted_chunks == 1 or plugin.status.last_error_code is not None)
            checkpoint = plugin.status
            assert checkpoint.last_error_code is None
            assert checkpoint.last_terminal_status == "preempted"
            assert checkpoint.last_terminal_applied_frames == 20
            assert checkpoint.last_preempted_chunk_id == "response-model-g2-r1"
            assert checkpoint.last_preempted_applied_frames == 20
            assert checkpoint.last_preempted_planned_frames == 40
            assert checkpoint.admitted_chunks == 2
            assert checkpoint.stale_responses == 0
            assert checkpoint.last_request_id == "model-g2-r2"
            assert checkpoint.last_response_request_id == checkpoint.last_request_id
            assert checkpoint.last_response_id == "response-model-g2-r2"
            # The fake remote deliberately uses a peer-local clock starting at
            # one. The Host records it only as diagnostics and uses its own
            # receive clock for deadline/provenance decisions.
            assert checkpoint.last_remote_produced_monotonic_ns == 2
            assert checkpoint.last_transport_received_monotonic_ns is not None
            assert checkpoint.last_transport_received_monotonic_ns > 2

            for _ in range(45):
                if plugin.status.completed_chunks == 1:
                    break
                await asyncio.to_thread(runtime.single_step, timeout=1.0)
                await asyncio.sleep(0.002)
            await plugin.wait_finished(2.0)
            assert plugin.status.completed_chunks == 1
            assert plugin.status.last_preempted_chunk_id == "response-model-g2-r1"
            assert plugin.status.last_preempted_applied_frames == 20
            assert plugin.status.last_preempted_planned_frames == 40
            chunk_ids = tuple(item[1] for item in actuation.applied)
            assert len(chunk_ids) == 60
            assert len(set(chunk_ids)) == 2
            assert sum(chunk_id.endswith("r1") for chunk_id in chunk_ids) == 20
            initial = np.asarray(_INITIAL[:7], dtype=np.float64)
            target_1 = np.asarray(_TARGET_1, dtype=np.float64)
            target_2 = np.asarray(_TARGET_2, dtype=np.float64)
            expected_first = np.asarray([initial + (target_1 - initial) * ((index + 1) / 40) for index in range(20)])
            expected_second = np.asarray(
                [expected_first[-1] + (target_2 - expected_first[-1]) * ((index + 1) / 40) for index in range(40)]
            )
            np.testing.assert_allclose(
                np.asarray([values for _, _, values in actuation.applied]),
                np.concatenate((expected_first, expected_second)),
                rtol=0.0,
                atol=1e-12,
            )
            final = plugin.status
            assert final.requests == final.responses == 2
            assert final.submitted_chunks == final.admitted_chunks == 2
            assert final.preempted_chunks == final.completed_chunks == 1
            assert final.rejected_chunks == final.stale_responses == final.progress_overruns == 0
            assert final.max_inflight_requests == 1 and final.inflight_requests == 0
            assert final.last_inference_latency_ms is not None and final.last_inference_latency_ms > 0.0
            assert final.last_terminal_status == "succeeded"
            assert final.last_terminal_applied_frames == 40
        finally:
            with suppress(Exception):
                await plugin.stop(PluginStopReason.RUNTIME_STOPPED)
            with suppress(Exception):
                await plugin.close()
            with suppress(Exception):
                await asyncio.to_thread(runtime.close, timeout=1.0)
            with suppress(Exception):
                await asyncio.to_thread(executor.request_close().result, 1.0)
            with suppress(Exception):
                await _terminate_service(service_process)

    asyncio.run(scenario())


def test_reset_discards_delayed_old_generation_before_any_chunk_admission(tmp_path: Path) -> None:
    async def scenario() -> None:
        service_process, endpoint = await _start_service(tmp_path, delay_first_s=0.1)
        backend = _Backend()
        actuation = _Actuation(backend)
        holder: dict[str, RuntimeKernel] = {}
        executor = ControlChunkExecutor(
            "run-reset",
            controller_registry=default_passthrough_registry(),
            dependency_provider=_DependencyProvider(),
            authority_submitter=lambda command, **kwargs: holder["runtime"].submit_authority(command, **kwargs),
        )
        runtime = RuntimeKernel(
            SimpleNamespace(runtime={"seed": 11, "physics_hz": 60.0}),
            backend,
            run_id="run-reset",
            authority_participants=(ControlAuthorityDriver(executor, actuation).participant_spec(),),
        )
        holder["runtime"] = runtime
        descriptor = ObservationDescriptor(
            key=ObservationKey(_CHANNEL),
            entity_id=EntityId("robots.droid"),
            schema="joint.position@1",
            shape=(13,),
            dtype="float64",
            frame="none",
            unit="rad",
            provider="unirobosim.joint-state",
            provider_version="1",
        )
        runtime.observations.register(BackendObservationProvider(descriptor))
        executor.request_start().result(1.0)
        runtime.prepare(timeout=1.0)
        runtime.start(timeout=1.0)
        runtime.pause(timeout=1.0)
        runtime.reset(timeout=1.0)
        root = (
            ControlService(executor)
            .bind_session_factory(
                SessionPolicy(
                    principal_id="plugin:model",
                    source_id="model",
                    allowed_resources=ResourceSet((_ARM,)),
                    observation_channels=(_CHANNEL,),
                    precedence_tier=0,
                    may_preempt=True,
                    max_observation_age_sim_s=0.25,
                )
            )
            .open_session()
        )
        session = _AsyncSession(root)
        binding = _binding(endpoint, mode="sequential", max_requests=1)
        plugin = ModelPlugin(binding) if _INSTALLED_CONFORMANCE else ModelPlugin(binding, loader=_DirectLoader())
        context = PluginRuntimeContext(
            "run-reset",
            "c" * 64,
            binding,
            PluginServices({"control": _ControlService(session), "control.targets": _Targets()}),
        )
        try:
            await plugin.prepare(context)
            await plugin.start()
            await _until(lambda: plugin.status.requests == 1 and plugin.status.inflight_requests == 1)

            # Reset while request g2-r1 is still executing in the independent
            # service. Core currently exposes no lightweight generation event,
            # so the Host fences the response before decode/submission instead
            # of polling a full observation every millisecond.
            await asyncio.to_thread(runtime.reset, timeout=1.0)
            await _until(lambda: plugin.status.stale_responses == 1 and plugin.status.requests == 2)
            await _until(lambda: plugin.status.responses == 1 and plugin.status.submitted_chunks == 1)
            checkpoint = plugin.status
            assert checkpoint.generation == 3
            assert checkpoint.last_request_id == "model-g3-r2"
            assert checkpoint.last_response_request_id == "model-g3-r2"
            assert checkpoint.last_response_id == "response-model-g3-r2"
            assert checkpoint.last_remote_produced_monotonic_ns == 2

            for _ in range(50):
                if plugin.status.completed_chunks == 1:
                    break
                await asyncio.to_thread(runtime.single_step, timeout=1.0)
                await asyncio.sleep(0.002)
            await plugin.wait_finished(2.0)
            assert plugin.status.submitted_chunks == 1
            assert plugin.status.admitted_chunks == 1
            assert plugin.status.completed_chunks == 1
            assert plugin.status.stale_responses == 1
            assert len(actuation.applied) == 40
            assert {chunk_id for _, chunk_id, _ in actuation.applied} == {"response-model-g3-r2"}
        finally:
            with suppress(Exception):
                await plugin.stop(PluginStopReason.RUNTIME_STOPPED)
            with suppress(Exception):
                await plugin.close()
            with suppress(Exception):
                await asyncio.to_thread(runtime.close, timeout=1.0)
            with suppress(Exception):
                await asyncio.to_thread(executor.request_close().result, 1.0)
            with suppress(Exception):
                await _terminate_service(service_process)

    asyncio.run(scenario())


def test_remote_failure_cancels_the_host_owned_active_chunk_and_keeps_session_open(tmp_path: Path) -> None:
    async def scenario() -> None:
        service_process, endpoint = await _start_service(tmp_path)
        backend = _Backend()
        actuation = _Actuation(backend)
        holder: dict[str, RuntimeKernel] = {}
        executor = ControlChunkExecutor(
            "run-model-fail-safe",
            controller_registry=default_passthrough_registry(),
            dependency_provider=_DependencyProvider(),
            authority_submitter=lambda command, **kwargs: holder["runtime"].submit_authority(command, **kwargs),
        )
        runtime = RuntimeKernel(
            SimpleNamespace(runtime={"seed": 17, "physics_hz": 60.0}),
            backend,
            run_id="run-model-fail-safe",
            authority_participants=(ControlAuthorityDriver(executor, actuation).participant_spec(),),
        )
        holder["runtime"] = runtime
        runtime.observations.register(
            BackendObservationProvider(
                ObservationDescriptor(
                    key=ObservationKey(_CHANNEL),
                    entity_id=EntityId("robots.droid"),
                    schema="joint.position@1",
                    shape=(13,),
                    dtype="float64",
                    frame="none",
                    unit="rad",
                    provider="unirobosim.joint-state",
                    provider_version="1",
                )
            )
        )
        executor.request_start().result(1.0)
        runtime.prepare(timeout=1.0)
        runtime.start(timeout=1.0)
        runtime.pause(timeout=1.0)
        runtime.reset(timeout=1.0)
        root = (
            ControlService(executor)
            .bind_session_factory(
                SessionPolicy(
                    principal_id="plugin:model-fail-safe",
                    source_id="model",
                    allowed_resources=ResourceSet((_ARM,)),
                    observation_channels=(_CHANNEL,),
                    precedence_tier=0,
                    may_preempt=True,
                    max_observation_age_sim_s=0.25,
                )
            )
            .open_session()
        )
        session = _AsyncSession(root)
        binding = _binding(endpoint)
        plugin = ModelPlugin(binding) if _INSTALLED_CONFORMANCE else ModelPlugin(binding, loader=_DirectLoader())
        context = PluginRuntimeContext(
            "run-model-fail-safe",
            "d" * 64,
            binding,
            PluginServices({"control": _ControlService(session), "control.targets": _Targets()}),
        )
        try:
            await plugin.prepare(context)
            await plugin.start()
            for _ in range(10):
                await asyncio.to_thread(runtime.single_step, timeout=1.0)
                await asyncio.sleep(0.003)
                if plugin.status.admitted_chunks == 1:
                    break
            assert plugin.status.admitted_chunks == 1

            await _terminate_service(service_process)
            for _ in range(40):
                await asyncio.to_thread(runtime.single_step, timeout=1.0)
                await asyncio.sleep(0.003)
                if plugin.status.last_error_code is not None:
                    break
            await _until(lambda: plugin.status.last_error_code is not None)
            checkpoint = plugin.status
            assert checkpoint.requests == 2
            assert checkpoint.responses == 1
            assert checkpoint.last_error_code is not None
            assert "cancel_failed" not in checkpoint.last_error_code
            assert checkpoint.last_terminal_status == "cancelled"
            # The transport failure is discovered after the 20-frame request
            # boundary. Cancellation is serialized through the next authority
            # boundary, so scheduler ordering permits zero or one final frame.
            assert checkpoint.last_terminal_applied_frames in {20, 21}
            assert checkpoint.active_chunk_id is None
            assert not session.closed
            await session.heartbeat(1.0)

            applied_after_cancel = len(actuation.applied)
            assert applied_after_cancel == checkpoint.last_terminal_applied_frames
            for _ in range(8):
                await asyncio.to_thread(runtime.single_step, timeout=1.0)
            assert len(actuation.applied) == applied_after_cancel
            assert not session.closed
        finally:
            with suppress(Exception):
                await plugin.stop(PluginStopReason.FAILED)
            with suppress(Exception):
                await plugin.close()
            with suppress(Exception):
                await asyncio.to_thread(runtime.close, timeout=1.0)
            with suppress(Exception):
                await asyncio.to_thread(executor.request_close().result, 1.0)
            with suppress(Exception):
                await _terminate_service(service_process)

    asyncio.run(scenario())


def test_inference_deadline_bounds_a_nonresponsive_remote_without_closing_the_session(tmp_path: Path) -> None:
    async def scenario() -> None:
        service_process, endpoint = await _start_service(tmp_path, delay_first_s=0.2)
        backend = _Backend()
        actuation = _Actuation(backend)
        holder: dict[str, RuntimeKernel] = {}
        executor = ControlChunkExecutor(
            "run-model-timeout",
            controller_registry=default_passthrough_registry(),
            dependency_provider=_DependencyProvider(),
            authority_submitter=lambda command, **kwargs: holder["runtime"].submit_authority(command, **kwargs),
        )
        runtime = RuntimeKernel(
            SimpleNamespace(runtime={"seed": 19, "physics_hz": 60.0}),
            backend,
            run_id="run-model-timeout",
            authority_participants=(ControlAuthorityDriver(executor, actuation).participant_spec(),),
        )
        holder["runtime"] = runtime
        runtime.observations.register(
            BackendObservationProvider(
                ObservationDescriptor(
                    key=ObservationKey(_CHANNEL),
                    entity_id=EntityId("robots.droid"),
                    schema="joint.position@1",
                    shape=(13,),
                    dtype="float64",
                    frame="none",
                    unit="rad",
                    provider="unirobosim.joint-state",
                    provider_version="1",
                )
            )
        )
        executor.request_start().result(1.0)
        runtime.prepare(timeout=1.0)
        runtime.start(timeout=1.0)
        runtime.pause(timeout=1.0)
        runtime.reset(timeout=1.0)
        root = (
            ControlService(executor)
            .bind_session_factory(
                SessionPolicy(
                    principal_id="plugin:model-timeout",
                    source_id="model",
                    allowed_resources=ResourceSet((_ARM,)),
                    observation_channels=(_CHANNEL,),
                    precedence_tier=0,
                    may_preempt=True,
                    max_observation_age_sim_s=0.25,
                )
            )
            .open_session()
        )
        session = _AsyncSession(root)
        binding = _binding(endpoint, max_requests=1, inference_timeout_s=0.02)
        plugin = ModelPlugin(binding) if _INSTALLED_CONFORMANCE else ModelPlugin(binding, loader=_DirectLoader())
        context = PluginRuntimeContext(
            "run-model-timeout",
            "e" * 64,
            binding,
            PluginServices({"control": _ControlService(session), "control.targets": _Targets()}),
        )
        started = asyncio.get_running_loop().time()
        try:
            await plugin.prepare(context)
            await plugin.start()
            await _until(lambda: plugin.status.last_error_code is not None, timeout_s=0.5)
            elapsed = asyncio.get_running_loop().time() - started
            assert elapsed < 0.5
            assert plugin.status.last_error_code == "TimeoutError"
            assert plugin.status.requests == 1
            assert plugin.status.responses == 0
            assert plugin.status.submitted_chunks == 0
            assert plugin.status.active_chunk_id is None
            assert not actuation.applied
            assert not session.closed
            await session.heartbeat(1.0)
        finally:
            with suppress(Exception):
                await plugin.stop(PluginStopReason.FAILED)
            with suppress(Exception):
                await plugin.close()
            with suppress(Exception):
                await asyncio.to_thread(runtime.close, timeout=1.0)
            with suppress(Exception):
                await asyncio.to_thread(executor.request_close().result, 1.0)
            with suppress(Exception):
                await _terminate_service(service_process)

    asyncio.run(scenario())


def test_host_waits_for_configured_sdk_channels_before_first_request() -> None:
    """An SDK camera configured as required may arrive after robot joints."""

    async def scenario() -> None:
        adapter = _WrappedAdapter()
        plugin, context, token = _unit_plugin(adapter, _CountingTransport())
        assert plugin._config is not None
        policy = replace(plugin._config.policy, config={"required_channels": ("sensors.camera.camera.rgb",)})
        scheduling = replace(plugin._config.scheduling, observation_timeout_s=0.01)
        plugin._config = replace(plugin._config, policy=policy, scheduling=scheduling)
        with pytest.raises(model_plugin_module.ModelObservationTimeout, match=r"sensors\.camera\.camera\.rgb=absent"):
            await plugin._wait_for_observation(context, token)
        assert plugin._kernel is not None
        assert plugin._kernel.observe_calls > 0

    asyncio.run(scenario())


def test_sequential_host_stops_after_expired_chunk_without_next_infer(monkeypatch: pytest.MonkeyPatch) -> None:
    """A wall-clock lease expiry must not silently skip the next policy horizon."""

    async def scenario() -> None:
        plugin, context, token = _unit_plugin(_WrappedAdapter(), _CountingTransport())
        handle = ExecutionHandle("expired-chunk", "session-model", ResourceSet((_ARM,)))
        result = ChunkResult(
            chunk_id=handle.chunk_id,
            session_id=handle.session_id,
            status=ChunkStatus.EXPIRED,
            accepted_sequence=1,
            accepted_tick=1,
            started_tick=2,
            finished_tick=31,
            planned_frames=80,
            applied_batches=30,
            applied_frames=60,
            track_results=(
                TrackResult("base", 40, 30, 30, 29),
                TrackResult("right", 40, 30, 30, 29),
            ),
            final_observation=None,
            reason_code="control.lease_expired",
        )
        calls = {"infer": 0}

        async def infer(self, context, generation_token):
            del self, context, generation_token
            calls["infer"] += 1
            return object()

        async def submit(self, cycle, *, replaced):
            del self, cycle
            assert replaced is None
            return handle

        class TerminalKernel:
            state = ProducerState.PREPARED

            async def wait_terminal(self, submitted):
                assert submitted is handle
                return result

        monkeypatch.setattr(ModelPlugin, "_infer", infer)
        monkeypatch.setattr(ModelPlugin, "_submit_cycle", submit)
        plugin._kernel = TerminalKernel()  # type: ignore[assignment]
        with pytest.raises(
            model_plugin_module.ModelSequentialChunkFailed,
            match=r"expired \(control\.lease_expired\): applied 60/80 frames",
        ):
            await plugin._run_sequential(context, token)
        assert calls["infer"] == 1
        assert plugin.status.last_terminal_status == "expired"
        assert plugin.status.last_terminal_applied_frames == 60

    asyncio.run(scenario())


@pytest.mark.parametrize("case", ["success", "initial", "timeout", "cancel", "reset", "invalid_response", "manual_pause"])
@pytest.mark.parametrize("horizon", [2, 40])
def test_product_freeze_uses_real_authority_and_owned_admission(tmp_path, monkeypatch, case, horizon):
    """No fixture pause/single-step: the product Host owns every frozen interval."""
    from dataclasses import replace

    from fastsim.application.physics_hold import PhysicsHoldGrant
    from fastsim.runtime import RuntimeOptions, RuntimeService, RuntimeState

    class Token:
        def require_active(self, service_id):
            pass

    class OwnedSession(_AsyncSession):
        def __init__(self, root):
            super().__init__(root)
            self._executions = {}

        async def submit(self, chunk, **kwargs):
            submission = await super().submit(chunk, **kwargs)
            self._executions[chunk.chunk_id] = submission
            return submission

    class Events:
        service_id = "fastsim.event.publish@1"

        def __init__(self):
            self.rows = []

        def publish(self, topic, payload):
            self.rows.append(dict(payload))

    async def scenario():
        process, endpoint = await _start_service(tmp_path, delay_first_s=0.2)
        backend = _Backend()
        actuation = _Actuation(backend)
        holder = {}
        executor = ControlChunkExecutor(
            "run-model",
            controller_registry=default_passthrough_registry(),
            dependency_provider=_DependencyProvider(),
            authority_submitter=lambda command, **kw: holder["runtime"].submit_authority(command, **kw),
        )
        runtime = RuntimeKernel(
            SimpleNamespace(runtime={"seed": 7, "physics_hz": 60.0}),
            backend,
            run_id="run-model",
            options=RuntimeOptions(step_pacing_seconds=0.001),
            authority_participants=(ControlAuthorityDriver(executor, actuation).participant_spec(),),
        )
        holder["runtime"] = runtime
        runtime.observations.register(
            BackendObservationProvider(
                ObservationDescriptor(
                    key=ObservationKey(_CHANNEL),
                    entity_id=EntityId("robots.droid"),
                    schema="joint.position@1",
                    shape=(13,),
                    dtype="float64",
                    frame="none",
                    unit="rad",
                    provider="unirobosim.joint-state",
                    provider_version="1",
                )
            )
        )
        executor.request_start().result(1)
        runtime.prepare(1)
        if case != "initial":
            runtime.start(1)
        session = OwnedSession(
            ControlService(executor)
            .bind_session_factory(
                SessionPolicy(
                    principal_id="plugin:model",
                    source_id="model",
                    allowed_resources=ResourceSet((_ARM,)),
                    observation_channels=(_CHANNEL,),
                    precedence_tier=0,
                    may_preempt=True,
                    max_observation_age_sim_s=0.25,
                )
            )
            .open_session()
        )
        binding = _binding(
            endpoint, mode="sequential", max_requests=3, inference_timeout_s=0.01 if case == "timeout" else 2
        )
        config = dict(binding.config)
        config["scheduling"] = dict(config["scheduling"], pause_simulation_during_inference=True,
                                    horizon_frames=horizon, trigger_after_applied_frames=1)
        config["policy"] = dict(config["policy"], config={"joint_indices": tuple(range(7)), "horizon_frames": horizon})
        binding = replace(binding, config=freeze(config))
        physics = PhysicsHoldGrant(RuntimeService(runtime), Token(), SimpleNamespace(_sessions=[session]), (_CHANNEL,))
        events = Events()
        if case == "invalid_response":

            def reject_response(*args, **kwargs):
                raise ValueError("invalid response basis")

            monkeypatch.setattr(model_plugin_module, "validate_response_basis", reject_response)
        plugin = ModelPlugin(binding, loader=_DirectLoader())
        context = PluginRuntimeContext(
            "run-model",
            "b" * 64,
            binding,
            PluginServices(
                {
                    "control": _ControlService(session),
                    "control.targets": _Targets(),
                    "physics.hold": physics,
                    "event.publish": events,
                }
            ),
        )
        try:
            await plugin.prepare(context)
            await plugin.start()
            if case == "initial":
                assert plugin._physics_hold.tick == 0
                runtime.start(1)
            if case in ("cancel", "reset", "manual_pause"):
                await _until(lambda: plugin.status.inflight_requests == 1, timeout_s=1)
                frozen = runtime.snapshot
                if case == "reset":
                    runtime.reset(2)
                    with pytest.raises(model_plugin_module.PluginContractError, match="generation changed"):
                        await plugin.wait_finished(5)
                    assert runtime.snapshot.generation != frozen.generation
                    assert not physics.holds and plugin.status.admitted_chunks == 0
                    assert not actuation.applied
                elif case == "manual_pause":
                    runtime.pause(2)
                    await _until(lambda: plugin.status.admitted_chunks == 1, timeout_s=2)
                    await asyncio.sleep(0.02)
                    assert runtime.snapshot.tick == frozen.tick
                    assert runtime.state is RuntimeState.PAUSED and not actuation.applied
                    await plugin.stop(PluginStopReason.RUNTIME_STOPPED)
                    assert runtime.state is RuntimeState.PAUSED and not physics.holds
                else:
                    await plugin.stop(PluginStopReason.RUNTIME_STOPPED)
                    await asyncio.sleep(0.02)
                    assert runtime.snapshot.tick == frozen.tick
                    assert runtime.state is RuntimeState.PAUSED and not physics.holds
                    assert plugin.status.admitted_chunks == 0 and not actuation.applied
            elif case in ("timeout", "invalid_response"):
                with pytest.raises(TimeoutError if case == "timeout" else ValueError):
                    await plugin.wait_finished(5)
                assert runtime.state is RuntimeState.PAUSED
                assert not physics.holds
                assert plugin.status.admitted_chunks == 0
            else:
                await plugin.wait_finished(5)
                rows = [r for r in events.rows if r["phase"] == "admitted"]
                assert len(rows) == 3
                assert all(r["tick_delta"] == 0 and r["sim_time_delta_s"] == 0 for r in rows)
                assert rows[0]["freeze_wall_s"] >= 0.2
                terminal = [r for r in events.rows if r["phase"] == "terminal"]
                assert len(terminal) == 3 and all(r["physics_tick"] == r["finished_tick"] for r in terminal)
                begins = [r for r in events.rows if r["phase"] == "begin"]
                if case == "initial":
                    assert begins[0]["physics_tick"] == 0
                assert all(terminal[i]["physics_tick"] - begins[i]["physics_tick"] == horizon for i in range(3))
                assert all(begins[i + 1]["physics_tick"] == terminal[i]["physics_tick"] for i in range(2))
                final = runtime.snapshot.tick
                await asyncio.sleep(0.02)
                assert runtime.snapshot.tick == final
                with pytest.raises(ValueError):
                    await physics.execute(plugin._physics_hold, "not-owned", "not-owned")
        finally:
            await plugin.stop(PluginStopReason.RUNTIME_STOPPED)
            await plugin.close()
            runtime.close(2)
            executor.request_close().result(2)
            process.terminate()
            await process.wait()

    asyncio.run(scenario())
