from __future__ import annotations

import asyncio
import hashlib
import io
import math
import struct
import threading
from collections import deque
from dataclasses import dataclass
from types import SimpleNamespace

import pytest
from fastsim.api.output import RunOutputCommitReceipt
from fastsim.api.recording import RunCompletionRequest, RunTerminalPolicy
from fastsim.application.recording_services import RunLifecycleEnvelope
from fastsim.application.terminal import RunTerminalCoordinator
from fastsim.plan import freeze
from fastsim.plugins import PluginBinding, PluginRuntimeContext, PluginServices, PluginStopReason
from fastsim.runtime import (
    ArticulationRenderState,
    CommittedTickEnvelope,
    EntityId,
    Freshness,
    ObservationChannelEnvelope,
    ObservationChannelGenerationBarrier,
    ObservationKey,
    ObservationSample,
    ObservationSnapshot,
    ParticleFluidRenderState,
    RecordedRenderStateEnvelope,
    RigidRenderState,
    SubscriptionOverflowPolicy,
)
from fastsim_recording_format import FSRReader, FSRTypedReader, RGBFrame

from fastsim_plugin_record.config import RecordConfigurationError
from fastsim_plugin_record.model import CaptureItem, LaneName, StreamSpec
from fastsim_plugin_record.plugin import RecordPlugin
from fastsim_plugin_record.pumps import (
    SOURCE_CONTROL,
    SOURCE_EVENTS,
    SOURCE_LIFECYCLE,
    PumpEmission,
    ReplayProvenanceTracker,
    TerminalSemanticCut,
)
from fastsim_plugin_record.streams import (
    CONTROL_SUBMITTED_STREAM_ID,
    LIFECYCLE_STREAM_ID,
    PLUGIN_EVENT_STREAM_ID,
)

_CAMERA_DIGEST = "c" * 64
_CAMERA_RGB = "sensors.overview.camera.rgb"
_CAMERA_K = "sensors.overview.camera.intrinsics"
_CAMERA_T = "sensors.overview.camera.extrinsics.translation"
_CAMERA_Q = "sensors.overview.camera.extrinsics.quaternion_xyzw"


def camera_config(*, required: bool = True) -> dict[str, object]:
    return {
        "overview": {
            "rgb": _CAMERA_RGB,
            "intrinsics": _CAMERA_K,
            "translation": _CAMERA_T,
            "quaternion_xyzw": _CAMERA_Q,
            "required": required,
            "every_n_samples": 1,
        }
    }


def camera_calibration() -> dict[str, object]:
    return {
        "calibration_digest": _CAMERA_DIGEST,
        "distortion_model": "none",
        "distortion_parameters": [],
        "far_plane_m": 20.0,
        "height_px": 2,
        "horizontal_fov_degrees": 58.0,
        "near_plane_m": 0.05,
        "optical_frame_convention": "opencv",
        "parent_entity_id": "robots.droid",
        "parent_link_name": "camera_link",
        "pixel_convention": "center",
        "pose_orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
        "pose_position_m": [0.1, 0.0, 0.8],
        "projection_model": "pinhole",
        "width_px": 3,
    }


def camera_manifest() -> tuple[dict[str, object], ...]:
    calibration = camera_calibration()

    def descriptor(
        key: str,
        schema: str,
        dtype: str,
        shape: list[int],
        unit: str,
        frame: str,
    ) -> dict[str, object]:
        return {
            "key": key,
            "entity_id": "sensors.overview",
            "schema": schema,
            "dtype": dtype,
            "shape": shape,
            "unit": unit,
            "frame": frame,
            "provenance": calibration,
        }

    return (
        descriptor(_CAMERA_RGB, "sensor.camera.rgb@1", "uint8", [2, 3, 3], "pixel", "sensor"),
        descriptor(_CAMERA_K, "sensor.camera.intrinsics@1", "float64", [3, 3], "pixel", "sensor"),
        descriptor(_CAMERA_T, "sensor.camera.extrinsics-translation@1", "float64", [3], "m", "world"),
        descriptor(
            _CAMERA_Q,
            "sensor.camera.extrinsics-quaternion-xyzw@1",
            "float64",
            [4],
            "dimensionless",
            "world",
        ),
    )


def camera_envelope(
    channel: str,
    *,
    value: object | None,
    schema: str,
    dtype: str,
    shape: tuple[int, ...],
    unit: str,
    frame: str,
    record_sequence: int,
    channel_sequence: int,
    capture_sequence: int | None = None,
    generation: int = 1,
    tick: int = 0,
    observation_sequence: int = 1,
    calibration: dict[str, object] | None = None,
) -> ObservationChannelEnvelope:
    sample = ObservationSample(
        key=ObservationKey(channel),
        entity_id=EntityId("sensors.overview"),
        value=value,
        schema=schema,
        schema_version="1",
        shape=shape,
        dtype=dtype,
        frame=frame,
        unit=unit,
        provider="unirobosim.camera",
        provider_version="1",
        run_id="run-1",
        generation=generation,
        sim_tick=tick,
        sim_time_s=tick / 60.0,
        sequence=observation_sequence,
        captured_monotonic_ns=1234 + channel_sequence,
        provenance=camera_calibration() if calibration is None else calibration,
        freshness=Freshness.MISSING if value is None else Freshness.FRESH,
    )
    return ObservationChannelEnvelope(
        run_id="run-1",
        generation=generation,
        sim_tick=tick,
        sim_time_s=tick / 60.0,
        sequence=observation_sequence,
        channel_sequence=channel_sequence,
        captured_monotonic_ns=1234 + channel_sequence,
        sample=sample,
        record_sequence=record_sequence,
        capture_sequence=channel_sequence if capture_sequence is None else capture_sequence,
    )


def runtime_config(
    *,
    observation_mode: str = "none",
    cameras: dict[str, object] | None = None,
    integrity: str = "structural",
    render_state: bool = False,
    render_state_rate_hz: float = 30.0,
    geometry: bool = False,
    geometry_rate_hz: float = 30.0,
) -> dict[str, object]:
    return {
        "integrity": integrity,
        "output": {"name": "record.fsr"},
        "streams": {
            "lifecycle": True,
            "events": True,
            "control": True,
            "observations": {"mode": observation_mode, "include": {}},
            "cameras": {} if cameras is None else cameras,
            "render_state": {"enabled": render_state, "rate_hz": render_state_rate_hz},
            "geometry": {"enabled": geometry, "rate_hz": geometry_rate_hz},
        },
        "queues": {
            "critical": {"max_items": 64, "max_bytes": 8_388_608, "overload": "fail_run"},
            "numeric": {"max_items": 8, "max_bytes": 1_048_576, "overload": "fail_run"},
            "media": {"max_items": 8, "max_bytes": 1_048_576, "overload": "fail_run"},
        },
        "batching": {"max_items": 8, "max_bytes": 1_048_576, "max_sim_duration_s": 1.0},
        "finalize": {"requested_timeout_s": 5.0, "preserve_incomplete": True, "postprocessors": {}},
    }


def binding(
    *,
    observation_mode: str = "none",
    cameras: dict[str, object] | None = None,
    integrity: str = "structural",
    render_state: bool = False,
    render_state_rate_hz: float = 30.0,
    geometry: bool = False,
    geometry_rate_hz: float = 30.0,
) -> PluginBinding:
    return PluginBinding(
        instance="record",
        component=freeze(
            {
                "identity": "plugin://fastsim/record",
                "version": "0.3.23",
                "variant": "*",
                "manifest_sha256": "a" * 64,
            }
        ),
        role="data_consumer",
        requirements=freeze({}),
        bindings=freeze({}),
        access=freeze({}),
        session=freeze({}),
        config=freeze(
            runtime_config(
                observation_mode=observation_mode,
                cameras=cameras,
                integrity=integrity,
                render_state=render_state,
                render_state_rate_hz=render_state_rate_hz,
                geometry=geometry,
                geometry_rate_hz=geometry_rate_hz,
            )
        ),
    )


class FakeSubscription:
    def __init__(self, bootstrap: tuple[object, ...] = ()) -> None:
        self._items = deque(bootstrap)
        self._condition = threading.Condition()
        self._closed = False
        self._dropped = 0

    @property
    def closed(self) -> bool:
        with self._condition:
            return self._closed

    @property
    def dropped(self) -> int:
        with self._condition:
            return self._dropped

    def emit(self, value: object) -> None:
        with self._condition:
            assert not self._closed
            self._items.append(value)
            self._condition.notify_all()

    def get(self, timeout: float | None = None) -> object:
        with self._condition:
            ready = self._condition.wait_for(lambda: bool(self._items) or self._closed, timeout)
            if not ready:
                raise TimeoutError
            if self._items:
                return self._items.popleft()
            raise RuntimeError("subscription closed")

    def close(self) -> None:
        with self._condition:
            self._closed = True
            self._condition.notify_all()


class FakeFinalizerHandle:
    def __init__(self) -> None:
        self.effective_timeout_s = 5.0
        self.activated = False
        self.results: list[object] = []

    def activate(self) -> None:
        self.activated = True

    def complete(self, result: object) -> object:
        assert self.activated
        if self.results:
            assert self.results[-1] == result
            return self.results[-1]
        self.results.append(result)
        return result


class FakeLifecycleService:
    service_id = "fastsim.run.lifecycle@1"

    def __init__(
        self,
        bootstrap: tuple[object, ...],
        *,
        fail_subscribe: bool = False,
        fail_finalizer: bool = False,
    ) -> None:
        self.subscription = FakeSubscription(bootstrap)
        self.handle = FakeFinalizerHandle()
        self.fail_subscribe = fail_subscribe
        self.fail_finalizer = fail_finalizer
        self.subscribe_kwargs: dict[str, object] | None = None

    def subscribe(self, **kwargs: object) -> FakeSubscription:
        if self.fail_subscribe:
            raise RuntimeError("injected lifecycle subscribe failure")
        self.subscribe_kwargs = kwargs
        return self.subscription

    def register_finalizer(self, request: object) -> FakeFinalizerHandle:
        assert request.required is True
        if self.fail_finalizer:
            raise RuntimeError("injected finalizer registration failure")
        return self.handle


class ActiveToken:
    def require_active(self, service_id: str) -> None:
        assert service_id == "fastsim.run.lifecycle@1"


class CoordinatorLifecycleService:
    service_id = "fastsim.run.lifecycle@1"

    def __init__(self, bootstrap: tuple[object, ...], coordinator: RunTerminalCoordinator) -> None:
        self.subscription = FakeSubscription(bootstrap)
        self.coordinator = coordinator
        self.handle: object | None = None
        self.token = ActiveToken()

    def subscribe(self, **kwargs: object) -> FakeSubscription:
        assert kwargs["replay_history"] is True
        assert kwargs["from_record_sequence"] == 1
        return self.subscription

    def register_finalizer(self, request: object) -> object:
        self.handle = self.coordinator.register_finalizer(
            "record",
            "data_consumer",
            request,
            token=self.token,
            service_id=self.service_id,
        )
        return self.handle

    def request_completion(self, request: RunCompletionRequest) -> object:
        return self.coordinator.request_completion("record", request)

    @property
    def snapshot(self) -> object:
        return self.coordinator.snapshot()


class FakeSourceService:
    def __init__(
        self,
        service_id: str,
        *,
        fail_subscribe: bool = False,
        channels: tuple[str, ...] = (),
    ) -> None:
        self.service_id = service_id
        self.subscription = FakeSubscription()
        self.fail_subscribe = fail_subscribe
        self.channels = channels
        self.subscribe_kwargs: dict[str, object] | None = None
        self.subscribe_channels_kwargs: dict[str, object] | None = None

    def subscribe(self, **kwargs: object) -> FakeSubscription:
        if self.fail_subscribe:
            raise RuntimeError(f"injected {self.service_id} subscribe failure")
        self.subscribe_kwargs = kwargs
        return self.subscription

    def subscribe_channels(self, **kwargs: object) -> FakeSubscription:
        if self.fail_subscribe:
            raise RuntimeError(f"injected {self.service_id} channel subscribe failure")
        self.subscribe_channels_kwargs = kwargs
        return self.subscription


class FakeManifestService:
    service_id = "fastsim.run.manifest@1"

    def __init__(
        self,
        *,
        fail_get: bool = False,
        observations: tuple[dict[str, object], ...] = (),
    ) -> None:
        self.fail_get = fail_get
        self.observations = observations

    def get(self) -> dict[str, object]:
        if self.fail_get:
            raise RuntimeError("injected manifest failure")
        return {"run_id": "run-1", "observations": list(self.observations)}


class FakeWriteLease:
    def __init__(self) -> None:
        self.buffer = io.BytesIO()
        self.worker: int | None = None
        self.closed = False
        self.stall = threading.Event()
        self.write_stalled = threading.Event()
        self.release_write = threading.Event()

    @property
    def bytes_written(self) -> int:
        return len(self.buffer.getvalue())

    def handoff_to_worker(self, worker_identity: int) -> None:
        assert worker_identity == threading.get_ident()
        self.worker = worker_identity

    def write(self, data: memoryview) -> int:
        assert threading.get_ident() == self.worker
        if self.stall.is_set():
            self.write_stalled.set()
            assert self.release_write.wait(5.0)
        return self.buffer.write(data)

    def flush(self) -> None:
        assert threading.get_ident() == self.worker

    def close(self) -> None:
        assert threading.get_ident() == self.worker
        self.closed = True

    def force_close(self) -> None:
        self.closed = True


class FakeReadbackLease:
    def __init__(self, value: bytes, *, corrupt: bool = False) -> None:
        if corrupt:
            damaged = bytearray(value)
            damaged[-1] ^= 1
            value = bytes(damaged)
        self.buffer = io.BytesIO(value)
        self.worker: int | None = None
        self.closed = False

    @property
    def size_bytes(self) -> int:
        return len(self.buffer.getvalue())

    def handoff_to_worker(self, worker_identity: int) -> None:
        assert worker_identity == threading.get_ident()
        self.worker = worker_identity

    def readinto(self, buffer: memoryview) -> int:
        assert threading.get_ident() == self.worker
        return self.buffer.readinto(buffer)

    def seek(self, offset: int, whence: int = 0) -> int:
        assert threading.get_ident() == self.worker
        return self.buffer.seek(offset, whence)

    def tell(self) -> int:
        assert threading.get_ident() == self.worker
        return self.buffer.tell()

    def close(self) -> None:
        assert threading.get_ident() == self.worker
        self.closed = True


class FakeTransaction:
    def __init__(
        self,
        *,
        fail_open: bool = False,
        corrupt_readback: bool = False,
        integrity: str = "structural",
    ) -> None:
        self.transaction_id = "tx-1"
        self.logical_name = "record.fsr"
        self.integrity = integrity
        self.lease = FakeWriteLease()
        self.readback: FakeReadbackLease | None = None
        self.fail_open = fail_open
        self.corrupt_readback = corrupt_readback
        self.sealed = False
        self.validation: object | None = None
        self.commits = 0
        self.aborts: list[str] = []

    def open_stream(self) -> FakeWriteLease:
        if self.fail_open:
            raise RuntimeError("injected open_stream failure")
        return self.lease

    def seal(self, lease: object) -> None:
        assert lease is self.lease and self.lease.closed
        self.sealed = True

    def open_readback(self) -> FakeReadbackLease:
        assert self.sealed
        self.readback = FakeReadbackLease(self.lease.buffer.getvalue(), corrupt=self.corrupt_readback)
        return self.readback

    def confirm_validation(self, readback: object, receipt: object) -> None:
        assert readback is self.readback
        assert self.readback is not None and self.readback.closed
        self.validation = receipt

    def commit(self) -> RunOutputCommitReceipt:
        assert self.validation is not None
        self.commits += 1
        content = self.lease.buffer.getvalue()
        return RunOutputCommitReceipt(
            run_id="run-1",
            plugin_instance="record",
            transaction_id=self.transaction_id,
            logical_name=self.logical_name,
            format="fastsim-recording/1",
            bytes_written=len(content),
            integrity=self.integrity,
            sha256=None if self.integrity == "structural" else hashlib.sha256(content).hexdigest(),
            committed_monotonic_ns=1,
        )

    def abort(self, reason_code: str = "PLUGIN_ABORTED") -> object:
        self.aborts.append(reason_code)
        self.lease.release_write.set()
        self.lease.force_close()
        return reason_code


class FakeOutputService:
    service_id = "fastsim.run.output@1"

    def __init__(
        self,
        *,
        fail_begin: bool = False,
        fail_open: bool = False,
        corrupt_readback: bool = False,
        integrity: str = "structural",
    ) -> None:
        self.fail_begin = fail_begin
        self.transaction = FakeTransaction(
            fail_open=fail_open,
            corrupt_readback=corrupt_readback,
            integrity=integrity,
        )

    def begin_primary(self, logical_name: str, format: str, idempotency_key: str) -> FakeTransaction:
        assert logical_name == "record.fsr"
        assert format == "fastsim-recording/1"
        assert idempotency_key
        if self.fail_begin:
            raise RuntimeError("injected begin_primary failure")
        return self.transaction


@dataclass
class Harness:
    plugin: RecordPlugin
    context: PluginRuntimeContext
    lifecycle: FakeLifecycleService | CoordinatorLifecycleService
    control: FakeSourceService
    events: FakeSourceService
    observations: FakeSourceService | None
    output: FakeOutputService
    fluid: FakeSourceService | None = None
    render_state: FakeSourceService | None = None


def capture(
    stream: str,
    record: int,
    source: int,
    source_name: str,
    *,
    cut: TerminalSemanticCut | None = None,
    generation: int = 1,
) -> PumpEmission:
    value = CaptureItem(
        stream_id=stream,
        record_sequence=record,
        source_sequence=source,
        generation=generation,
        tick=record,
        sim_time_s=record / 60.0,
        payload=f"{source_name}-{source}".encode(),
        estimated_size_bytes=1024,
    )
    return PumpEmission(value, source_name, source, cut)


def lifecycle_envelope(
    *,
    record_sequence: int,
    lifecycle_sequence: int,
    event_kind: str,
    details: dict[str, object] | None = None,
) -> RunLifecycleEnvelope:
    committed = CommittedTickEnvelope(
        run_id="run-1",
        generation=1,
        sim_tick=0,
        sim_time_s=0.0,
        observation_sequence=1,
        captured_monotonic_ns=1,
    )
    return RunLifecycleEnvelope(
        record_sequence=record_sequence,
        lifecycle_sequence=lifecycle_sequence,
        run_id="run-1",
        plan_digest="b" * 64,
        event_kind=event_kind,
        runtime_state="paused" if event_kind == "terminal_semantic_cut" else "ready",
        published_monotonic_ns=lifecycle_sequence,
        committed=committed,
        details=freeze({} if details is None else details),
    )


def coordinator_harness(
    coordinator: RunTerminalCoordinator,
    *,
    corrupt_readback: bool = False,
) -> tuple[Harness, CoordinatorLifecycleService]:
    lifecycle = CoordinatorLifecycleService(
        (
            lifecycle_envelope(
                record_sequence=1,
                lifecycle_sequence=1,
                event_kind="prepared",
            ),
        ),
        coordinator,
    )
    control = FakeSourceService("fastsim.control.audit@1")
    events = FakeSourceService("fastsim.event.subscribe@1")
    manifest = FakeManifestService()
    output = FakeOutputService(corrupt_readback=corrupt_readback)
    plugin_binding = binding()
    context = PluginRuntimeContext(
        "run-1",
        "b" * 64,
        plugin_binding,
        PluginServices(
            {
                "control.audit": control,
                "event.subscribe": events,
                "run.lifecycle": lifecycle,
                "run.manifest": manifest,
                "run.output": output,
            }
        ),
    )
    target = Harness(RecordPlugin(plugin_binding), context, lifecycle, control, events, None, output)
    return target, lifecycle


def emit_terminal_cut(target: Harness) -> TerminalSemanticCut:
    target.control.subscription.emit(capture(CONTROL_SUBMITTED_STREAM_ID, 2, 1, SOURCE_CONTROL))
    target.events.subscription.emit(capture(PLUGIN_EVENT_STREAM_ID, 3, 1, SOURCE_EVENTS))
    cut = TerminalSemanticCut("run-1", 4, 2, 1, 1, 0)
    target.lifecycle.subscription.emit(
        lifecycle_envelope(
            record_sequence=4,
            lifecycle_sequence=2,
            event_kind="terminal_semantic_cut",
            details={
                "last_record_sequence": 4,
                "last_lifecycle_sequence": 2,
                "last_control_audit_sequence": 1,
                "last_plugin_event_sequence": 1,
                "last_observation_sequence": 0,
            },
        )
    )
    return cut


def harness(
    *,
    fail_lifecycle: bool = False,
    fail_control: bool = False,
    fail_events: bool = False,
    fail_manifest: bool = False,
    fail_begin: bool = False,
    fail_open: bool = False,
    fail_finalizer: bool = False,
    corrupt_readback: bool = False,
    observation_mode: str = "none",
    observation_manifest: tuple[dict[str, object], ...] = (),
    cameras: dict[str, object] | None = None,
    config_integrity: str = "structural",
    output_integrity: str = "structural",
    with_fluid: bool = False,
    with_render_state: bool = False,
    render_state_rate_hz: float = 30.0,
    with_geometry: bool = False,
    geometry_rate_hz: float = 30.0,
    geometry_service: object | None = None,
) -> Harness:
    lifecycle = FakeLifecycleService(
        (capture(LIFECYCLE_STREAM_ID, 1, 1, SOURCE_LIFECYCLE),),
        fail_subscribe=fail_lifecycle,
        fail_finalizer=fail_finalizer,
    )
    control = FakeSourceService("fastsim.control.audit@1", fail_subscribe=fail_control)
    events = FakeSourceService("fastsim.event.subscribe@1", fail_subscribe=fail_events)
    manifest = FakeManifestService(fail_get=fail_manifest, observations=observation_manifest)
    output = FakeOutputService(
        fail_begin=fail_begin,
        fail_open=fail_open,
        corrupt_readback=corrupt_readback,
        integrity=output_integrity,
    )
    observations = (
        FakeSourceService(
            "fastsim.observations@1",
            channels=tuple(str(descriptor["key"]) for descriptor in observation_manifest),
        )
        if observation_manifest
        else None
    )
    fluid = FakeSourceService("fastsim.fluid.audit@1") if with_fluid else None
    render_state = (
        FakeSourceService("fastsim.render-state.capture@1") if with_render_state or with_geometry else None
    )
    plugin_binding = binding(
        observation_mode=observation_mode,
        cameras=cameras,
        integrity=config_integrity,
        render_state=with_render_state,
        render_state_rate_hz=render_state_rate_hz,
        geometry=with_geometry,
        geometry_rate_hz=geometry_rate_hz,
    )
    service_values: dict[str, object] = {
        "control.audit": control,
        "event.subscribe": events,
        "run.lifecycle": lifecycle,
        "run.manifest": manifest,
        "run.output": output,
    }
    if observations is not None:
        service_values["observations"] = observations
    if fluid is not None:
        service_values["fluid.audit"] = fluid
    if render_state is not None:
        service_values["render.state.capture"] = render_state
    if geometry_service is not None:
        service_values["scene.geometry"] = geometry_service
    services = PluginServices(service_values)  # type: ignore[arg-type]
    context = PluginRuntimeContext("run-1", "b" * 64, plugin_binding, services)
    return Harness(
        RecordPlugin(plugin_binding),
        context,
        lifecycle,
        control,
        events,
        observations,
        output,
        fluid,
        render_state,
    )


@pytest.mark.parametrize(
    "failure",
    ["lifecycle", "control", "events", "manifest", "begin", "open", "finalizer"],
)
def test_prepare_fault_injection_releases_every_acquired_resource(failure: str) -> None:
    values = {f"fail_{failure}": True}
    target = harness(**values)  # type: ignore[arg-type]
    with pytest.raises(RuntimeError, match="injected"):
        asyncio.run(target.plugin.prepare(target.context))
    assert target.lifecycle.subscription.closed or failure in {"lifecycle", "manifest"}
    assert target.control.subscription.closed or failure in {"lifecycle", "control", "manifest"}
    assert target.events.subscription.closed or failure in {"lifecycle", "control", "events", "manifest"}
    if failure in {"open", "finalizer"}:
        assert target.output.transaction.aborts == ["RECORD_PREPARE_FAILED"]
        assert target.output.transaction.lease.closed
    assert all(not pump.is_alive for pump in target.plugin._pumps)


@pytest.mark.parametrize(
    ("config_integrity", "output_integrity"),
    [("structural", "sha256"), ("fast", "structural"), ("strong", "structural")],
)
def test_prepare_rejects_record_profile_that_disagrees_with_core_output_policy(
    config_integrity: str,
    output_integrity: str,
) -> None:
    target = harness(config_integrity=config_integrity, output_integrity=output_integrity)

    with pytest.raises(RecordConfigurationError, match="requires Core RunOutputPolicy"):
        asyncio.run(target.plugin.prepare(target.context))

    assert target.output.transaction.aborts == ["RECORD_PREPARE_FAILED"]
    assert target.output.transaction.commits == 0


def test_strict_fake_service_vertical_bootstrap_cut_readback_commit_and_idempotency() -> None:
    target = harness()
    asyncio.run(target.plugin.prepare(target.context))
    assert target.lifecycle.subscribe_kwargs is not None
    assert target.lifecycle.subscribe_kwargs["replay_history"] is True
    assert target.lifecycle.subscribe_kwargs["from_record_sequence"] == 1
    assert target.events.subscribe_kwargs is not None
    assert target.events.subscribe_kwargs["replay_history"] is True
    assert target.events.subscribe_kwargs["from_record_sequence"] == 1
    asyncio.run(target.plugin.start())
    target.control.subscription.emit(capture(CONTROL_SUBMITTED_STREAM_ID, 2, 1, SOURCE_CONTROL))
    target.events.subscription.emit(capture(PLUGIN_EVENT_STREAM_ID, 3, 1, SOURCE_EVENTS))
    cut = TerminalSemanticCut("run-1", 4, 2, 1, 1, 0)
    target.lifecycle.subscription.emit(capture(LIFECYCLE_STREAM_ID, 4, 2, SOURCE_LIFECYCLE, cut=cut))
    target.lifecycle.handle.activate()
    asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))
    asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))
    assert target.output.transaction.commits == 1
    assert not target.output.transaction.aborts
    assert len(target.lifecycle.handle.results) == 1
    assert target.lifecycle.handle.results[0].status == "succeeded"
    assert set(target.plugin._lanes) == {LaneName.CRITICAL}
    summary = target.lifecycle.handle.results[0].summary
    assert set(summary["lane_metrics"]) == {"critical"}
    assert summary["lane_metrics"]["critical"]["depth_items"] == 0
    assert summary["lane_metrics"]["critical"]["enqueued"] == summary["lane_metrics"]["critical"]["dequeued"]
    assert all(math.isfinite(value) and value >= 0.0 for value in summary["timing"].values())
    validation = target.output.transaction.validation
    assert validation is not None
    assert validation.validated_bytes == len(target.output.transaction.lease.buffer.getvalue())
    assert validation.integrity == "structural"
    assert validation.content_sha256 is None
    reader = FSRReader(io.BytesIO(target.output.transaction.lease.buffer.getvalue()))
    assert [item.record_sequence for item in reader.records()] == [1, 2, 3, 4]
    assert not any(stream_id.startswith("cameras.") for stream_id in reader.streams)
    assert reader.footer.last_record_sequence == 4
    asyncio.run(target.plugin.close())
    asyncio.run(target.plugin.close())


def test_render_state_capture_writes_complete_typed_fsr_and_terminal_fence() -> None:
    target = harness(with_render_state=True)
    asyncio.run(target.plugin.prepare(target.context))
    assert target.render_state is not None
    assert target.render_state.subscribe_kwargs == {"capacity": 64, "rate_hz": 30.0}
    provenance = ReplayProvenanceTracker(
        {"plugins": [{"identity": "plugin://fastsim/replay", "instance": "replay"}]}
    )
    provenance.observe(
        SimpleNamespace(
            local_topic="prepared",
            publisher_instance="replay",
            payload={
                "schema": "fastsim-replay-provenance/1",
                "mode": "render",
                "source_fsr_sha256": "a" * 64,
            },
        )
    )
    target.plugin._replay_provenance = provenance
    asyncio.run(target.plugin.start())

    target.control.subscription.emit(capture(CONTROL_SUBMITTED_STREAM_ID, 2, 1, SOURCE_CONTROL))
    target.events.subscription.emit(capture(PLUGIN_EVENT_STREAM_ID, 3, 1, SOURCE_EVENTS))
    target.render_state.subscription.emit(
        RecordedRenderStateEnvelope(
            sequence=1,
            record_sequence=4,
            run_id="run-1",
            generation=1,
            sim_tick=1,
            sim_time_s=1.0 / 30.0,
            articulations=(
                ArticulationRenderState(
                    entity_id="robots.droid",
                    joint_names=("joint",),
                    joint_positions=(0.5,),
                    joint_velocities=(0.25,),
                    joint_position_units=("rad",),
                    joint_velocity_units=("rad/s",),
                ),
            ),
            rigids=(
                RigidRenderState(
                    entity_id="objects.cup",
                    position_m=(1.0, 2.0, 3.0),
                    orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
                    linear_velocity_m_s=(0.1, 0.2, 0.3),
                    angular_velocity_rad_s=(0.4, 0.5, 0.6),
                ),
            ),
            particle_fluids=(
                ParticleFluidRenderState(
                    entity_id="fluids.water",
                    particle_count=1,
                    positions_f32le=struct.pack("<3f", 0.1, 0.2, 0.3),
                ),
            ),
            estimated_size_bytes=2048,
        )
    )
    cut = TerminalSemanticCut(
        run_id="run-1",
        record_sequence=5,
        lifecycle_sequence=2,
        control_audit_sequence=1,
        plugin_event_sequence=1,
        observation_sequence=0,
        media_sequence=0,
        fluid_audit_sequence=0,
        render_state_sequence=1,
    )
    target.lifecycle.subscription.emit(capture(LIFECYCLE_STREAM_ID, 5, 2, SOURCE_LIFECYCLE, cut=cut))
    target.lifecycle.handle.activate()

    asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))

    assert target.output.transaction.commits == 1, target.lifecycle.handle.results[0].summary
    reader = FSRReader(io.BytesIO(target.output.transaction.lease.buffer.getvalue()))
    render_record = next(reader.iter_records("render.state"))
    decoded = FSRTypedReader.from_validated_reader(reader).read(render_record).decoded
    assert decoded.articulations[0].joint_velocities == (0.25,)
    assert decoded.rigids[0].linear_velocity_m_s == (0.1, 0.2, 0.3)
    assert decoded.rigids[0].angular_velocity_rad_s == (0.4, 0.5, 0.6)
    assert decoded.particle_fluids[0].positions_f32le == struct.pack("<3f", 0.1, 0.2, 0.3)
    assert reader.footer.last_record_sequence == 5
    assert reader.footer.completion["status"] == "complete"
    assert reader.footer.completion["replay"] == {
        "schema": "fastsim-replay-provenance/1",
        "mode": "render",
        "source_fsr_sha256": "a" * 64,
    }
    asyncio.run(target.plugin.close())


def test_corrupt_readback_aborts_incomplete_and_completes_failed_finalizer(caplog) -> None:
    target = harness(corrupt_readback=True)
    asyncio.run(target.plugin.prepare(target.context))
    target.control.subscription.emit(capture(CONTROL_SUBMITTED_STREAM_ID, 2, 1, SOURCE_CONTROL))
    target.events.subscription.emit(capture(PLUGIN_EVENT_STREAM_ID, 3, 1, SOURCE_EVENTS))
    cut = TerminalSemanticCut("run-1", 4, 2, 1, 1, 0)
    target.lifecycle.subscription.emit(capture(LIFECYCLE_STREAM_ID, 4, 2, SOURCE_LIFECYCLE, cut=cut))
    target.lifecycle.handle.activate()
    asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))
    assert target.output.transaction.commits == 0
    assert target.output.transaction.aborts == ["RECORD_FINALIZE_FAILED"]
    assert target.lifecycle.handle.results[0].status == "failed"
    diagnostics = target.lifecycle.handle.results[0].summary["record_diagnostics"]
    assert diagnostics["first_failure"]["stage"] == "worker.readback_validation"
    assert diagnostics["worker"]["failure_stage"] == "readback_validation"
    assert diagnostics["worker"]["failure"] is not None
    assert {pump["exit_reason"] for pump in diagnostics["pumps"]} <= {
        "terminal_cut_complete",
        "closed_by_owner",
    }
    assert next(pump for pump in diagnostics["pumps"] if pump["source"] == SOURCE_LIFECYCLE)[
        "exit_reason"
    ] == "terminal_cut_complete"
    assert all(pump["subscription"]["closed"] is True for pump in diagnostics["pumps"])
    assert all(pump["subscription"]["dropped"] == 0 for pump in diagnostics["pumps"])
    asyncio.run(target.plugin.close())


    assert "Record finalization failed:" in caplog.text
    assert "stop_stage=" in caplog.text
    assert "worker_failure_stage=" in caplog.text

def test_output_validation_rejects_a_different_readback_lease_identity() -> None:
    transaction = FakeTransaction()
    transaction.lease.force_close()
    transaction.sealed = True
    exact = transaction.open_readback()
    exact.closed = True
    wrong = FakeReadbackLease(b"")
    with pytest.raises(AssertionError):
        transaction.confirm_validation(wrong, object())


def test_all_numeric_with_no_declared_channels_requires_no_observation_grant() -> None:
    target = harness(observation_mode="all_numeric")
    asyncio.run(target.plugin.prepare(target.context))
    assert target.observations is None
    assert len(target.plugin._pumps) == 3
    assert set(target.plugin._lanes) == {LaneName.CRITICAL}
    asyncio.run(target.plugin.close())


def test_observation_subscription_requests_atomic_history_and_live_bootstrap() -> None:
    target = harness(
        observation_mode="all_numeric",
        observation_manifest=(
            {
                "key": "robot.joint_position",
                "entity_id": "robots.droid",
                "schema": "robot.joint-position@1",
                "shape": [7],
                "dtype": "float64",
                "frame": "base",
                "unit": "rad",
                "provenance": {},
            },
        ),
    )
    asyncio.run(target.plugin.prepare(target.context))
    assert target.observations is not None
    assert target.observations.subscribe_channels_kwargs is None
    assert target.observations.subscribe_kwargs is not None
    assert target.observations.subscribe_kwargs["replay_history"] is True
    assert target.observations.subscribe_kwargs["from_record_sequence"] == 1
    assert target.observations.subscribe_kwargs["overflow"] is SubscriptionOverflowPolicy.DISCONNECT
    asyncio.run(target.plugin.close())


def test_ninety_numeric_channels_are_one_queue_item_per_tick() -> None:
    descriptors = tuple(
        {
            "key": f"robot.numeric_{index:02d}",
            "entity_id": "robots.droid",
            "schema": "robot.numeric-state@1",
            "shape": [1],
            "dtype": "float64",
            "frame": "base",
            "unit": "dimensionless",
            "provenance": {},
        }
        for index in range(90)
    )
    target = harness(observation_mode="all_numeric", observation_manifest=descriptors)
    asyncio.run(target.plugin.prepare(target.context))
    asyncio.run(target.plugin.start())
    assert target.observations is not None

    samples: dict[str, ObservationSample] = {}
    for index, descriptor in enumerate(descriptors):
        channel = str(descriptor["key"])
        samples[channel] = ObservationSample(
            key=ObservationKey(channel),
            entity_id=EntityId("robots.droid"),
            value=(float(index),),
            schema="robot.numeric-state@1",
            schema_version="1",
            shape=(1,),
            dtype="float64",
            frame="base",
            unit="dimensionless",
            provider="test.numeric",
            provider_version="1",
            run_id="run-1",
            generation=1,
            sim_tick=1,
            sim_time_s=1.0 / 120.0,
            sequence=1,
            captured_monotonic_ns=1234,
            provenance={},
            freshness=Freshness.FRESH,
        )
    target.observations.subscription.emit(
        ObservationSnapshot(
            run_id="run-1",
            generation=1,
            sim_tick=1,
            sim_time_s=1.0 / 120.0,
            sequence=1,
            captured_monotonic_ns=1234,
            schema_version="fastsim.observation/1",
            values=samples,
            record_sequence=2,
        )
    )
    target.control.subscription.emit(capture(CONTROL_SUBMITTED_STREAM_ID, 3, 1, SOURCE_CONTROL))
    target.events.subscription.emit(capture(PLUGIN_EVENT_STREAM_ID, 4, 1, SOURCE_EVENTS))
    cut = TerminalSemanticCut("run-1", 5, 2, 1, 1, 1)
    target.lifecycle.subscription.emit(capture(LIFECYCLE_STREAM_ID, 5, 2, SOURCE_LIFECYCLE, cut=cut))
    target.lifecycle.handle.activate()
    asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))

    reader = FSRReader(io.BytesIO(target.output.transaction.lease.buffer.getvalue()))
    records = reader.records("observations.numeric")
    assert len(records) == 1
    assert records[0].record_sequence == 2
    assert target.lifecycle.handle.results[0].summary["lane_metrics"]["numeric"]["enqueued"] == 1
    payload = reader.read_payload(records[0])
    assert sum(channel.encode() in payload for channel in samples) == 90
    asyncio.run(target.plugin.close())


def test_camera_vertical_writes_rgb_and_calibration_to_one_valid_fsr() -> None:
    target = harness(
        observation_manifest=camera_manifest(),
        cameras=camera_config(),
    )
    asyncio.run(target.plugin.prepare(target.context))
    assert target.observations is not None
    assert set(target.plugin._lanes) == {LaneName.CRITICAL, LaneName.NUMERIC, LaneName.MEDIA}
    assert target.observations.subscribe_channels_kwargs is not None
    assert target.observations.subscribe_channels_kwargs["overflow"] is SubscriptionOverflowPolicy.DISCONNECT
    asyncio.run(target.plugin.start())

    target.observations.subscription.emit(
        camera_envelope(
            _CAMERA_K,
            value=((1.0, 0.0, 1.5), (0.0, 1.0, 1.0), (0.0, 0.0, 1.0)),
            schema="sensor.camera.intrinsics@1",
            dtype="float64",
            shape=(3, 3),
            unit="pixel",
            frame="sensor",
            record_sequence=2,
            channel_sequence=101,
            capture_sequence=1,
        )
    )
    target.observations.subscription.emit(
        camera_envelope(
            _CAMERA_RGB,
            value=bytes(range(18)),
            schema="sensor.camera.rgb@1",
            dtype="uint8",
            shape=(2, 3, 3),
            unit="pixel",
            frame="sensor",
            record_sequence=3,
            channel_sequence=103,
            capture_sequence=2,
        )
    )
    target.observations.subscription.emit(
        camera_envelope(
            _CAMERA_T,
            value=(0.1, 0.2, 0.3),
            schema="sensor.camera.extrinsics-translation@1",
            dtype="float64",
            shape=(3,),
            unit="m",
            frame="world",
            record_sequence=4,
            channel_sequence=107,
            capture_sequence=3,
        )
    )
    target.observations.subscription.emit(
        camera_envelope(
            _CAMERA_Q,
            value=(0.0, 0.0, 0.0, 1.0),
            schema="sensor.camera.extrinsics-quaternion-xyzw@1",
            dtype="float64",
            shape=(4,),
            unit="dimensionless",
            frame="world",
            record_sequence=5,
            channel_sequence=109,
            capture_sequence=4,
        )
    )
    target.control.subscription.emit(capture(CONTROL_SUBMITTED_STREAM_ID, 6, 1, SOURCE_CONTROL))
    target.events.subscription.emit(capture(PLUGIN_EVENT_STREAM_ID, 7, 1, SOURCE_EVENTS))
    cut = TerminalSemanticCut("run-1", 8, 2, 1, 1, 4)
    target.lifecycle.subscription.emit(capture(LIFECYCLE_STREAM_ID, 8, 2, SOURCE_LIFECYCLE, cut=cut))
    target.lifecycle.handle.activate()
    asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))

    reader = FSRReader(io.BytesIO(target.output.transaction.lease.buffer.getvalue()))
    assert [item.record_sequence for item in reader.records()] == list(range(1, 9))
    streams = reader.streams
    assert streams["cameras.overview.rgb"].media_type == "image/jpeg"
    assert streams["cameras.overview.rgb"].payload_codec == "jpeg-rgb24-srgb"
    assert streams["cameras.overview.rgb"].attributes["encoding"] == "jpeg"
    assert streams["cameras.overview.rgb"].attributes["quality"] == 92
    assert streams["cameras.overview.rgb"].attributes["chroma_subsampling"] == "4:4:4"
    assert streams["cameras.overview.rgb"].attributes["lossy"] is True
    assert streams["cameras.overview.rgb"].attributes["calibration_digest"] == _CAMERA_DIGEST
    rgb = reader.seek("cameras.overview.rgb", generation=1, tick=0)
    assert rgb is not None
    encoded_rgb = reader.read_payload(rgb)
    assert encoded_rgb.startswith(b"\xff\xd8\xff")
    assert len(encoded_rgb) > 18  # queue admission is raw bytes; encoded output has its own bound
    decoded_rgb = FSRTypedReader.from_validated_reader(reader).read(rgb).decoded
    assert isinstance(decoded_rgb, RGBFrame)
    assert (decoded_rgb.width, decoded_rgb.height, len(decoded_rgb.pixels_rgb24)) == (3, 2, 18)
    rgb_metadata, _ = reader.read_record(rgb)
    assert (rgb_metadata["generation"], rgb_metadata["tick"], rgb_metadata["sim_time_s"]) == (1, 0, 0.0)
    intrinsics = reader.seek("cameras.overview.intrinsics", generation=1, tick=0)
    assert intrinsics is not None
    assert len(reader.read_payload(intrinsics)) == 9 * 8
    translation = reader.seek("cameras.overview.extrinsics.translation", generation=1, tick=0)
    assert translation is not None and len(reader.read_payload(translation)) == 3 * 8
    quaternion = reader.seek("cameras.overview.extrinsics.quaternion_xyzw", generation=1, tick=0)
    assert quaternion is not None and len(reader.read_payload(quaternion)) == 4 * 8
    intrinsics_metadata, _ = reader.read_record(intrinsics)
    declared_profile = intrinsics_metadata["attributes"]["calibration"]
    assert declared_profile["calibration_digest"] == _CAMERA_DIGEST
    for reference in (rgb, translation, quaternion):
        metadata, _ = reader.read_record(reference)
        assert metadata["generation"] == intrinsics_metadata["generation"]
        assert metadata["attributes"]["calibration_digest"] == declared_profile["calibration_digest"]
    assert reader.footer.last_record_sequence == 8

    result = target.lifecycle.handle.results[0]
    lane_metrics = result.summary["lane_metrics"]
    assert set(lane_metrics) == {"critical", "numeric", "media"}
    assert lane_metrics["media"]["enqueued"] == 1
    assert lane_metrics["media"]["lost_items"] == 0
    assert result.summary["payload_bytes"] >= 18 + 16 * 8
    assert set(result.summary["timing"]) == {
        "batch_write_elapsed_s",
        "finalize_write_elapsed_s",
        "readback_validation_elapsed_s",
    }
    asyncio.run(target.plugin.close())


def test_camera_prepare_rejects_a_scoped_observation_catalog_that_differs_from_the_plan() -> None:
    extra = {
        "key": "robot.joint_position",
        "entity_id": "robots.droid",
        "schema": "robot.joint-position@1",
        "shape": [7],
        "dtype": "float64",
        "frame": "base",
        "unit": "rad",
        "provenance": {},
    }
    target = harness(
        observation_manifest=(*camera_manifest(), extra),
        cameras=camera_config(),
    )
    with pytest.raises(ValueError, match="differs from its locked observations service scope"):
        asyncio.run(target.plugin.prepare(target.context))
    assert target.output.transaction.aborts == []


def test_camera_generation_barrier_preserves_global_and_per_stream_sequences() -> None:
    target = harness(observation_manifest=camera_manifest(), cameras=camera_config())
    asyncio.run(target.plugin.prepare(target.context))
    assert target.observations is not None
    asyncio.run(target.plugin.start())

    channel_specs = (
        (_CAMERA_RGB, bytes(range(18)), "sensor.camera.rgb@1", "uint8", (2, 3, 3), "pixel", "sensor"),
        (
            _CAMERA_K,
            ((1.0, 0.0, 1.5), (0.0, 1.0, 1.0), (0.0, 0.0, 1.0)),
            "sensor.camera.intrinsics@1",
            "float64",
            (3, 3),
            "pixel",
            "sensor",
        ),
        (
            _CAMERA_T,
            (0.1, 0.2, 0.3),
            "sensor.camera.extrinsics-translation@1",
            "float64",
            (3,),
            "m",
            "world",
        ),
        (
            _CAMERA_Q,
            (0.0, 0.0, 0.0, 1.0),
            "sensor.camera.extrinsics-quaternion-xyzw@1",
            "float64",
            (4,),
            "dimensionless",
            "world",
        ),
    )
    for index, (channel, value, schema, dtype, shape, unit, frame) in enumerate(channel_specs, 1):
        target.observations.subscription.emit(
            camera_envelope(
                channel,
                value=value,
                schema=schema,
                dtype=dtype,
                shape=shape,
                unit=unit,
                frame=frame,
                record_sequence=1 + index,
                channel_sequence=100 + index,
                capture_sequence=index,
                observation_sequence=1,
            )
        )
    target.observations.subscription.emit(
        ObservationChannelGenerationBarrier(
            run_id="run-1",
            previous_generation=1,
            generation=2,
            channel_sequence=150,
            captured_monotonic_ns=2000,
            record_sequence=6,
            capture_sequence=5,
        )
    )
    generation_two_calibration = {
        **camera_calibration(),
        "calibration_digest": "d" * 64,
        "horizontal_fov_degrees": 60.0,
    }
    for index, (channel, value, schema, dtype, shape, unit, frame) in enumerate(channel_specs, 6):
        target.observations.subscription.emit(
            camera_envelope(
                channel,
                value=value,
                schema=schema,
                dtype=dtype,
                shape=shape,
                unit=unit,
                frame=frame,
                record_sequence=1 + index,
                channel_sequence=200 + index,
                capture_sequence=index,
                generation=2,
                observation_sequence=2,
                calibration=generation_two_calibration,
            )
        )
    target.control.subscription.emit(capture(CONTROL_SUBMITTED_STREAM_ID, 11, 1, SOURCE_CONTROL, generation=2))
    target.events.subscription.emit(capture(PLUGIN_EVENT_STREAM_ID, 12, 1, SOURCE_EVENTS, generation=2))
    cut = TerminalSemanticCut("run-1", 13, 2, 1, 1, 9)
    target.lifecycle.subscription.emit(capture(LIFECYCLE_STREAM_ID, 13, 2, SOURCE_LIFECYCLE, cut=cut, generation=2))
    target.lifecycle.handle.activate()
    asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))

    reader = FSRReader(io.BytesIO(target.output.transaction.lease.buffer.getvalue()))
    assert [record.record_sequence for record in reader.records()] == list(range(1, 14))
    assert [record.source_sequence for record in reader.records("cameras.overview.rgb")] == [1, 2]
    intrinsics_records = reader.records("cameras.overview.intrinsics")
    assert [record.source_sequence for record in intrinsics_records] == [1, 2]
    assert [record.source_sequence for record in reader.records("cameras.overview.extrinsics.translation")] == [
        1,
        2,
    ]
    assert [record.source_sequence for record in reader.records("cameras.overview.extrinsics.quaternion_xyzw")] == [
        1,
        2,
    ]
    barriers = reader.records("observations.numeric")
    assert len(barriers) == 1 and barriers[0].record_sequence == 6 and barriers[0].generation == 2
    assert reader.streams["cameras.overview.intrinsics"].attributes["calibration_digest"] == _CAMERA_DIGEST
    generation_two_metadata, _ = reader.read_record(intrinsics_records[1])
    attributes = generation_two_metadata["attributes"]
    assert attributes["calibration_declaration"] is True
    assert attributes["calibration"]["calibration_digest"] == "d" * 64
    assert attributes["calibration"]["horizontal_fov_degrees"] == 60.0
    for stream_id in (
        "cameras.overview.rgb",
        "cameras.overview.extrinsics.translation",
        "cameras.overview.extrinsics.quaternion_xyzw",
    ):
        reference = reader.records(stream_id)[1]
        metadata, _ = reader.read_record(reference)
        assert metadata["generation"] == generation_two_metadata["generation"] == 2
        assert metadata["attributes"]["calibration_digest"] == attributes["calibration"]["calibration_digest"]
    assert reader.footer.last_record_sequence == cut.record_sequence
    asyncio.run(target.plugin.close())


def test_optional_missing_rgb_commits_gap_then_next_frame_and_degrades_summary() -> None:
    target = harness(
        observation_manifest=camera_manifest(),
        cameras=camera_config(required=False),
    )
    asyncio.run(target.plugin.prepare(target.context))
    assert target.observations is not None
    asyncio.run(target.plugin.start())
    target.observations.subscription.emit(
        camera_envelope(
            _CAMERA_K,
            value=((1.0, 0.0, 1.5), (0.0, 1.0, 1.0), (0.0, 0.0, 1.0)),
            schema="sensor.camera.intrinsics@1",
            dtype="float64",
            shape=(3, 3),
            unit="pixel",
            frame="sensor",
            record_sequence=2,
            channel_sequence=1,
            capture_sequence=1,
        )
    )
    target.observations.subscription.emit(
        camera_envelope(
            _CAMERA_RGB,
            value=None,
            schema="sensor.camera.rgb@1",
            dtype="uint8",
            shape=(2, 3, 3),
            unit="pixel",
            frame="sensor",
            record_sequence=3,
            channel_sequence=2,
            capture_sequence=2,
        )
    )
    target.observations.subscription.emit(
        camera_envelope(
            _CAMERA_RGB,
            value=bytes(range(18)),
            schema="sensor.camera.rgb@1",
            dtype="uint8",
            shape=(2, 3, 3),
            unit="pixel",
            frame="sensor",
            record_sequence=4,
            channel_sequence=3,
            capture_sequence=3,
            tick=2,
            observation_sequence=2,
        )
    )
    target.control.subscription.emit(capture(CONTROL_SUBMITTED_STREAM_ID, 5, 1, SOURCE_CONTROL))
    target.events.subscription.emit(capture(PLUGIN_EVENT_STREAM_ID, 6, 1, SOURCE_EVENTS))
    cut = TerminalSemanticCut("run-1", 7, 2, 1, 1, 3)
    target.lifecycle.subscription.emit(capture(LIFECYCLE_STREAM_ID, 7, 2, SOURCE_LIFECYCLE, cut=cut))
    target.lifecycle.handle.activate()
    asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))

    reader = FSRReader(io.BytesIO(target.output.transaction.lease.buffer.getvalue()))
    gap_ref = reader.gaps("cameras.overview.rgb")
    assert len(gap_ref) == 1
    gap = reader.read_gap(gap_ref[0])
    assert gap.first_record_sequence == gap.last_record_sequence == 3
    assert gap.first_source_sequence == gap.last_source_sequence == 1
    frames = reader.records("cameras.overview.rgb")
    assert len(frames) == 1 and frames[0].record_sequence == 4 and frames[0].source_sequence == 2
    assert reader.read_payload(frames[0]).startswith(b"\xff\xd8\xff")
    decoded_rgb = FSRTypedReader.from_validated_reader(reader).read(frames[0]).decoded
    assert isinstance(decoded_rgb, RGBFrame)
    assert (decoded_rgb.width, decoded_rgb.height, len(decoded_rgb.pixels_rgb24)) == (3, 2, 18)
    assert reader.footer.primary_integrity == "degraded"
    result = target.lifecycle.handle.results[0]
    assert result.status == "degraded"
    assert result.summary["lane_metrics"]["media"]["lost_items"] == 1
    assert result.summary["lane_metrics"]["media"]["enqueued"] == 1
    assert result.summary["lane_metrics"]["media"]["dequeued"] == 1
    asyncio.run(target.plugin.close())


def test_pump_path_never_invokes_any_stream_encoder(monkeypatch: pytest.MonkeyPatch) -> None:
    target = harness()
    calls: list[int] = []

    def traced_encoder(value: object) -> bytes:
        calls.append(threading.get_ident())
        assert isinstance(value, bytes)
        return value

    stream = StreamSpec(
        CONTROL_SUBMITTED_STREAM_ID,
        "fastsim-control-submission-attempt/1",
        LaneName.CRITICAL,
        True,
        {"schema": "fastsim-control-submission-attempt/1"},
        encoder=traced_encoder,
    )
    monkeypatch.setattr("fastsim_plugin_record.plugin.control_streams", lambda: (stream,))
    authority_thread = threading.get_ident()
    asyncio.run(target.plugin.prepare(target.context))
    target.control.subscription.emit(capture(CONTROL_SUBMITTED_STREAM_ID, 2, 1, SOURCE_CONTROL))
    target.events.subscription.emit(capture(PLUGIN_EVENT_STREAM_ID, 3, 1, SOURCE_EVENTS))
    cut = TerminalSemanticCut("run-1", 4, 2, 1, 1, 0)
    target.lifecycle.subscription.emit(capture(LIFECYCLE_STREAM_ID, 4, 2, SOURCE_LIFECYCLE, cut=cut))
    target.lifecycle.handle.activate()
    asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))
    pump_threads = {pump.thread_identity for pump in target.plugin._pumps}
    assert calls == [target.output.transaction.lease.worker]
    assert authority_thread not in calls
    assert not pump_threads.intersection(calls)
    asyncio.run(target.plugin.close())


@pytest.mark.parametrize(
    ("requested_outcome", "stop_reason", "footer_status", "final_outcome", "outcome_source"),
    [
        ("succeeded", PluginStopReason.COMPLETED, "complete", "succeeded", "completion_request"),
        ("failed", PluginStopReason.FAILED, "failed", "failed", "completion_request"),
        ("cancelled", PluginStopReason.SUPERSEDED, "cancelled", "cancelled", "completion_request"),
        (None, PluginStopReason.RUNTIME_STOPPED, "stopped", "cancelled", "user_api"),
    ],
)
def test_real_core_finalizer_and_terminal_cut_commit_exact_outcome(
    requested_outcome: str | None,
    stop_reason: PluginStopReason,
    footer_status: str,
    final_outcome: str,
    outcome_source: str,
) -> None:
    async def scenario() -> None:
        coordinator = RunTerminalCoordinator(
            run_id="run-1",
            plan_digest="b" * 64,
            policy=RunTerminalPolicy(global_deadline_s=5.0, per_consumer_cap_s=3.0, cleanup_reserve_s=1.0),
            schedule_winner=lambda: None,
        )
        target, lifecycle = coordinator_harness(coordinator)
        await target.plugin.prepare(target.context)
        await target.plugin.start()
        if requested_outcome is not None:
            coordinator.request_completion(
                "mission",
                RunCompletionRequest(
                    "mission-terminal",
                    requested_outcome,
                    "MISSION_TERMINAL",
                ),
            )
        cut = emit_terminal_cut(target)
        coordinator.begin_terminal()
        coordinator.set_terminal_cut(cut)
        coordinator.activate_finalizers()
        await target.plugin.stop(stop_reason)

        snapshot = coordinator.snapshot()
        assert lifecycle.handle is not None
        assert snapshot.terminal_cut is cut
        assert snapshot.finalizers[0].result is not None
        assert snapshot.finalizers[0].result.status == "succeeded"
        assert snapshot.finalizers[0].result.reason_code == "RECORD_COMMITTED"
        assert len(snapshot.finalizers[0].result.output_commit_receipts) == 1
        outcome = coordinator.finalize_outcome()
        assert outcome.outcome == final_outcome
        assert outcome.source == outcome_source

        reader = FSRReader(io.BytesIO(target.output.transaction.lease.buffer.getvalue()))
        assert reader.footer.completion["status"] == footer_status
        assert reader.footer.last_record_sequence == cut.record_sequence
        await target.plugin.close()

    asyncio.run(scenario())


def test_real_core_required_record_failure_overrides_success() -> None:
    async def scenario() -> None:
        coordinator = RunTerminalCoordinator(
            run_id="run-1",
            plan_digest="b" * 64,
            policy=RunTerminalPolicy(global_deadline_s=5.0, per_consumer_cap_s=3.0, cleanup_reserve_s=1.0),
            schedule_winner=lambda: None,
        )
        target, _ = coordinator_harness(coordinator, corrupt_readback=True)
        await target.plugin.prepare(target.context)
        await target.plugin.start()
        coordinator.request_completion(
            "mission",
            RunCompletionRequest("mission-success", "succeeded", "MISSION_COMPLETED"),
        )
        cut = emit_terminal_cut(target)
        coordinator.begin_terminal()
        coordinator.set_terminal_cut(cut)
        coordinator.activate_finalizers()
        await target.plugin.stop(PluginStopReason.COMPLETED)

        result = coordinator.snapshot().finalizers[0].result
        assert result is not None and result.status == "failed"
        assert result.reason_code == "RECORD_FINALIZE_FAILED"
        diagnostics = result.summary["record_diagnostics"]
        assert diagnostics["completion"]["winner"]["requester_instance"] == "mission"
        assert diagnostics["completion"]["winner"]["reason_code"] == "MISSION_COMPLETED"
        assert diagnostics["worker"]["failure_stage"] == "readback_validation"
        outcome = coordinator.finalize_outcome()
        assert outcome.outcome == "failed"
        assert outcome.source == "required_finalizer"
        assert target.output.transaction.commits == 0
        assert target.output.transaction.aborts == ["RECORD_FINALIZE_FAILED"]
        await target.plugin.close()

    asyncio.run(scenario())


def test_finalizer_cancellation_quarantines_output_and_core_marks_timeout() -> None:
    async def scenario() -> None:
        coordinator = RunTerminalCoordinator(
            run_id="run-1",
            plan_digest="b" * 64,
            policy=RunTerminalPolicy(global_deadline_s=2.0, per_consumer_cap_s=1.0, cleanup_reserve_s=0.5),
            schedule_winner=lambda: None,
        )
        target, _ = coordinator_harness(coordinator)
        await target.plugin.prepare(target.context)
        await target.plugin.start()
        coordinator.request_completion(
            "mission",
            RunCompletionRequest("mission-success", "succeeded", "MISSION_COMPLETED"),
        )
        cut = emit_terminal_cut(target)
        target.output.transaction.lease.stall.set()
        coordinator.begin_terminal()
        coordinator.set_terminal_cut(cut)
        coordinator.activate_finalizers()

        with pytest.raises(TimeoutError):
            await asyncio.wait_for(target.plugin.stop(PluginStopReason.COMPLETED), timeout=0.02)
        # The cancelled plugin does not call the public unbounded abort path.  Core
        # owns revocation and quarantines the outstanding lease under its absolute
        # terminal deadline; this fake performs that exact cleanup step.
        target.output.transaction.abort("FINALIZER_TIMEOUT")
        assert target.output.transaction.aborts == ["FINALIZER_TIMEOUT"]
        assert target.output.transaction.commits == 0
        coordinator.synthesize_unfinished("record", "FINALIZER_TIMEOUT")
        result = coordinator.snapshot().finalizers[0].result
        assert result is not None and result.reason_code == "FINALIZER_TIMEOUT"
        outcome = coordinator.finalize_outcome()
        assert outcome.outcome == "failed"
        assert outcome.source == "required_finalizer"
        await target.plugin.close()

    asyncio.run(scenario())


def test_capture_pump_failure_requests_core_completion_without_waiting_for_stop() -> None:
    async def scenario() -> None:
        coordinator = RunTerminalCoordinator(
            run_id="run-1",
            plan_digest="b" * 64,
            policy=RunTerminalPolicy(),
            schedule_winner=lambda: None,
        )
        target, _ = coordinator_harness(coordinator)
        await target.plugin.prepare(target.context)
        await target.plugin.start()
        target.control.subscription.emit(object())
        for _ in range(100):
            winner = coordinator.winner
            if winner is not None:
                break
            await asyncio.sleep(0.005)
        winner = coordinator.winner
        assert winner is not None
        assert winner.requester_instance == "record"
        assert winner.outcome == "failed"
        assert winner.reason_code == "RECORD_CAPTURE_FAILED"
        assert winner.summary["first_failure"]["stage"] == "translate"
        assert winner.summary["first_failure"]["source"] == SOURCE_CONTROL
        assert winner.summary["first_failure"]["lane"] is None
        assert winner.summary["first_failure"]["exception"]["type"] == "RuntimeError"
        diagnostics = target.plugin.diagnostics
        control_pump = next(pump for pump in diagnostics["pumps"] if pump["source"] == SOURCE_CONTROL)
        assert control_pump["exit_reason"] == "failed"
        assert control_pump["subscription"] == {
            "capacity_items": 64,
            "max_item_bytes": 8_388_608,
            "closed": False,
            "dropped": 0,
            "dropped_items": None,
            "dropped_bytes": None,
        }
        assert diagnostics["completion"]["receipt"]["won"] is True
        assert diagnostics["completion"]["winner"]["requester_instance"] == "record"
        await target.plugin.close()

    asyncio.run(scenario())


def test_host_stop_cancellation_keeps_stage_and_propagates(caplog):
    async def scenario():
        plugin = RecordPlugin(binding())
        plugin._finalizer = SimpleNamespace(effective_timeout_s=60.0)
        entered = asyncio.Event()
        cancelled = []

        async def wait_for_cut(deadline):
            entered.set()
            await asyncio.Event().wait()

        plugin._await_capture_cut = wait_for_cut
        plugin._cancel_pipeline = lambda: cancelled.append(True)
        task = asyncio.create_task(plugin.stop(PluginStopReason.RUNTIME_STOPPED))
        await entered.wait()
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert cancelled == [True]
        assert not plugin._stopped
        assert 'Record stop cancelled: stop_stage=await_capture_cut worker=None' in caplog.text

    asyncio.run(scenario())
