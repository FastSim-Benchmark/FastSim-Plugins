from __future__ import annotations

import asyncio
import hashlib
import io
import threading
from collections import deque
from dataclasses import dataclass

import pytest
from fastsim.plan import freeze
from fastsim.plugins import PluginBinding, PluginRuntimeContext, PluginServices, PluginStopReason
from fastsim_recording_format import FSRReader

from fastsim_plugin_record.model import CaptureItem, LaneName, StreamSpec
from fastsim_plugin_record.plugin import RecordPlugin
from fastsim_plugin_record.pumps import (
    SOURCE_CONTROL,
    SOURCE_EVENTS,
    SOURCE_LIFECYCLE,
    PumpEmission,
    TerminalSemanticCut,
)
from fastsim_plugin_record.streams import (
    CONTROL_SUBMITTED_STREAM_ID,
    LIFECYCLE_STREAM_ID,
    PLUGIN_EVENT_STREAM_ID,
)


def runtime_config(*, observation_mode: str = "none") -> dict[str, object]:
    return {
        "output": {"name": "record.fsr"},
        "streams": {
            "lifecycle": True,
            "events": True,
            "control": True,
            "observations": {"mode": observation_mode, "include": {}},
            "cameras": {},
        },
        "queues": {
            "critical": {"max_items": 64, "max_bytes": 1_048_576, "overload": "fail_run"},
            "numeric": {"max_items": 8, "max_bytes": 1_048_576, "overload": "fail_run"},
            "media": {"max_items": 8, "max_bytes": 1_048_576, "overload": "fail_run"},
        },
        "batching": {"max_items": 8, "max_bytes": 1_048_576, "max_sim_duration_s": 1.0},
        "finalize": {"requested_timeout_s": 5.0, "preserve_incomplete": True, "postprocessors": {}},
    }


def binding(*, observation_mode: str = "none") -> PluginBinding:
    return PluginBinding(
        instance="record",
        component=freeze(
            {
                "identity": "plugin://fastsim/record",
                "version": "0.1.0",
                "variant": "*",
                "manifest_sha256": "a" * 64,
            }
        ),
        role="data_consumer",
        requirements=freeze({}),
        bindings=freeze({}),
        access=freeze({}),
        session=freeze({}),
        config=freeze(runtime_config(observation_mode=observation_mode)),
    )


class FakeSubscription:
    def __init__(self, bootstrap: tuple[object, ...] = ()) -> None:
        self._items = deque(bootstrap)
        self._condition = threading.Condition()
        self._closed = False

    @property
    def closed(self) -> bool:
        with self._condition:
            return self._closed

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


class FakeSourceService:
    def __init__(self, service_id: str, *, fail_subscribe: bool = False) -> None:
        self.service_id = service_id
        self.subscription = FakeSubscription()
        self.fail_subscribe = fail_subscribe
        self.subscribe_kwargs: dict[str, object] | None = None

    def subscribe(self, **kwargs: object) -> FakeSubscription:
        if self.fail_subscribe:
            raise RuntimeError(f"injected {self.service_id} subscribe failure")
        self.subscribe_kwargs = kwargs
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

    @property
    def bytes_written(self) -> int:
        return len(self.buffer.getvalue())

    def handoff_to_worker(self, worker_identity: int) -> None:
        assert worker_identity == threading.get_ident()
        self.worker = worker_identity

    def write(self, data: memoryview) -> int:
        assert threading.get_ident() == self.worker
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


@dataclass(frozen=True)
class FakeCommitReceipt:
    logical_name: str
    bytes_written: int


class FakeTransaction:
    def __init__(self, *, fail_open: bool = False, corrupt_readback: bool = False) -> None:
        self.transaction_id = "tx-1"
        self.logical_name = "record.fsr"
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

    def commit(self) -> FakeCommitReceipt:
        assert self.validation is not None
        self.commits += 1
        return FakeCommitReceipt(self.logical_name, self.lease.bytes_written)

    def abort(self, reason_code: str = "PLUGIN_ABORTED") -> object:
        self.aborts.append(reason_code)
        self.lease.force_close()
        return reason_code


class FakeOutputService:
    service_id = "fastsim.run.output@1"

    def __init__(self, *, fail_begin: bool = False, fail_open: bool = False, corrupt_readback: bool = False) -> None:
        self.fail_begin = fail_begin
        self.transaction = FakeTransaction(fail_open=fail_open, corrupt_readback=corrupt_readback)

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
    lifecycle: FakeLifecycleService
    control: FakeSourceService
    events: FakeSourceService
    observations: FakeSourceService | None
    output: FakeOutputService


def capture(
    stream: str,
    record: int,
    source: int,
    source_name: str,
    *,
    cut: TerminalSemanticCut | None = None,
) -> PumpEmission:
    value = CaptureItem(
        stream_id=stream,
        record_sequence=record,
        source_sequence=source,
        generation=1,
        tick=record,
        sim_time_s=record / 60.0,
        payload=f"{source_name}-{source}".encode(),
        estimated_size_bytes=1024,
    )
    return PumpEmission(value, source_name, source, cut)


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
) -> Harness:
    lifecycle = FakeLifecycleService(
        (capture(LIFECYCLE_STREAM_ID, 1, 1, SOURCE_LIFECYCLE),),
        fail_subscribe=fail_lifecycle,
        fail_finalizer=fail_finalizer,
    )
    control = FakeSourceService("fastsim.control.audit@1", fail_subscribe=fail_control)
    events = FakeSourceService("fastsim.event.subscribe@1", fail_subscribe=fail_events)
    manifest = FakeManifestService(fail_get=fail_manifest, observations=observation_manifest)
    output = FakeOutputService(fail_begin=fail_begin, fail_open=fail_open, corrupt_readback=corrupt_readback)
    observations = (
        FakeSourceService("fastsim.observations@1")
        if observation_manifest
        else None
    )
    plugin_binding = binding(observation_mode=observation_mode)
    service_values: dict[str, object] = {
        "control.audit": control,
        "event.subscribe": events,
        "run.lifecycle": lifecycle,
        "run.manifest": manifest,
        "run.output": output,
    }
    if observations is not None:
        service_values["observations"] = observations
    services = PluginServices(service_values)  # type: ignore[arg-type]
    context = PluginRuntimeContext("run-1", "b" * 64, plugin_binding, services)
    return Harness(RecordPlugin(plugin_binding), context, lifecycle, control, events, observations, output)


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
    cut = TerminalSemanticCut(4, 2, 1, 1, 0)
    target.lifecycle.subscription.emit(capture(LIFECYCLE_STREAM_ID, 4, 2, SOURCE_LIFECYCLE, cut=cut))
    target.lifecycle.handle.activate()
    asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))
    asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))
    assert target.output.transaction.commits == 1
    assert not target.output.transaction.aborts
    assert len(target.lifecycle.handle.results) == 1
    assert target.lifecycle.handle.results[0].status == "succeeded"
    validation = target.output.transaction.validation
    assert validation is not None
    assert validation.validated_bytes == len(target.output.transaction.lease.buffer.getvalue())
    assert validation.content_sha256 == hashlib.sha256(
        target.output.transaction.lease.buffer.getvalue()
    ).hexdigest()
    reader = FSRReader(io.BytesIO(target.output.transaction.lease.buffer.getvalue()))
    assert [item.record_sequence for item in reader.records()] == [1, 2, 3, 4]
    assert reader.footer.last_record_sequence == 4
    asyncio.run(target.plugin.close())
    asyncio.run(target.plugin.close())


def test_corrupt_readback_aborts_incomplete_and_completes_failed_finalizer() -> None:
    target = harness(corrupt_readback=True)
    asyncio.run(target.plugin.prepare(target.context))
    target.control.subscription.emit(capture(CONTROL_SUBMITTED_STREAM_ID, 2, 1, SOURCE_CONTROL))
    target.events.subscription.emit(capture(PLUGIN_EVENT_STREAM_ID, 3, 1, SOURCE_EVENTS))
    cut = TerminalSemanticCut(4, 2, 1, 1, 0)
    target.lifecycle.subscription.emit(capture(LIFECYCLE_STREAM_ID, 4, 2, SOURCE_LIFECYCLE, cut=cut))
    target.lifecycle.handle.activate()
    asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))
    assert target.output.transaction.commits == 0
    assert target.output.transaction.aborts == ["RECORD_FINALIZE_FAILED"]
    assert target.lifecycle.handle.results[0].status == "failed"
    asyncio.run(target.plugin.close())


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
    asyncio.run(target.plugin.close())


def test_observation_subscription_requests_atomic_history_and_live_bootstrap() -> None:
    target = harness(
        observation_mode="all_numeric",
        observation_manifest=(
            {"key": "robot.joint_position", "schema": "robot.joint_position@1"},
        ),
    )
    asyncio.run(target.plugin.prepare(target.context))
    assert target.observations is not None
    assert target.observations.subscribe_kwargs is not None
    assert target.observations.subscribe_kwargs["replay_history"] is True
    assert target.observations.subscribe_kwargs["from_record_sequence"] == 1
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
    cut = TerminalSemanticCut(4, 2, 1, 1, 0)
    target.lifecycle.subscription.emit(capture(LIFECYCLE_STREAM_ID, 4, 2, SOURCE_LIFECYCLE, cut=cut))
    target.lifecycle.handle.activate()
    asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))
    pump_threads = {pump.thread_identity for pump in target.plugin._pumps}
    assert calls == [target.output.transaction.lease.worker]
    assert authority_thread not in calls
    assert not pump_threads.intersection(calls)
    asyncio.run(target.plugin.close())
