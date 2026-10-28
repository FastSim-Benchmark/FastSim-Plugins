from __future__ import annotations

import hashlib
import io
import threading
import time

import pytest
from fastsim.application.recording_services import RunLifecycleEnvelope
from fastsim.plan import freeze
from fastsim_recording_format import (
    FAST_INTEGRITY_PROFILE,
    STRONG_INTEGRITY_PROFILE,
    STRUCTURAL_INTEGRITY_PROFILE,
    FSRReader,
    FSRWriter,
)
from fastsim_recording_format._binary import FRAME_STRUCT

from fastsim_plugin_record import worker as worker_module
from fastsim_plugin_record.config import BatchingConfig
from fastsim_plugin_record.lanes import BoundedLane
from fastsim_plugin_record.model import (
    CaptureItem,
    EmbeddedAsset,
    LaneName,
    OverloadPolicy,
    PublishStatus,
    StreamSpec,
)
from fastsim_plugin_record.ports import BoundedReadbackLeasePort
from fastsim_plugin_record.pumps import translate_lifecycle
from fastsim_plugin_record.streams import lifecycle_stream
from fastsim_plugin_record.worker import RecordWorker


class FakeWriteLease:
    def __init__(self, *, delay_s: float = 0.0) -> None:
        self.buffer = io.BytesIO()
        self.delay_s = delay_s
        self.worker: int | None = None
        self._closed = False
        self.flush_calls = 0
        self.stall = threading.Event()
        self.write_stalled = threading.Event()
        self.release_write = threading.Event()

    @property
    def closed(self) -> bool:
        return self._closed

    @property
    def bytes_written(self) -> int:
        return len(self.buffer.getvalue())

    def handoff_to_worker(self, worker_identity: int) -> None:
        assert worker_identity == threading.get_ident()
        assert self.worker is None
        self.worker = worker_identity

    def write(self, data: memoryview) -> int:
        assert threading.get_ident() == self.worker
        if self.stall.is_set():
            self.write_stalled.set()
            assert self.release_write.wait(5.0)
        if self.delay_s:
            time.sleep(self.delay_s)
        return self.buffer.write(data)

    def flush(self) -> None:
        assert threading.get_ident() == self.worker
        self.flush_calls += 1

    def close(self) -> None:
        assert threading.get_ident() == self.worker
        self._closed = True


class FakeReadbackLease:
    def __init__(self, value: bytes, *, max_read_chunk: int | None = None) -> None:
        self._buffer = io.BytesIO(value)
        self._max_read_chunk = max_read_chunk
        self.worker: int | None = None
        self.closed = False
        self.read_ranges: list[tuple[int, int]] = []

    @property
    def size_bytes(self) -> int:
        return len(self._buffer.getvalue())

    def handoff_to_worker(self, worker_identity: int) -> None:
        assert worker_identity == threading.get_ident()
        assert self.worker is None
        self.worker = worker_identity

    def readinto(self, buffer: memoryview) -> int:
        assert threading.get_ident() == self.worker
        selected = buffer
        if self._max_read_chunk is not None:
            selected = buffer[: self._max_read_chunk]
        start = self._buffer.tell()
        count = self._buffer.readinto(selected)
        self.read_ranges.append((start, start + count))
        return count

    def seek(self, offset: int, whence: int = 0) -> int:
        assert threading.get_ident() == self.worker
        return self._buffer.seek(offset, whence)

    def tell(self) -> int:
        assert threading.get_ident() == self.worker
        return self._buffer.tell()

    def close(self) -> None:
        assert threading.get_ident() == self.worker
        self.closed = True


def make_lane(name: LaneName, *, overload: OverloadPolicy = OverloadPolicy.FAIL_RUN, items: int = 32) -> BoundedLane:
    return BoundedLane(
        name,
        max_items=items,
        max_bytes=1 << 20,
        overload=overload,
        all_streams_optional=overload is not OverloadPolicy.FAIL_RUN,
    )


def spec(stream_id: str, lane: LaneName, *, required: bool) -> StreamSpec:
    return StreamSpec(
        stream_id=stream_id,
        schema_id=f"{stream_id}.schema/1",
        lane=lane,
        required=required,
        schema_document={"type": "bytes"},
    )


def batching(
    *,
    max_items: int = 256,
    max_bytes: int = 1 << 20,
    max_sim_duration_s: float = 1.0,
) -> BatchingConfig:
    return BatchingConfig(max_items, max_bytes, max_sim_duration_s)


def item(
    stream_id: str,
    record: int,
    source: int,
    payload: bytes = b"x",
    *,
    estimate: int | None = None,
    generation: int = 1,
    tick: int | None = None,
    sim_time_s: float | None = None,
) -> CaptureItem:
    return CaptureItem(
        stream_id=stream_id,
        record_sequence=record,
        source_sequence=source,
        generation=generation,
        tick=record if tick is None else tick,
        sim_time_s=record / 60.0 if sim_time_s is None else sim_time_s,
        payload=payload,
        estimated_size_bytes=len(payload) if estimate is None else estimate,
    )


def finish(worker: RecordWorker, lease: FakeWriteLease, *, cut: int) -> FSRReader:
    worker.request_finalize(last_record_sequence=cut, completion={"status": "complete"})
    assert worker.wait_written(10.0)
    assert worker.failure is None
    readback = FakeReadbackLease(lease.buffer.getvalue())
    worker.provide_readback(readback)
    assert worker.wait_validated(10.0)
    worker.join(10.0)
    assert not worker.is_alive
    assert worker.failure is None
    assert readback.closed
    return FSRReader(io.BytesIO(lease.buffer.getvalue()))


def test_worker_abandons_writer_spool_after_initialization_failure(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    created: list[TrackingWriter] = []

    class TrackingWriter(FSRWriter):
        def __init__(self, *args: object, **kwargs: object) -> None:
            super().__init__(*args, **kwargs)
            self.closed_by_worker = False
            created.append(self)

        def define_schema(self, schema_id: str, document: object) -> None:
            del schema_id, document
            raise RuntimeError("injected schema failure")

        def close(self) -> None:
            self.closed_by_worker = True
            super().close()

    monkeypatch.setattr(worker_module, "FSRWriter", TrackingWriter)
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(make_lane(LaneName.CRITICAL),),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "writer-initialization-failure"},
        batching=batching(),
    )

    worker.start()
    assert worker.wait_ready(2.0)
    worker.join(2.0)

    assert not worker.is_alive
    assert worker.failure is not None
    assert created[0].closed_by_worker is True
    assert created[0].failed is True


def test_global_merge_writes_three_lanes_in_record_sequence_order() -> None:
    critical = make_lane(LaneName.CRITICAL)
    numeric = make_lane(LaneName.NUMERIC)
    media = make_lane(LaneName.MEDIA)
    assert media.try_publish(item("camera", 4, 1, b"rgb")) is PublishStatus.ACCEPTED
    assert critical.try_publish(item("control", 1, 1)) is PublishStatus.ACCEPTED
    assert critical.try_publish(item("control", 3, 2)) is PublishStatus.ACCEPTED
    assert numeric.try_publish(item("joints", 2, 1)) is PublishStatus.ACCEPTED
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical, numeric, media),
        streams=(
            spec("control", LaneName.CRITICAL, required=True),
            spec("joints", LaneName.NUMERIC, required=True),
            spec("camera", LaneName.MEDIA, required=False),
        ),
        manifest={"run_id": "run-1"},
        batching=batching(),
    )
    worker.start()
    assert worker.wait_ready(2.0)
    reader = finish(worker, lease, cut=4)
    assert [record.record_sequence for record in reader.records()] == [1, 2, 3, 4]
    assert reader.footer.primary_integrity == "complete"


def test_worker_embeds_geometry_assets_before_temporal_records() -> None:
    critical = make_lane(LaneName.CRITICAL)
    assert critical.try_publish(item("control", 1, 1)) is PublishStatus.ACCEPTED
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "geometry-assets"},
        batching=batching(),
        assets=(
            EmbeddedAsset(
                asset_id="scene.geometry.index",
                media_type="application/vnd.fastsim.scene-geometry+json",
                payload_codec="fastsim-scene-geometry-zlib-json-v1",
                attributes={"schema": "fastsim-scene-geometry/1"},
                payload=b"compressed-index",
            ),
        ),
    )
    worker.start()
    assert worker.wait_ready(2.0)
    reader = finish(worker, lease, cut=1)

    assert tuple(reader.assets) == ("scene.geometry.index",)
    metadata, payload = reader.read_asset("scene.geometry.index")
    assert metadata["payload_codec"] == "fastsim-scene-geometry-zlib-json-v1"
    assert payload == b"compressed-index"


def test_large_geometry_startup_prefix_does_not_false_overload_default_critical_bytes() -> None:
    critical = BoundedLane(
        LaneName.CRITICAL,
        max_items=4096,
        max_bytes=64 << 20,
        overload=OverloadPolicy.FAIL_RUN,
        all_streams_optional=False,
    )
    lease = FakeWriteLease(delay_s=0.0001)
    asset_payload = b"geometry" * (1 << 19)
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(lifecycle_stream(),),
        manifest={"run_id": "large-geometry-history"},
        batching=batching(),
        assets=(
            EmbeddedAsset(
                asset_id="scene.geometry.resource.large.part.0",
                media_type="application/vnd.fastsim.geometry-resource",
                payload_codec="fastsim-scene-geometry-zlib-v1",
                attributes={"raw_length": len(asset_payload)},
                payload=asset_payload,
            ),
        ),
    )
    worker.start()
    assert worker.wait_ready(5.0)

    for sequence in range(1, 97):
        envelope = RunLifecycleEnvelope(
            record_sequence=sequence,
            lifecycle_sequence=sequence,
            run_id="run-1",
            plan_digest="a" * 64,
            event_kind="prepared",
            runtime_state="ready",
            published_monotonic_ns=sequence,
            committed=None,
            details=freeze({"sequence": sequence}),
        )
        assert critical.try_publish(translate_lifecycle(envelope).capture) is PublishStatus.ACCEPTED
    worker.notify()

    metrics = critical.metrics()
    assert metrics.high_water_items == 96
    assert metrics.high_water_bytes < 64 << 20
    assert metrics.failed is False
    reader = finish(worker, lease, cut=96)
    assert len(reader.records()) == 96
    assert tuple(reader.assets) == ("scene.geometry.resource.large.part.0",)
    assert reader.read_asset("scene.geometry.resource.large.part.0")[1] == asset_payload


def test_one_shared_lane_accepts_concurrent_source_arrival_out_of_global_order() -> None:
    critical = make_lane(LaneName.CRITICAL)
    assert critical.try_publish(item("control", 2, 2)) is PublishStatus.ACCEPTED
    assert critical.try_publish(item("control", 1, 1)) is PublishStatus.ACCEPTED
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-out-of-order-arrival"},
        batching=batching(),
    )
    worker.start()
    assert worker.wait_ready(2.0)
    reader = finish(worker, lease, cut=2)
    assert [record.record_sequence for record in reader.records()] == [1, 2]


def test_full_merge_heap_recovers_a_late_expected_sequence_from_a_lane() -> None:
    critical = make_lane(LaneName.CRITICAL, items=2)
    assert critical.try_publish(item("control", 2, 2)) is PublishStatus.ACCEPTED
    assert critical.try_publish(item("control", 3, 3)) is PublishStatus.ACCEPTED
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-full-merge-heap"},
        batching=batching(),
    )
    worker.start()
    assert worker.wait_ready(2.0)
    for _ in range(100):
        if critical.metrics().dequeued == 2:
            break
        time.sleep(0.001)
    assert critical.metrics().dequeued == 2
    assert critical.try_publish(item("control", 1, 1)) is PublishStatus.ACCEPTED
    worker.notify()
    reader = finish(worker, lease, cut=3)
    assert [record.record_sequence for record in reader.records()] == [1, 2, 3]


def test_optional_drop_is_written_as_exact_gap_and_degrades_primary() -> None:
    critical = make_lane(LaneName.CRITICAL)
    numeric = make_lane(LaneName.NUMERIC, overload=OverloadPolicy.DROP_NEWEST, items=1)
    assert critical.try_publish(item("control", 1, 1)) is PublishStatus.ACCEPTED
    assert numeric.try_publish(item("joints", 2, 1)) is PublishStatus.ACCEPTED
    assert numeric.try_publish(item("joints", 3, 2)) is PublishStatus.DROPPED
    assert critical.try_publish(item("control", 4, 2)) is PublishStatus.ACCEPTED
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical, numeric),
        streams=(
            spec("control", LaneName.CRITICAL, required=True),
            spec("joints", LaneName.NUMERIC, required=False),
        ),
        manifest={"run_id": "run-2"},
        batching=batching(),
    )
    worker.start()
    assert worker.wait_ready(2.0)
    reader = finish(worker, lease, cut=4)
    assert [record.record_sequence for record in reader.records(include_gaps=True)] == [1, 2, 3, 4]
    gap = reader.read_gap(reader.gaps()[0])
    assert (gap.first_record_sequence, gap.last_record_sequence, gap.reason) == (3, 3, "drop_newest")
    assert reader.footer.primary_integrity == "degraded"
    assert reader.footer.command_replayable is True


def test_encoded_size_exceeding_admitted_upper_bound_fails_closed() -> None:
    critical = make_lane(LaneName.CRITICAL)
    assert critical.try_publish(item("control", 1, 1, b"four", estimate=1)) is PublishStatus.ACCEPTED
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-3"},
        batching=batching(),
    )
    worker.start()
    worker.request_finalize(last_record_sequence=1, completion={"status": "complete"})
    assert worker.wait_written(2.0)
    worker.join(2.0)
    assert worker.failure is not None
    assert "conservative byte bound" in worker.failure.message


def test_separate_encoded_limit_allows_worker_output_larger_than_queue_source_estimate() -> None:
    media = make_lane(LaneName.MEDIA)
    publisher_identity = threading.get_ident()
    encoded_on: list[int] = []

    def encode(_: object) -> bytes:
        encoded_on.append(threading.get_ident())
        return b"encoded-payload"

    stream = StreamSpec(
        stream_id="camera",
        schema_id="camera.schema/1",
        lane=LaneName.MEDIA,
        required=False,
        encoder=encode,
        max_encoded_size_bytes=64,
    )
    assert media.try_publish(item("camera", 1, 1, b"x", estimate=1)) is PublishStatus.ACCEPTED
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(media,),
        streams=(stream,),
        manifest={"run_id": "run-encoded-bound"},
        batching=batching(),
    )
    worker.start()
    assert worker.wait_ready(2.0)
    reader = finish(worker, lease, cut=1)
    assert reader.read_payload(reader.records()[0]) == b"encoded-payload"
    assert encoded_on == [lease.worker]
    assert lease.worker != publisher_identity
    assert lease.closed is True


def test_encoded_limit_failure_closes_worker_lease_and_latches_error() -> None:
    media = make_lane(LaneName.MEDIA)
    stream = StreamSpec(
        stream_id="camera",
        schema_id="camera.schema/1",
        lane=LaneName.MEDIA,
        required=False,
        encoder=lambda _: b"too-large",
        max_encoded_size_bytes=4,
    )
    assert media.try_publish(item("camera", 1, 1, b"x", estimate=1)) is PublishStatus.ACCEPTED
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(media,),
        streams=(stream,),
        manifest={"run_id": "run-encoded-limit-failure"},
        batching=batching(),
    )
    worker.start()
    worker.request_finalize(last_record_sequence=1, completion={"status": "complete"})
    assert worker.wait_written(2.0)
    worker.join(2.0)
    assert worker.is_alive is False
    assert worker.failure is not None
    assert "declared encoded byte limit" in worker.failure.message
    assert lease.closed is True


def test_missing_bootstrap_prefix_is_fatal_not_synthesized_as_gap() -> None:
    critical = make_lane(LaneName.CRITICAL)
    assert critical.try_publish(item("control", 2, 1)) is PublishStatus.ACCEPTED
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-bootstrap"},
        batching=batching(),
    )
    worker.start()
    worker.request_finalize(last_record_sequence=2, completion={"status": "complete"})
    assert worker.wait_written(2.0)
    worker.join(2.0)
    assert worker.failure is not None
    assert "unexplained global Record sequence hole at 1" in worker.failure.message


def test_slow_writer_never_puts_storage_wait_on_try_publish_path() -> None:
    critical = make_lane(LaneName.CRITICAL, items=256)
    lease = FakeWriteLease(delay_s=0.001)
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-slow"},
        batching=batching(),
    )
    worker.start()
    assert worker.wait_ready(5.0)
    start = time.perf_counter()
    for sequence in range(1, 101):
        assert critical.try_publish(item("control", sequence, sequence)) is PublishStatus.ACCEPTED
        worker.notify()
    authority_elapsed = time.perf_counter() - start
    reader = finish(worker, lease, cut=100)
    assert len(reader.records()) == 100
    assert authority_elapsed < 0.1


def test_stalled_writer_reaches_exact_critical_overload_while_fake_ticks_keep_advancing() -> None:
    critical = make_lane(LaneName.CRITICAL, items=4)
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-stalled"},
        batching=batching(max_items=1),
    )
    worker.start()
    assert worker.wait_ready(2.0)
    lease.stall.set()
    assert critical.try_publish(item("control", 1, 1)) is PublishStatus.ACCEPTED
    worker.notify()
    assert lease.write_stalled.wait(2.0)

    fake_tick = 1
    statuses: list[PublishStatus] = []
    started = time.perf_counter()
    for sequence in range(2, 102):
        statuses.append(critical.try_publish(item("control", sequence, sequence)))
        fake_tick += 1
    elapsed = time.perf_counter() - started
    assert fake_tick == 101
    assert PublishStatus.FAILED in statuses
    assert critical.metrics().lost_items == 0
    assert elapsed < 0.1

    lease.release_write.set()
    assert worker.wait_written(2.0)
    worker.join(2.0)
    assert worker.failure is not None
    assert "capacity exceeded" in worker.failure.message


def test_payload_encoder_runs_only_on_dedicated_writer_thread() -> None:
    encoder_threads: list[int] = []

    def encoder(value: object) -> bytes:
        encoder_threads.append(threading.get_ident())
        assert isinstance(value, bytes)
        return value

    critical = make_lane(LaneName.CRITICAL)
    critical.try_publish(item("control", 1, 1))
    base = spec("control", LaneName.CRITICAL, required=True)
    stream = StreamSpec(
        base.stream_id,
        base.schema_id,
        base.lane,
        base.required,
        base.schema_document,
        encoder=encoder,
    )
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(stream,),
        manifest={"run_id": "run-encoder"},
        batching=batching(),
    )
    authority_thread = threading.get_ident()
    worker.start()
    assert worker.wait_ready(2.0)
    finish(worker, lease, cut=1)
    assert encoder_threads == [lease.worker]
    assert lease.worker != authority_thread


def test_readback_corruption_is_latched_before_commit_can_be_confirmed() -> None:
    critical = make_lane(LaneName.CRITICAL)
    critical.try_publish(item("control", 1, 1))
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-corrupt"},
        batching=batching(),
    )
    worker.start()
    worker.request_finalize(last_record_sequence=1, completion={"status": "complete"})
    assert worker.wait_written(2.0)
    damaged = bytearray(lease.buffer.getvalue())
    damaged[-1] ^= 0x01
    worker.provide_readback(FakeReadbackLease(bytes(damaged)))
    assert worker.wait_validated(2.0)
    worker.join(2.0)
    assert worker.failure is not None


def test_manifest_is_detached_before_writer_thread_starts() -> None:
    manifest: dict[str, object] = {"run_id": "run-frozen", "labels": ["a"]}
    critical = make_lane(LaneName.CRITICAL)
    critical.try_publish(item("control", 1, 1))
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest=manifest,
        batching=batching(),
    )
    manifest["run_id"] = "mutated"
    labels = manifest["labels"]
    assert isinstance(labels, list)
    labels.append("b")
    worker.start()
    assert worker.wait_ready(2.0)
    reader = finish(worker, lease, cut=1)
    assert reader.manifest == {"run_id": "run-frozen", "labels": ["a"]}


def test_structural_readback_receipt_covers_structure_without_file_digest() -> None:
    critical = make_lane(LaneName.CRITICAL)
    critical.try_publish(item("control", 1, 1))
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-receipt"},
        batching=batching(),
    )
    worker.start()
    assert worker.wait_ready(2.0)
    finish(worker, lease, cut=1)
    receipt = worker.validation_receipt
    assert receipt is not None
    assert receipt.schema == "fastsim-run-output-validation/2"
    assert receipt.validator_schema == "fastsim-fsr-validation/1"
    assert receipt.validation_profile == "writer-finalization-footer"
    assert receipt.validated_bytes == len(lease.buffer.getvalue())
    assert receipt.integrity == "structural"
    assert receipt.content_sha256 is None
    assert receipt.footer_identity.startswith("sha256:")
    assert len(receipt.footer_identity) == len("sha256:") + 64


def test_structural_record_readback_seeks_over_payload() -> None:
    critical = make_lane(LaneName.CRITICAL)
    critical.try_publish(item("control", 1, 1, b"payload-read-once"))
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-single-readback-pass"},
        batching=batching(),
    )
    worker.start()
    worker.request_finalize(last_record_sequence=1, completion={"status": "complete"})
    assert worker.wait_written(2.0)
    data = lease.buffer.getvalue()
    record = FSRReader(io.BytesIO(data)).records()[0]
    readback = FakeReadbackLease(data)

    worker.provide_readback(readback)
    assert worker.wait_validated(2.0)
    worker.join(2.0)

    payload_start = record.offset + FRAME_STRUCT.size + record.metadata_length
    payload_end = payload_start + record.payload_length
    payload_bytes_read = sum(
        max(0, min(end, payload_end) - max(start, payload_start)) for start, end in readback.read_ranges
    )
    assert worker.failure is None
    assert payload_bytes_read == 0
    assert worker.validation_receipt is not None
    assert worker.validation_receipt.content_sha256 is None


@pytest.mark.parametrize(
    ("integrity", "profile", "fsr_profile"),
    [
        ("fast", "frame-and-file-sha256", FAST_INTEGRITY_PROFILE),
        ("strong", "strong-inventory-and-file-sha256", STRONG_INTEGRITY_PROFILE),
    ],
)
def test_explicit_digest_profiles_produce_a_sha256_receipt(
    integrity: str,
    profile: str,
    fsr_profile: str,
) -> None:
    critical = make_lane(LaneName.CRITICAL)
    critical.try_publish(item("control", 1, 1, b"explicit-digest"))
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": f"run-{integrity}"},
        batching=batching(),
        integrity=integrity,
    )
    worker.start()
    assert worker.wait_ready(2.0)
    reader = finish(worker, lease, cut=1)

    receipt = worker.validation_receipt
    assert receipt is not None
    assert receipt.integrity == "sha256"
    assert receipt.validation_profile == profile
    assert receipt.content_sha256 == hashlib.sha256(lease.buffer.getvalue()).hexdigest()
    assert reader.footer.integrity_profile == fsr_profile


def test_readback_port_supports_partial_readinto_and_rejects_unbounded_reads() -> None:
    lease = FakeReadbackLease(b"abcdef", max_read_chunk=2)
    lease.handoff_to_worker(threading.get_ident())
    port = BoundedReadbackLeasePort(lease, max_read_bytes=4)
    assert port.read(4) == b"abcd"
    assert port.read(4) == b"ef"
    with pytest.raises(ValueError, match="explicit"):
        port.read()
    with pytest.raises(ValueError, match="bound"):
        port.read(5)


@pytest.mark.parametrize(
    ("policy", "values"),
    [
        (batching(max_items=2, max_bytes=1 << 20, max_sim_duration_s=10.0), ((1, 1), (2, 1))),
        (batching(max_items=100, max_bytes=2, max_sim_duration_s=10.0), ((1, 1), (2, 1))),
        (batching(max_items=100, max_bytes=1 << 20, max_sim_duration_s=0.01), ((1, 1), (2, 1))),
    ],
    ids=("item-threshold", "byte-threshold", "simulation-duration-threshold"),
)
def test_writer_flushes_a_batch_when_any_configured_threshold_is_reached(
    policy: BatchingConfig,
    values: tuple[tuple[int, int], ...],
) -> None:
    critical = make_lane(LaneName.CRITICAL)
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-batch-threshold"},
        batching=policy,
    )
    worker.start()
    assert worker.wait_ready(2.0)
    for sequence, estimate in values:
        assert critical.try_publish(item("control", sequence, sequence, estimate=estimate)) is PublishStatus.ACCEPTED
        worker.notify()
    deadline = time.monotonic() + 2.0
    while lease.flush_calls == 0 and time.monotonic() < deadline:
        time.sleep(0.001)
    assert lease.flush_calls == 1
    finish(worker, lease, cut=len(values))
    assert worker.summary is not None
    assert worker.summary.batch_count == 1


def test_finalize_forces_a_partial_batch_flush() -> None:
    critical = make_lane(LaneName.CRITICAL)
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-finalize-flush"},
        batching=batching(max_items=100, max_bytes=1 << 20, max_sim_duration_s=10.0),
    )
    worker.start()
    assert worker.wait_ready(2.0)
    assert critical.try_publish(item("control", 1, 1)) is PublishStatus.ACCEPTED
    worker.notify()
    time.sleep(0.02)
    assert lease.flush_calls == 0
    finish(worker, lease, cut=1)
    assert lease.flush_calls == 2  # one forced data-batch flush plus FSR footer flush
    assert worker.summary is not None
    assert worker.summary.batch_count == 1


def test_batch_byte_threshold_uses_encoded_payload_not_conservative_admission_estimate() -> None:
    critical = make_lane(LaneName.CRITICAL)
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-exact-batch-bytes"},
        batching=batching(max_items=100, max_bytes=3, max_sim_duration_s=10.0),
    )
    worker.start()
    assert worker.wait_ready(2.0)
    for sequence in (1, 2):
        assert critical.try_publish(item("control", sequence, sequence, estimate=1000)) is PublishStatus.ACCEPTED
        worker.notify()
    time.sleep(0.02)
    assert lease.flush_calls == 0

    reader = finish(worker, lease, cut=2)
    assert worker.summary is not None
    assert worker.summary.batch_count == 1
    assert worker.summary.integrity_profile == STRUCTURAL_INTEGRITY_PROFILE
    assert reader.footer.integrity_profile == STRUCTURAL_INTEGRITY_PROFILE


def test_conservative_estimates_do_not_change_fsr_bytes() -> None:
    def capture(estimates: tuple[int, int]) -> bytes:
        critical = make_lane(LaneName.CRITICAL)
        for sequence, estimate in enumerate(estimates, start=1):
            assert (
                critical.try_publish(item("control", sequence, sequence, estimate=estimate)) is PublishStatus.ACCEPTED
            )
        lease = FakeWriteLease()
        worker = RecordWorker(
            lease=lease,
            lanes=(critical,),
            streams=(spec("control", LaneName.CRITICAL, required=True),),
            manifest={"run_id": "run-estimate-independent-bytes"},
            batching=batching(max_items=100, max_bytes=3, max_sim_duration_s=10.0),
        )
        worker.start()
        assert worker.wait_ready(2.0)
        finish(worker, lease, cut=2)
        return lease.buffer.getvalue()

    assert capture((1, 1)) == capture((1000, 1000))


def test_reset_generation_is_preserved_and_offline_seek_is_unambiguous() -> None:
    critical = make_lane(LaneName.CRITICAL)
    values = (
        item("control", 1, 1, b"g1-t0", generation=1, tick=0, sim_time_s=0.0),
        item("control", 2, 2, b"g1-t1", generation=1, tick=1, sim_time_s=1.0 / 60.0),
        item("control", 3, 3, b"g2-t0", generation=2, tick=0, sim_time_s=0.0),
        item("control", 4, 4, b"g2-t1", generation=2, tick=1, sim_time_s=1.0 / 60.0),
    )
    for value in values:
        assert critical.try_publish(value) is PublishStatus.ACCEPTED
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-reset"},
        batching=batching(),
    )
    worker.start()
    assert worker.wait_ready(2.0)
    reader = finish(worker, lease, cut=4)

    records = reader.records()
    assert [(record.generation, record.tick) for record in records] == [(1, 0), (1, 1), (2, 0), (2, 1)]
    by_tick = reader.seek("control", generation=2, tick=0, mode="exact")
    by_time = reader.seek("control", generation=2, sim_time_s=1.0 / 60.0, mode="exact")
    assert by_tick is not None and reader.read_payload(by_tick) == b"g2-t0"
    assert by_time is not None and reader.read_payload(by_time) == b"g2-t1"


@pytest.mark.parametrize("event_run_id,verified", [("run-evidence", True), ("other-run", False), (None, False)])
def test_structural_finalization_never_constructs_reader_and_captures_mission(monkeypatch, event_run_id, verified):
    import json

    def forbidden_reader(*args, **kwargs):
        raise AssertionError("normal finalization must not scan FSR")

    monkeypatch.setattr(worker_module, "FSRReader", forbidden_reader)
    critical = make_lane(LaneName.CRITICAL)
    event = {
        "event_kind": "completion_requested",
        "run_id": event_run_id,
        "details": {"outcome": "succeeded", "reason_code": "MISSION_COMPLETED"},
    }
    payload = json.dumps(event).encode()
    capture = CaptureItem(
        "run.lifecycle", 1, 1, 1, 1, 0.1, payload, len(payload), {"event_kind": "completion_requested"}
    )
    critical.try_publish(capture)
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("run.lifecycle", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-evidence"},
        batching=batching(),
    )
    worker.start()
    reader = finish(worker, lease, cut=1)
    evidence = reader.footer.completion["recorder_finalization"]
    assert evidence["schema"] == "fastsim-recorder-finalization/1"
    assert evidence["mission_completion"]["reason_code"] == "MISSION_COMPLETED"
    assert evidence["mission_completion"]["run_id_verified"] is verified
    assert reader.footer.completion["status"] == "complete"


def test_writer_counter_mismatch_fails_finalization(monkeypatch):
    actual = worker_module.read_finalization

    def wrong_counter(port, **kwargs):
        result = actual(port)
        result["footer"]["data_record_count"] += 1
        return result

    monkeypatch.setattr(worker_module, "read_finalization", wrong_counter)
    critical = make_lane(LaneName.CRITICAL)
    critical.try_publish(item("control", 1, 1))
    lease = FakeWriteLease()
    worker = RecordWorker(
        lease=lease,
        lanes=(critical,),
        streams=(spec("control", LaneName.CRITICAL, required=True),),
        manifest={"run_id": "run-counter"},
        batching=batching(),
    )
    worker.start()
    worker.request_finalize(last_record_sequence=1, completion={"status": "complete"})
    assert worker.wait_written(2)
    worker.provide_readback(FakeReadbackLease(lease.buffer.getvalue()))
    assert worker.wait_validated(2)
    worker.join(2)
    assert worker.failure is not None
    assert "differs from the writer summary" in worker.failure.message
