from __future__ import annotations

import threading
import time
from dataclasses import dataclass

import pytest
from fastsim_recording_format import GapRecord

from fastsim_plugin_record.lanes import BoundedLane, LaneConfigurationError
from fastsim_plugin_record.model import (
    CaptureItem,
    ImmutableEnvelope,
    LaneName,
    OverloadPolicy,
    PublishStatus,
    StreamSpec,
)


def item(sequence: int, *, size: int = 4, stream: str = "numeric") -> CaptureItem:
    return CaptureItem(
        stream_id=stream,
        record_sequence=sequence,
        source_sequence=sequence,
        generation=1,
        tick=sequence,
        sim_time_s=sequence / 60.0,
        payload=b"x" * size,
        estimated_size_bytes=size,
    )


def lane(policy: OverloadPolicy, *, items: int = 2, size: int = 8) -> BoundedLane:
    return BoundedLane(
        LaneName.NUMERIC,
        max_items=items,
        max_bytes=size,
        overload=policy,
        all_streams_optional=policy is not OverloadPolicy.FAIL_RUN,
    )


def test_critical_lane_rejects_lossy_policy() -> None:
    with pytest.raises(LaneConfigurationError):
        BoundedLane(
            LaneName.CRITICAL,
            max_items=1,
            max_bytes=1,
            overload=OverloadPolicy.DROP_NEWEST,
            all_streams_optional=True,
        )


def test_lossy_lane_rejects_required_streams() -> None:
    with pytest.raises(LaneConfigurationError):
        BoundedLane(
            LaneName.NUMERIC,
            max_items=1,
            max_bytes=1,
            overload=OverloadPolicy.DROP_OLDEST,
            all_streams_optional=False,
        )


def test_fail_run_latches_without_blocking_or_eviction() -> None:
    target = lane(OverloadPolicy.FAIL_RUN, items=1, size=4)
    assert target.try_publish(item(1)) is PublishStatus.ACCEPTED
    assert target.try_publish(item(2)) is PublishStatus.FAILED
    assert target.failure is not None
    assert target.pop() == item(1)


def test_drop_newest_emits_exact_ordered_gap() -> None:
    target = lane(OverloadPolicy.DROP_NEWEST, items=1, size=4)
    assert target.try_publish(item(1)) is PublishStatus.ACCEPTED
    assert target.try_publish(item(2)) is PublishStatus.DROPPED
    assert target.pop() == item(1)
    gap = target.pop()
    assert isinstance(gap, GapRecord)
    assert (gap.first_record_sequence, gap.last_record_sequence, gap.item_count, gap.byte_count) == (2, 2, 1, 4)


def test_drop_oldest_gap_precedes_surviving_record() -> None:
    target = lane(OverloadPolicy.DROP_OLDEST, items=2, size=8)
    assert target.try_publish(item(1)) is PublishStatus.ACCEPTED
    assert target.try_publish(item(2)) is PublishStatus.ACCEPTED
    assert target.try_publish(item(3)) is PublishStatus.ACCEPTED
    gap = target.pop()
    assert isinstance(gap, GapRecord)
    assert gap.first_record_sequence == gap.last_record_sequence == 1
    assert target.pop() == item(2)
    assert target.pop() == item(3)


def test_adjacent_losses_coalesce_but_never_cross_generation() -> None:
    target = lane(OverloadPolicy.DROP_NEWEST, items=1, size=4)
    assert target.try_publish(item(1)) is PublishStatus.ACCEPTED
    assert target.try_publish(item(2)) is PublishStatus.DROPPED
    assert target.try_publish(item(3)) is PublishStatus.DROPPED
    target.pop()
    gap = target.pop()
    assert isinstance(gap, GapRecord)
    assert (gap.first_record_sequence, gap.last_record_sequence, gap.item_count) == (2, 3, 2)


def test_degrade_closes_lane_and_accounts_each_future_item() -> None:
    target = lane(OverloadPolicy.DEGRADE_RECORDING, items=1, size=4)
    assert target.try_publish(item(1)) is PublishStatus.ACCEPTED
    assert target.try_publish(item(2)) is PublishStatus.DEGRADED
    assert target.try_publish(item(3)) is PublishStatus.DEGRADED
    assert target.metrics().degraded is True
    assert target.pop() == item(1)
    gap = target.pop()
    assert isinstance(gap, GapRecord)
    assert (gap.first_record_sequence, gap.last_record_sequence) == (2, 3)


def test_item_and_byte_high_water_metrics_are_bounded() -> None:
    target = lane(OverloadPolicy.FAIL_RUN, items=3, size=10)
    assert target.try_publish(item(1, size=4)) is PublishStatus.ACCEPTED
    assert target.try_publish(item(2, size=5)) is PublishStatus.ACCEPTED
    metrics = target.metrics()
    assert (metrics.depth_items, metrics.depth_bytes) == (2, 9)
    assert (metrics.high_water_items, metrics.high_water_bytes) == (2, 9)


def test_metadata_is_detached_and_deeply_frozen() -> None:
    schema = {"shape": [1, 2]}
    spec = StreamSpec("s", "schema", LaneName.NUMERIC, False, schema_document=schema)
    schema["shape"].append(3)
    assert spec.schema_document["shape"] == (1, 2)
    attributes = {"unit": "rad"}
    value = CaptureItem("s", 1, 1, 1, 0, 0.0, b"x", 1, attributes)
    attributes["unit"] = "m"
    assert value.attributes["unit"] == "rad"
    with pytest.raises(TypeError):
        value.attributes["unit"] = "s"  # type: ignore[index]


def test_arbitrary_mutable_payload_cannot_cross_thread_boundary() -> None:
    with pytest.raises(TypeError):
        CaptureItem("s", 1, 1, 1, 0, 0.0, {"mutable": True}, 1)  # type: ignore[arg-type]


def test_frozen_dataclass_envelope_is_admitted_only_when_deeply_immutable() -> None:
    @dataclass(frozen=True)
    class Envelope:
        sequence: int
        payload: tuple[str, ...]

    wrapped = ImmutableEnvelope(Envelope(1, ("safe",)))
    value = CaptureItem("s", 1, 1, 1, 0, 0.0, wrapped, 16)
    assert value.payload is wrapped


def test_concurrent_drop_oldest_peek_pop_preserves_exact_global_coverage() -> None:
    target = lane(OverloadPolicy.DROP_OLDEST, items=8, size=32)
    consumed: list[CaptureItem | GapRecord] = []
    producer_done = threading.Event()

    def produce() -> None:
        for sequence in range(1, 501):
            status = target.try_publish(item(sequence))
            assert status is PublishStatus.ACCEPTED
        producer_done.set()

    def consume() -> None:
        while not producer_done.is_set() or target.peek() is not None:
            value = target.pop()
            if value is not None:
                consumed.append(value)
            else:
                time.sleep(0)

    producer = threading.Thread(target=produce)
    consumer = threading.Thread(target=consume)
    producer.start()
    consumer.start()
    producer.join()
    consumer.join()

    covered: list[int] = []
    for value in consumed:
        if isinstance(value, CaptureItem):
            covered.append(value.record_sequence)
        else:
            covered.extend(range(value.first_record_sequence, value.last_record_sequence + 1))
    assert covered == list(range(1, 501))
