"""Bounded, non-waiting intake lanes with exact ordered loss ledgers."""

from __future__ import annotations

from collections import deque
from threading import Lock

from fastsim_recording_format import GapRecord

from .model import CaptureItem, LaneMetrics, LaneName, OverloadPolicy, PublishStatus


class LaneConfigurationError(ValueError):
    pass


class LaneOverloadError(RuntimeError):
    pass


class LossLedgerExhaustedError(RuntimeError):
    pass


class BoundedLane:
    """A lane whose producer path never waits for capacity or writer I/O."""

    def __init__(
        self,
        name: LaneName,
        *,
        max_items: int,
        max_bytes: int,
        overload: OverloadPolicy,
        all_streams_optional: bool,
    ) -> None:
        if max_items < 1 or max_items > 65_536:
            raise LaneConfigurationError("max_items must be in [1, 65536]")
        if max_bytes < 1:
            raise LaneConfigurationError("max_bytes must be positive")
        if name is LaneName.CRITICAL and overload is not OverloadPolicy.FAIL_RUN:
            raise LaneConfigurationError("critical lane supports only fail_run")
        if overload is not OverloadPolicy.FAIL_RUN and not all_streams_optional:
            raise LaneConfigurationError("lossy overload policies require every lane stream to be optional")
        self._name = name
        self._max_items = max_items
        self._max_bytes = max_bytes
        self._overload = overload
        self._items: deque[CaptureItem] = deque()
        self._gaps: deque[GapRecord] = deque()
        self._bytes = 0
        self._high_water_items = 0
        self._high_water_bytes = 0
        self._enqueued = 0
        self._dequeued = 0
        self._lost_items = 0
        self._lost_bytes = 0
        self._closed = False
        self._degraded = False
        self._failure: Exception | None = None
        self._lock = Lock()

    @property
    def name(self) -> LaneName:
        return self._name

    @property
    def max_items(self) -> int:
        return self._max_items

    @property
    def max_bytes(self) -> int:
        return self._max_bytes

    @property
    def failure(self) -> Exception | None:
        with self._lock:
            return self._failure

    def try_publish(self, item: CaptureItem) -> PublishStatus:
        """Admit immediately or apply the configured overload outcome.

        This method contains no queue wait, serialization, compression, hashing,
        filesystem call or worker join. Its lock protects only bounded in-memory state.
        """

        if not isinstance(item, CaptureItem):
            raise TypeError("item must be a CaptureItem")
        with self._lock:
            if self._failure is not None:
                return PublishStatus.FAILED
            if self._closed:
                if self._degraded:
                    return (
                        PublishStatus.DEGRADED if self._record_loss(item, "degrade_recording") else PublishStatus.FAILED
                    )
                return PublishStatus.CLOSED
            if item.estimated_size_bytes > self._max_bytes:
                return self._overload_item(item)
            if len(self._items) < self._max_items and self._bytes + item.estimated_size_bytes <= self._max_bytes:
                self._append(item)
                return PublishStatus.ACCEPTED
            return self._overload_item(item)

    def try_publish_gap(self, gap: GapRecord) -> PublishStatus:
        """Admit one already-declared optional source gap without payload work."""

        if not isinstance(gap, GapRecord):
            raise TypeError("gap must be a GapRecord")
        with self._lock:
            if self._failure is not None:
                return PublishStatus.FAILED
            if self._closed:
                return PublishStatus.CLOSED
            self._degraded = True
            self._lost_items += gap.item_count
            self._lost_bytes += gap.byte_count
            previous = self._gaps[-1] if self._gaps else None
            if (
                previous is not None
                and previous.stream_id == gap.stream_id
                and previous.reason == gap.reason
                and previous.generation == gap.generation
                and previous.last_record_sequence + 1 == gap.first_record_sequence
                and previous.last_source_sequence + 1 == gap.first_source_sequence
            ):
                self._gaps[-1] = GapRecord(
                    stream_id=previous.stream_id,
                    reason=previous.reason,
                    first_record_sequence=previous.first_record_sequence,
                    last_record_sequence=gap.last_record_sequence,
                    first_source_sequence=previous.first_source_sequence,
                    last_source_sequence=gap.last_source_sequence,
                    generation=previous.generation,
                    first_tick=previous.first_tick,
                    last_tick=gap.last_tick,
                    item_count=previous.item_count + gap.item_count,
                    byte_count=previous.byte_count + gap.byte_count,
                )
                return PublishStatus.DEGRADED
            if len(self._gaps) >= self._max_items:
                self._failure = LossLedgerExhaustedError(f"{self._name.value} loss ledger exhausted")
                self._closed = True
                return PublishStatus.FAILED
            self._gaps.append(gap)
            return PublishStatus.DEGRADED

    def peek(self) -> CaptureItem | GapRecord | None:
        with self._lock:
            item = self._items[0] if self._items else None
            gap = self._gaps[0] if self._gaps else None
            if item is None:
                return gap
            if gap is None:
                return item
            return gap if gap.first_record_sequence < item.record_sequence else item

    def pop(self) -> CaptureItem | GapRecord | None:
        with self._lock:
            item = self._items[0] if self._items else None
            gap = self._gaps[0] if self._gaps else None
            if item is None and gap is None:
                return None
            if gap is not None and (item is None or gap.first_record_sequence < item.record_sequence):
                return self._gaps.popleft()
            assert item is not None
            result = self._items.popleft()
            self._bytes -= result.estimated_size_bytes
            self._dequeued += 1
            return result

    def pop_record_sequence(self, record_sequence: int) -> CaptureItem | GapRecord | None:
        """Recover one exact late-arriving record when the worker merge heap is full.

        The normal producer and consumer paths remain O(1). This bounded scan runs
        only while the writer is waiting on a global sequence hole.
        """

        if type(record_sequence) is not int or record_sequence < 1:
            raise ValueError("record_sequence must be a positive exact integer")
        with self._lock:
            for index, item in enumerate(self._items):
                if item.record_sequence != record_sequence:
                    continue
                del self._items[index]
                self._bytes -= item.estimated_size_bytes
                self._dequeued += 1
                return item
            for index, gap in enumerate(self._gaps):
                if gap.first_record_sequence != record_sequence:
                    continue
                del self._gaps[index]
                return gap
            return None

    def close(self) -> None:
        with self._lock:
            self._closed = True

    def metrics(self) -> LaneMetrics:
        with self._lock:
            return LaneMetrics(
                depth_items=len(self._items),
                depth_bytes=self._bytes,
                high_water_items=self._high_water_items,
                high_water_bytes=self._high_water_bytes,
                enqueued=self._enqueued,
                dequeued=self._dequeued,
                lost_items=self._lost_items,
                lost_bytes=self._lost_bytes,
                failed=self._failure is not None,
                degraded=self._degraded,
            )

    def _append(self, item: CaptureItem) -> None:
        self._items.append(item)
        self._bytes += item.estimated_size_bytes
        self._enqueued += 1
        self._high_water_items = max(self._high_water_items, len(self._items))
        self._high_water_bytes = max(self._high_water_bytes, self._bytes)

    def _overload_item(self, item: CaptureItem) -> PublishStatus:
        if self._overload is OverloadPolicy.FAIL_RUN:
            self._failure = LaneOverloadError(f"{self._name.value} lane capacity exceeded")
            return PublishStatus.FAILED
        if self._overload is OverloadPolicy.DROP_NEWEST:
            return PublishStatus.DROPPED if self._record_loss(item, "drop_newest") else PublishStatus.FAILED
        if self._overload is OverloadPolicy.DEGRADE_RECORDING:
            self._degraded = True
            self._closed = True
            return PublishStatus.DEGRADED if self._record_loss(item, "degrade_recording") else PublishStatus.FAILED
        assert self._overload is OverloadPolicy.DROP_OLDEST
        while self._items and (
            len(self._items) >= self._max_items or self._bytes + item.estimated_size_bytes > self._max_bytes
        ):
            lost = self._items.popleft()
            self._bytes -= lost.estimated_size_bytes
            if not self._record_loss(lost, "drop_oldest"):
                return PublishStatus.FAILED
        if item.estimated_size_bytes > self._max_bytes:
            return PublishStatus.DROPPED if self._record_loss(item, "drop_oldest") else PublishStatus.FAILED
        self._append(item)
        return PublishStatus.ACCEPTED

    def _record_loss(self, item: CaptureItem, reason: str) -> bool:
        self._lost_items += 1
        self._lost_bytes += item.estimated_size_bytes
        previous = self._gaps[-1] if self._gaps else None
        if (
            previous is not None
            and previous.stream_id == item.stream_id
            and previous.reason == reason
            and previous.generation == item.generation
            and previous.last_record_sequence + 1 == item.record_sequence
            and previous.last_source_sequence + 1 == item.source_sequence
        ):
            self._gaps[-1] = GapRecord(
                stream_id=previous.stream_id,
                reason=previous.reason,
                first_record_sequence=previous.first_record_sequence,
                last_record_sequence=item.record_sequence,
                first_source_sequence=previous.first_source_sequence,
                last_source_sequence=item.source_sequence,
                generation=previous.generation,
                first_tick=previous.first_tick,
                last_tick=item.tick,
                item_count=previous.item_count + 1,
                byte_count=previous.byte_count + item.estimated_size_bytes,
            )
            return True
        if len(self._gaps) >= self._max_items:
            self._failure = LossLedgerExhaustedError(f"{self._name.value} loss ledger exhausted")
            self._closed = True
            return False
        self._gaps.append(
            GapRecord(
                stream_id=item.stream_id,
                reason=reason,
                first_record_sequence=item.record_sequence,
                last_record_sequence=item.record_sequence,
                first_source_sequence=item.source_sequence,
                last_source_sequence=item.source_sequence,
                generation=item.generation,
                first_tick=item.tick,
                last_tick=item.tick,
                item_count=1,
                byte_count=item.estimated_size_bytes,
            )
        )
        return True


__all__ = (
    "BoundedLane",
    "LaneConfigurationError",
    "LaneOverloadError",
    "LossLedgerExhaustedError",
)
