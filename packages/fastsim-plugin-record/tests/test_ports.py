from __future__ import annotations

import hashlib
import io
import threading
from array import array

import pytest
from fastsim_recording_format import FSRReader, FSRWriter

from fastsim_plugin_record.ports import AppendOnlyLeasePort, CoalescingAppendOnlyLeasePort


class _Lease:
    def __init__(self, *, max_write_chunk: int | None = None, fail_on_write: int | None = None) -> None:
        self.buffer = io.BytesIO()
        self.max_write_chunk = max_write_chunk
        self.fail_on_write = fail_on_write
        self.worker: int | None = None
        self.write_calls = 0
        self.write_owners: list[object] = []
        self.flush_calls = 0
        self._closed = False

    @property
    def closed(self) -> bool:
        return self._closed

    @property
    def bytes_written(self) -> int:
        return len(self.buffer.getvalue())

    def handoff_to_worker(self, worker_identity: int) -> None:
        assert worker_identity == threading.get_ident()
        self.worker = worker_identity

    def write(self, data: memoryview) -> int:
        assert threading.get_ident() == self.worker
        self.write_calls += 1
        if self.write_calls == self.fail_on_write:
            raise OSError("injected output failure")
        self.write_owners.append(data.obj)
        selected = data if self.max_write_chunk is None else data[: self.max_write_chunk]
        return self.buffer.write(selected)

    def flush(self) -> None:
        assert threading.get_ident() == self.worker
        self.flush_calls += 1

    def close(self) -> None:
        assert threading.get_ident() == self.worker
        self._closed = True


def _claimed_lease(*, max_write_chunk: int | None = None, fail_on_write: int | None = None) -> _Lease:
    lease = _Lease(max_write_chunk=max_write_chunk, fail_on_write=fail_on_write)
    lease.handoff_to_worker(threading.get_ident())
    return lease


def _write_sample(port: AppendOnlyLeasePort | CoalescingAppendOnlyLeasePort) -> None:
    writer = FSRWriter(port)
    writer.write_manifest({"run_id": "coalescing-byte-identity"})
    writer.define_schema("sample.schema/1", {"type": "bytes"})
    writer.define_stream(
        "sample",
        "sample.schema/1",
        required=True,
        attributes={"kind": "observation"},
    )
    for sequence, payload in enumerate((b"one", b"two", b"three"), start=1):
        writer.write_record(
            "sample",
            record_sequence=sequence,
            source_sequence=sequence,
            generation=1,
            tick=sequence,
            sim_time_s=sequence / 60.0,
            payload=payload,
        )
    writer.finalize(completion={"status": "complete"}, last_record_sequence=3)


def test_coalescer_combines_small_writes_and_completes_short_lease_writes() -> None:
    lease = _claimed_lease(max_write_chunk=3)
    port = CoalescingAppendOnlyLeasePort(lease, max_buffer_bytes=16)

    assert port.write(b"ab") == 2
    assert port.write(b"cde") == 3
    assert port.tell() == 5
    assert lease.write_calls == 0

    port.flush()

    assert lease.buffer.getvalue() == b"abcde"
    assert lease.write_calls == 2
    assert lease.flush_calls == 1


def test_coalescer_fails_closed_after_a_partial_drain_failure() -> None:
    lease = _claimed_lease(max_write_chunk=2, fail_on_write=2)
    port = CoalescingAppendOnlyLeasePort(lease, max_buffer_bytes=16)
    assert port.write(b"abcde") == 5

    with pytest.raises(OSError, match="injected"):
        port.flush()
    assert lease.buffer.getvalue() == b"ab"

    with pytest.raises(OSError, match="failed after an incomplete append"):
        port.flush()
    with pytest.raises(OSError, match="failed after an incomplete append"):
        port.write(b"must-not-retry")
    assert lease.buffer.getvalue() == b"ab"


def test_external_memoryview_owner_bypasses_the_small_write_copy_buffer() -> None:
    lease = _claimed_lease()
    port = CoalescingAppendOnlyLeasePort(lease, max_buffer_bytes=64)
    pixels = array("B", range(18))

    assert port.write(b"metadata") == 8
    assert lease.write_calls == 0
    assert port.write(memoryview(pixels)) == len(pixels)

    assert lease.buffer.getvalue() == b"metadata" + bytes(pixels)
    assert lease.write_calls == 2
    assert lease.write_owners[-1] is pixels


def test_coalesced_and_direct_ports_emit_identical_fsr_bytes_and_digest() -> None:
    direct_lease = _claimed_lease()
    coalesced_lease = _claimed_lease()
    _write_sample(AppendOnlyLeasePort(direct_lease))
    _write_sample(CoalescingAppendOnlyLeasePort(coalesced_lease, max_buffer_bytes=128))

    direct = direct_lease.buffer.getvalue()
    coalesced = coalesced_lease.buffer.getvalue()
    assert coalesced == direct
    assert hashlib.sha256(coalesced).digest() == hashlib.sha256(direct).digest()
    assert FSRReader(io.BytesIO(coalesced)).file_sha256 == hashlib.sha256(coalesced).hexdigest()
    assert coalesced_lease.write_calls < direct_lease.write_calls
