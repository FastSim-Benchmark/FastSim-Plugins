from __future__ import annotations

import tempfile
import tracemalloc
from io import BytesIO

import pytest

from fastsim_recording_format import FSRLimitError, FSRLimits, FSRReader, FSRStateError, FSRWriter
from fastsim_recording_format import writer as writer_module
from fastsim_recording_format._canonical import encode_canonical


def test_long_inventory_is_streamed_under_a_per_entry_json_node_budget() -> None:
    limits = FSRLimits(max_json_nodes=32)
    with tempfile.TemporaryFile(mode="w+b") as port:
        writer = FSRWriter(port, limits=limits)
        writer.write_manifest({"run_id": "long-index"})
        writer.define_schema("sample/1", {"type": "object"})
        writer.define_stream("samples", "sample/1", required=True)

        tracemalloc.start()
        for sequence in range(1, 10_001):
            writer.write_record(
                "samples",
                record_sequence=sequence,
                source_sequence=sequence,
                generation=0,
                tick=sequence,
                sim_time_s=float(sequence),
            )
        current_bytes, peak_bytes = tracemalloc.get_traced_memory()
        tracemalloc.stop()

        # The destination and both inventory spools are file-backed. Retaining one
        # Python dict per frame would exceed this bound by more than an order of magnitude.
        assert current_bytes < 1_000_000
        assert peak_bytes < 1_000_000
        writer.finalize(completion={"status": "complete"}, last_record_sequence=10_000)

        reader = FSRReader(port, limits=limits)
        assert len(reader.records("samples")) == 10_000


def test_stream_inventory_reservation_bounds_every_encodable_field() -> None:
    maximum = (1 << 64) - 1
    encoded = encode_canonical(
        {
            "first_record_sequence": maximum,
            "frame_count": maximum,
            "gap_count": maximum,
            "last_record_sequence": maximum,
            "record_count": maximum,
            "sha256": "f" * 64,
            "stream_id": "s" * 256,
            "total_payload_bytes": maximum,
        },
        limits=FSRLimits(),
        limit=FSRLimits().max_index_bytes,
    )

    assert len(encoded) <= writer_module._MAX_STREAM_INVENTORY_ENTRY_BYTES


def test_writer_and_reader_share_index_entry_depth_policy() -> None:
    shallow_limits = FSRLimits(max_json_depth=3)
    shallow_port = BytesIO()
    shallow_writer = FSRWriter(shallow_port, limits=shallow_limits)
    size_before = len(shallow_port.getvalue())

    with pytest.raises(FSRLimitError, match="JSON depth"):
        shallow_writer.write_manifest({})

    assert len(shallow_port.getvalue()) == size_before
    assert shallow_writer.failed is True

    roundtrip_limits = FSRLimits(max_json_depth=4)
    roundtrip_port = BytesIO()
    roundtrip_writer = FSRWriter(roundtrip_port, limits=roundtrip_limits)
    roundtrip_writer.write_manifest({})
    roundtrip_writer.finalize(completion={"status": "complete"}, last_record_sequence=0)
    assert FSRReader(roundtrip_port, limits=roundtrip_limits).footer.frame_count == 1


def test_writer_and_reader_share_index_entry_byte_policy() -> None:
    narrow_limits = FSRLimits(max_metadata_bytes=100)
    narrow_port = BytesIO()
    narrow_writer = FSRWriter(narrow_port, limits=narrow_limits)
    size_before = len(narrow_port.getvalue())

    with pytest.raises(FSRLimitError, match="canonical metadata"):
        narrow_writer.write_manifest({})

    assert len(narrow_port.getvalue()) == size_before
    assert narrow_writer.failed is True

    roundtrip_limits = FSRLimits(max_metadata_bytes=300)
    roundtrip_port = BytesIO()
    roundtrip_writer = FSRWriter(roundtrip_port, limits=roundtrip_limits)
    roundtrip_writer.write_manifest({})
    roundtrip_writer.finalize(completion={"status": "complete"}, last_record_sequence=0)
    assert FSRReader(roundtrip_port, limits=roundtrip_limits).footer.frame_count == 1


def test_index_budget_failure_precedes_target_write_and_latches_writer() -> None:
    port = BytesIO()
    writer = FSRWriter(port, limits=FSRLimits(max_index_bytes=4_000))
    writer.write_manifest({"run_id": "bounded-index"})
    writer.define_schema("sample/1", {"type": "object"})
    writer.define_stream("samples", "sample/1", required=True)

    for sequence in range(1, 100):
        size_before = len(port.getvalue())
        try:
            writer.write_record(
                "samples",
                record_sequence=sequence,
                source_sequence=sequence,
                generation=0,
                tick=sequence,
                sim_time_s=float(sequence),
            )
        except FSRLimitError:
            assert len(port.getvalue()) == size_before
            break
    else:  # pragma: no cover - guards the regression fixture itself
        raise AssertionError("the deliberately small index budget was not exhausted")

    assert writer.failed is True
    with pytest.raises(FSRStateError, match="failed or has been aborted"):
        writer.finalize(completion={"status": "complete"}, last_record_sequence=sequence - 1)


class _FlushFailurePort(BytesIO):
    def flush(self) -> None:
        raise OSError("injected flush failure")


def test_private_spools_close_on_abort_and_finalize_exception(monkeypatch: pytest.MonkeyPatch) -> None:
    created: list[BytesIO] = []

    def make_spool(*, mode: str) -> BytesIO:
        assert mode == "w+b"
        spool = BytesIO()
        created.append(spool)
        return spool

    monkeypatch.setattr(writer_module.tempfile, "TemporaryFile", make_spool)

    abandoned = FSRWriter(BytesIO())
    abandoned.abort()
    assert created[0].closed

    failed = FSRWriter(_FlushFailurePort())
    failed.write_manifest({"run_id": "flush-failure"})
    with pytest.raises(OSError, match="injected flush failure"):
        failed.finalize(completion={"status": "complete"}, last_record_sequence=0)
    assert failed.failed is True
    assert all(spool.closed for spool in created)
