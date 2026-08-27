from __future__ import annotations

import hashlib
import json
from collections.abc import Callable
from io import BytesIO
from typing import Any

import pytest
from _fixtures import build_sample, read_sample

from fastsim_recording_format import (
    FSRError,
    FSRIntegrityError,
    FSRLimitError,
    FSRLimits,
    FSRReader,
    FSRStateError,
    FSRWriter,
    GapRecord,
)
from fastsim_recording_format._binary import (
    FRAME_STRUCT,
    TRAILER_MAGIC,
    TRAILER_RESERVED,
    TRAILER_STRUCT,
    FrameKind,
    encode_frame_prefix,
)
from fastsim_recording_format._canonical import encode_canonical


def _container_metadata(data: bytes) -> tuple[int, dict[str, Any], dict[str, Any], bytes]:
    trailer_offset = len(data) - TRAILER_STRUCT.size
    _, footer_offset, footer_size, _, _ = TRAILER_STRUCT.unpack(data[trailer_offset:])
    footer_frame = data[footer_offset : footer_offset + footer_size]
    _, _, _, _, footer_metadata_length, _ = FRAME_STRUCT.unpack(footer_frame[: FRAME_STRUCT.size])
    footer = json.loads(footer_frame[FRAME_STRUCT.size : FRAME_STRUCT.size + footer_metadata_length])
    index_offset = footer["index_offset"]
    index_size = footer["index_size_bytes"]
    index_frame = data[index_offset : index_offset + index_size]
    _, _, _, _, index_metadata_length, _ = FRAME_STRUCT.unpack(index_frame[: FRAME_STRUCT.size])
    index_bytes = index_frame[FRAME_STRUCT.size : FRAME_STRUCT.size + index_metadata_length]
    index = json.loads(index_bytes)
    return index_offset, footer, index, index_bytes


def _rebuild(
    original: bytes,
    *,
    index_bytes: bytes | None = None,
    data_prefix: bytes | None = None,
    footer_encoder: Callable[[dict[str, Any]], bytes] | None = None,
) -> bytes:
    index_offset, footer, _, original_index_bytes = _container_metadata(original)
    prefix = original[:index_offset] if data_prefix is None else data_prefix
    raw_index = original_index_bytes if index_bytes is None else index_bytes
    index_frame = encode_frame_prefix(FrameKind.INDEX, len(raw_index), 0) + raw_index
    footer["index_offset"] = len(prefix)
    footer["index_size_bytes"] = len(index_frame)
    footer["index_sha256"] = hashlib.sha256(index_frame).hexdigest()
    footer["content_end_offset"] = len(prefix) + len(index_frame)
    if "content_sha256" in footer:
        footer["content_sha256"] = hashlib.sha256(prefix + index_frame).hexdigest()
    encode_footer = footer_encoder or (
        lambda value: encode_canonical(value, limits=FSRLimits(), limit=FSRLimits().max_footer_bytes)
    )
    footer_bytes = encode_footer(footer)
    footer_frame = encode_frame_prefix(FrameKind.FOOTER, len(footer_bytes), 0) + footer_bytes
    trailer = TRAILER_STRUCT.pack(
        TRAILER_MAGIC,
        len(prefix) + len(index_frame),
        len(footer_frame),
        hashlib.sha256(footer_frame).digest(),
        TRAILER_RESERVED,
    )
    return prefix + index_frame + footer_frame + trailer


def _mutate_index(transform: Callable[[dict[str, Any]], None]) -> bytes:
    original = build_sample()
    _, _, index, _ = _container_metadata(original)
    transform(index)
    index_bytes = encode_canonical(index, limits=FSRLimits(), limit=FSRLimits().max_index_bytes)
    return _rebuild(original, index_bytes=index_bytes)


def test_noncanonical_index_is_rejected_even_with_valid_outer_digests() -> None:
    original = build_sample()
    _, _, index, _ = _container_metadata(original)
    noncanonical = json.dumps(index, ensure_ascii=False, sort_keys=False, indent=1).encode()
    candidate = _rebuild(original, index_bytes=noncanonical)

    with pytest.raises(FSRError, match="not in canonical byte form"):
        FSRReader(BytesIO(candidate))


def test_duplicate_json_key_is_rejected_even_with_valid_outer_digests() -> None:
    original = build_sample()
    _, _, _, canonical = _container_metadata(original)
    assert canonical.startswith(b'{"canonical_profile":')
    duplicate = b'{"canonical_profile":"fastsim-fsr-cjson/1",' + canonical[1:]
    candidate = _rebuild(original, index_bytes=duplicate)

    with pytest.raises(FSRError, match="duplicate JSON key"):
        FSRReader(BytesIO(candidate))


def test_streamed_root_key_rejects_unpaired_surrogate_as_fsr_error() -> None:
    original = build_sample()
    _, _, _, canonical = _container_metadata(original)
    invalid = canonical.replace(b'"canonical_profile"', b'"\\ud800"', 1)
    assert invalid != canonical

    with pytest.raises(FSRError, match="invalid JSON string"):
        FSRReader(BytesIO(_rebuild(original, index_bytes=invalid)), limits=FSRLimits(io_chunk_bytes=1))


def test_duplicate_key_inside_one_streamed_index_entry_is_rejected() -> None:
    original = build_sample()
    _, _, _, canonical = _container_metadata(original)
    marker = b'"frames":[{'
    duplicate = canonical.replace(marker, marker + b'"frame_sha256":"' + b"0" * 64 + b'",', 1)
    assert duplicate != canonical

    with pytest.raises(FSRError, match="duplicate JSON key"):
        FSRReader(BytesIO(_rebuild(original, index_bytes=duplicate)))


def test_streamed_index_rejects_trailing_bytes() -> None:
    original = build_sample()
    _, _, _, canonical = _container_metadata(original)

    with pytest.raises(FSRError, match="trailing bytes"):
        FSRReader(BytesIO(_rebuild(original, index_bytes=canonical + b"x")))


def test_streamed_index_enforces_nodes_per_entry_and_utf8_chunk_boundaries() -> None:
    candidate = _mutate_index(lambda index: index["frames"][0].__setitem__("unicode_雪", [None] * 80))

    with pytest.raises(FSRLimitError, match="JSON nodes"):
        FSRReader(BytesIO(candidate), limits=FSRLimits(max_json_nodes=50, io_chunk_bytes=1))


def test_streamed_entry_depth_includes_the_index_object_and_array_envelope() -> None:
    original = build_sample()
    _, _, index, _ = _container_metadata(original)
    nested: object = None
    for _ in range(62):
        nested = [nested]
    index["frames"][0]["nested"] = nested
    canonical = json.dumps(index, ensure_ascii=False, allow_nan=False, sort_keys=True, separators=(",", ":")).encode()

    with pytest.raises(FSRLimitError, match="JSON depth"):
        FSRReader(BytesIO(_rebuild(original, index_bytes=canonical)))


def test_noncanonical_footer_is_rejected_with_matching_trailer_digest() -> None:
    original = build_sample()
    candidate = _rebuild(
        original,
        footer_encoder=lambda value: json.dumps(value, sort_keys=False, indent=2).encode(),
    )

    with pytest.raises(FSRError, match="not in canonical byte form"):
        FSRReader(BytesIO(candidate))


@pytest.mark.parametrize(
    ("transform", "message"),
    [
        (lambda index: index["frames"][1].__setitem__("ordinal", 0), "ordinals"),
        (
            lambda index: index["frames"][1].__setitem__("offset", index["frames"][0]["offset"]),
            "overlap",
        ),
        (lambda index: index["frames"][0].__setitem__("offset", 1 << 62), "expected"),
        (lambda index: index["frames"][0].__setitem__("payload_length", (1 << 64) - 1), "payload length"),
        (lambda index: index["frames"][0].__setitem__("frame_sha256", "0" * 64), "frame_sha256"),
        (lambda index: index["streams"][0].__setitem__("sha256", "0" * 64), "stream inventory"),
    ],
)
def test_adversarial_index_inventory_fails_closed(
    transform: Callable[[dict[str, Any]], None],
    message: str,
) -> None:
    candidate = _mutate_index(transform)

    with pytest.raises(FSRError, match=message):
        FSRReader(BytesIO(candidate))


def test_duplicate_stream_inventory_is_rejected() -> None:
    def duplicate(index: dict[str, Any]) -> None:
        index["streams"].append(dict(index["streams"][0]))

    with pytest.raises(FSRIntegrityError, match="missing, duplicated"):
        FSRReader(BytesIO(_mutate_index(duplicate)))


@pytest.mark.parametrize(
    ("field", "replacement"),
    [
        ("record_sequence", True),
        ("source_sequence", True),
        ("generation", False),
        ("tick", False),
        ("sim_time_s", 0),
    ],
)
def test_index_projection_rejects_bool_and_int_type_confusion(field: str, replacement: object) -> None:
    def confuse(index: dict[str, Any]) -> None:
        record = next(item for item in index["frames"] if item["kind"] == "record")
        record[field] = replacement

    with pytest.raises(FSRError, match=field):
        FSRReader(BytesIO(_mutate_index(confuse)))


def test_stream_inventory_rejects_bool_integer_type_confusion() -> None:
    def confuse(index: dict[str, Any]) -> None:
        control = next(item for item in index["streams"] if item["stream_id"] == "control.applied")
        assert control["gap_count"] == 0
        control["gap_count"] = False

    with pytest.raises(FSRError, match="gap_count"):
        FSRReader(BytesIO(_mutate_index(confuse)))


def test_huge_data_frame_length_fails_before_payload_read() -> None:
    original = build_sample()
    reader = read_sample(original)
    record = reader.records()[0]
    prefix = bytearray(original[: _container_metadata(original)[0]])
    magic, kind, flags, reserved, metadata_length, _ = FRAME_STRUCT.unpack(
        prefix[record.offset : record.offset + FRAME_STRUCT.size]
    )
    prefix[record.offset : record.offset + FRAME_STRUCT.size] = FRAME_STRUCT.pack(
        magic,
        kind,
        flags,
        reserved,
        metadata_length,
        (1 << 64) - 1,
    )
    candidate = _rebuild(original, data_prefix=bytes(prefix))

    with pytest.raises(FSRError, match="lengths disagree"):
        FSRReader(BytesIO(candidate))


def test_writer_rejects_duplicate_definitions() -> None:
    writer = FSRWriter(BytesIO())
    writer.write_manifest({"run_id": "x"})
    writer.define_schema("sample/1", {"type": "object"})
    with pytest.raises(FSRStateError, match="duplicate schema"):
        writer.define_schema("sample/1", {"type": "object"})
    writer.define_stream("samples", "sample/1", required=True)
    with pytest.raises(FSRStateError, match="duplicate stream"):
        writer.define_stream("samples", "sample/1", required=True)
    with pytest.raises(FSRStateError, match="already contains"):
        writer.write_manifest({"run_id": "y"})


@pytest.mark.parametrize(
    "gap",
    [
        GapRecord("samples", "drop_oldest", 2, 2, 1, 1, 0, 0, 0, 1, 1),
        GapRecord("samples", "drop_oldest", 1, 2, 1, 1, 0, 0, 1, 2, 1),
        GapRecord("samples", "drop_oldest", 1, 1, 2, 2, 0, 0, 0, 1, 1),
    ],
)
def test_writer_rejects_invalid_gap_ranges(gap: GapRecord) -> None:
    writer = FSRWriter(BytesIO())
    writer.write_manifest({"run_id": "x"})
    writer.define_schema("sample/1", {"type": "object"})
    writer.define_stream("samples", "sample/1", required=False)

    with pytest.raises(FSRError):
        writer.write_gap(gap)


def test_writer_rejects_generation_rollback() -> None:
    writer = FSRWriter(BytesIO())
    writer.write_manifest({"run_id": "x"})
    writer.define_schema("sample/1", {"type": "object"})
    writer.define_stream("samples", "sample/1", required=True)
    writer.write_record(
        "samples",
        record_sequence=1,
        source_sequence=1,
        generation=2,
        tick=0,
        sim_time_s=0.0,
    )

    with pytest.raises(FSRIntegrityError, match="backwards"):
        writer.write_record(
            "samples",
            record_sequence=2,
            source_sequence=2,
            generation=1,
            tick=1,
            sim_time_s=0.1,
        )


def test_writer_rejects_a_gap_on_a_required_stream() -> None:
    writer = FSRWriter(BytesIO())
    writer.write_manifest({"run_id": "x"})
    writer.define_schema("sample/1", {"type": "object"})
    writer.define_stream("samples", "sample/1", required=True)

    with pytest.raises(FSRIntegrityError, match="required stream"):
        writer.write_gap(GapRecord("samples", "drop_oldest", 1, 1, 1, 1, 0, 0, 0, 1, 1))


def _optional_stream_writer() -> FSRWriter:
    writer = FSRWriter(BytesIO())
    writer.write_manifest({"run_id": "clock"})
    writer.define_schema("sample/1", {"type": "object"})
    writer.define_stream("samples", "sample/1", required=False)
    return writer


@pytest.mark.parametrize(
    ("tick", "sim_time_s", "message"),
    [(4, 0.6, "ticks move backwards"), (6, 0.4, "simulation time moves backwards")],
)
def test_writer_cannot_finalize_a_per_stream_clock_rollback(
    tick: int,
    sim_time_s: float,
    message: str,
) -> None:
    writer = _optional_stream_writer()
    writer.write_record(
        "samples",
        record_sequence=1,
        source_sequence=1,
        generation=0,
        tick=5,
        sim_time_s=0.5,
    )

    with pytest.raises(FSRIntegrityError, match=message):
        writer.write_record(
            "samples",
            record_sequence=2,
            source_sequence=2,
            generation=0,
            tick=tick,
            sim_time_s=sim_time_s,
        )


def test_gap_ticks_cannot_precede_the_previous_record() -> None:
    writer = _optional_stream_writer()
    writer.write_record(
        "samples",
        record_sequence=1,
        source_sequence=1,
        generation=0,
        tick=5,
        sim_time_s=0.5,
    )

    with pytest.raises(FSRIntegrityError, match="gap ticks move backwards"):
        writer.write_gap(GapRecord("samples", "drop_oldest", 2, 2, 2, 2, 0, 4, 4, 1, 1))


def test_next_record_tick_cannot_fall_inside_the_preceding_gap() -> None:
    writer = _optional_stream_writer()
    writer.write_gap(GapRecord("samples", "drop_oldest", 1, 2, 1, 2, 0, 4, 5, 2, 2))

    with pytest.raises(FSRIntegrityError, match="ticks move backwards"):
        writer.write_record(
            "samples",
            record_sequence=3,
            source_sequence=3,
            generation=0,
            tick=4,
            sim_time_s=0.5,
        )


def test_payload_limit_is_checked_before_admission() -> None:
    limits = FSRLimits(max_payload_bytes=3)
    writer = FSRWriter(BytesIO(), limits=limits)
    writer.write_manifest({"run_id": "x"})
    writer.define_schema("sample/1", {"type": "object"})
    writer.define_stream("samples", "sample/1", required=True)

    with pytest.raises(FSRLimitError, match="payload is 4 bytes"):
        writer.write_record(
            "samples",
            record_sequence=1,
            source_sequence=1,
            generation=0,
            tick=0,
            sim_time_s=0.0,
            payload=b"four",
        )


class _PartialWritePort(BytesIO):
    def write(self, data: bytes | bytearray | memoryview) -> int:
        return super().write(bytes(memoryview(data)[:3]))


class _PartialReadPort(BytesIO):
    def read(self, size: int = -1) -> bytes:
        if size < 0:
            size = 3
        return super().read(min(size, 3))


class _FailingWritePort(BytesIO):
    def __init__(self, fail_at: int) -> None:
        super().__init__()
        self._fail_at = fail_at

    def write(self, data: bytes | bytearray | memoryview) -> int:
        if self.tell() >= self._fail_at:
            raise OSError("injected write failure")
        allowed = min(len(memoryview(data)), self._fail_at - self.tell())
        return super().write(bytes(memoryview(data)[:allowed]))


def test_generic_ports_may_make_partial_io_progress() -> None:
    port = _PartialWritePort()
    writer = FSRWriter(port)
    writer.write_manifest({"run_id": "partial"})
    writer.finalize(completion={"status": "succeeded"}, last_record_sequence=0)

    reader = FSRReader(_PartialReadPort(port.getvalue()))
    assert reader.manifest == {"run_id": "partial"}


def test_partial_binary_failure_is_latched_and_cannot_be_retried() -> None:
    port = _FailingWritePort(fail_at=40)
    writer = FSRWriter(port)

    with pytest.raises(OSError, match="injected"):
        writer.write_manifest({"run_id": "will-fail"})
    assert writer.failed is True
    with pytest.raises(FSRStateError, match="writer is failed"):
        writer.write_manifest({"run_id": "retry"})
