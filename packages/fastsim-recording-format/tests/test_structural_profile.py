from __future__ import annotations

import json
from io import BytesIO

import pytest
from _fixtures import build_sample

from fastsim_recording_format import FSRFormatError, FSRIntegrityError, FSRReader
from fastsim_recording_format._binary import FRAME_STRUCT, TRAILER_STRUCT


def _index(data: bytes) -> tuple[int, dict[str, object]]:
    _, footer_offset, footer_size, _, _ = TRAILER_STRUCT.unpack(data[-TRAILER_STRUCT.size :])
    footer_frame = data[footer_offset : footer_offset + footer_size]
    footer = json.loads(footer_frame[FRAME_STRUCT.size :])
    index_offset = int(footer["index_offset"])
    index_size = int(footer["index_size_bytes"])
    index_frame = data[index_offset : index_offset + index_size]
    return index_offset, json.loads(index_frame[FRAME_STRUCT.size :])


def test_structural_inventory_contains_no_placeholder_hashes() -> None:
    data = build_sample(integrity="structural")
    _, index = _index(data)

    assert index["integrity_profile"] == "structural-validation"
    assert all("frame_sha256" not in entry for entry in index["frames"])
    assert all("metadata_sha256" not in entry for entry in index["frames"])
    assert all("payload_sha256" not in entry for entry in index["frames"])
    assert all("sha256" not in entry for entry in index["streams"])


def test_structural_reader_rejects_frame_length_disagreement_without_payload_scan() -> None:
    data = bytearray(build_sample(integrity="structural"))
    record = FSRReader(BytesIO(data)).records()[0]
    prefix = bytes(data[record.offset : record.offset + FRAME_STRUCT.size])
    magic, kind, flags, reserved, metadata_length, payload_length = FRAME_STRUCT.unpack(prefix)
    data[record.offset : record.offset + FRAME_STRUCT.size] = FRAME_STRUCT.pack(
        magic,
        kind,
        flags,
        reserved,
        metadata_length,
        payload_length + 1,
    )

    with pytest.raises(FSRIntegrityError, match="lengths disagree"):
        FSRReader(BytesIO(data))


def test_structural_reader_rejects_noncanonical_primary_metadata() -> None:
    data = bytearray(build_sample(integrity="structural"))
    record = FSRReader(BytesIO(data)).records()[0]
    start = record.offset + FRAME_STRUCT.size
    end = start + record.metadata_length
    canonical = json.loads(data[start:end])
    noncanonical = json.dumps(
        dict(reversed(tuple(canonical.items()))),
        ensure_ascii=False,
        allow_nan=False,
        separators=(",", ":"),
    ).encode()
    assert len(noncanonical) == record.metadata_length
    assert noncanonical != data[start:end]
    data[start:end] = noncanonical

    with pytest.raises(FSRFormatError, match="canonical"):
        FSRReader(BytesIO(data))


def test_structural_reader_rejects_index_projection_disagreement() -> None:
    data = bytearray(build_sample(integrity="structural"))
    record = FSRReader(BytesIO(data)).records()[0]
    start = record.offset + FRAME_STRUCT.size
    end = start + record.metadata_length
    assert b'"tick":0' in data[start:end]
    data[start:end] = data[start:end].replace(b'"tick":0', b'"tick":1', 1)

    with pytest.raises(FSRIntegrityError, match="disagrees"):
        FSRReader(BytesIO(data))


def test_structural_payload_bytes_are_not_claimed_as_tamper_evident() -> None:
    data = bytearray(build_sample(integrity="structural"))
    clean = FSRReader(BytesIO(data))
    record = clean.records()[0]
    payload_offset = record.offset + FRAME_STRUCT.size + record.metadata_length
    data[payload_offset] ^= 1

    reader = FSRReader(BytesIO(data))

    assert reader.read_payload(reader.records()[0]) != b"joint-0"


def test_structural_reader_still_authenticates_its_canonical_index() -> None:
    data = bytearray(build_sample(integrity="structural"))
    index_offset, _ = _index(data)
    data[index_offset + FRAME_STRUCT.size + 1] ^= 1

    with pytest.raises(FSRIntegrityError, match="index SHA-256"):
        FSRReader(BytesIO(data))
