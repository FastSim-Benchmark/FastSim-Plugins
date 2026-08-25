from __future__ import annotations

import hashlib
from io import BytesIO

import pytest
from _fixtures import build_sample, read_sample

from fastsim_recording_format import FSRError, FSRIntegrityError, FSRLimitError, FSRReader
from fastsim_recording_format._binary import (
    HEADER_STRUCT,
    TRAILER_MAGIC,
    TRAILER_RESERVED,
    TRAILER_STRUCT,
)


@pytest.mark.parametrize(
    "remaining",
    [
        0,
        1,
        HEADER_STRUCT.size - 1,
        HEADER_STRUCT.size,
        100,
        TRAILER_STRUCT.size - 1,
    ],
)
def test_truncated_inputs_fail_closed(remaining: int) -> None:
    data = build_sample()
    candidate = data[:remaining] if remaining < TRAILER_STRUCT.size else data[:-remaining]

    with pytest.raises(FSRError):
        FSRReader(BytesIO(candidate))


def test_every_tail_truncation_fails_closed() -> None:
    data = build_sample()

    for removed in range(1, TRAILER_STRUCT.size + 32):
        with pytest.raises(FSRError):
            FSRReader(BytesIO(data[:-removed]))


@pytest.mark.parametrize("location", [0, HEADER_STRUCT.size, -1, -TRAILER_STRUCT.size])
def test_fixed_structure_corruption_fails_closed(location: int) -> None:
    candidate = bytearray(build_sample())
    candidate[location] ^= 0x01

    with pytest.raises(FSRError):
        FSRReader(BytesIO(candidate))


def test_payload_corruption_is_detected_before_records_are_exposed() -> None:
    data = bytearray(build_sample())
    clean_reader = read_sample(bytes(data))
    record = clean_reader.records()[0]
    payload_offset = record.offset + 20 + record.metadata_length
    data[payload_offset] ^= 0x80

    with pytest.raises(FSRIntegrityError, match="content SHA-256"):
        FSRReader(BytesIO(data))


def test_appended_bytes_are_not_ignored() -> None:
    with pytest.raises(FSRError):
        FSRReader(BytesIO(build_sample() + b"ignored-tail"))


def test_huge_footer_length_is_rejected_before_allocation() -> None:
    data = bytearray(build_sample())
    trailer_offset = len(data) - TRAILER_STRUCT.size
    _, footer_offset, _, footer_digest, _ = TRAILER_STRUCT.unpack(data[trailer_offset:])
    data[trailer_offset:] = TRAILER_STRUCT.pack(
        TRAILER_MAGIC,
        footer_offset,
        (1 << 64) - 1,
        footer_digest,
        TRAILER_RESERVED,
    )

    with pytest.raises(FSRLimitError, match="footer frame"):
        FSRReader(BytesIO(data))


def test_footer_digest_is_mandatory() -> None:
    data = bytearray(build_sample())
    trailer_offset = len(data) - TRAILER_STRUCT.size
    magic, footer_offset, footer_size, _, reserved = TRAILER_STRUCT.unpack(data[trailer_offset:])
    data[trailer_offset:] = TRAILER_STRUCT.pack(magic, footer_offset, footer_size, bytes(32), reserved)

    with pytest.raises(FSRIntegrityError, match="footer SHA-256"):
        FSRReader(BytesIO(data))


def test_post_validation_same_size_payload_mutation_is_detected_on_access() -> None:
    port = BytesIO(build_sample())
    reader = FSRReader(port)
    record = reader.records()[0]
    payload_offset = record.offset + 20 + record.metadata_length
    original = port.getvalue()
    mutated = bytearray(original)
    mutated[payload_offset] ^= 1
    port.seek(0)
    port.write(mutated)

    with pytest.raises(FSRIntegrityError, match="payload or frame changed"):
        reader.read_payload(record)


def test_post_validation_size_change_is_detected_on_access() -> None:
    port = BytesIO(build_sample())
    reader = FSRReader(port)
    record = reader.records()[0]
    port.seek(0, 2)
    port.write(b"x")

    with pytest.raises(FSRIntegrityError, match="size changed"):
        reader.read_payload(record)


def test_sha_inventory_is_lowercase_hex() -> None:
    reader = read_sample()

    assert len(bytes.fromhex(reader.footer.content_sha256)) == hashlib.sha256().digest_size
    assert reader.footer.content_sha256 == reader.footer.content_sha256.lower()
