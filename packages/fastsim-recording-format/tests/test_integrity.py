from __future__ import annotations

import hashlib
from io import BytesIO

import pytest
from _fixtures import build_sample, read_sample

from fastsim_recording_format import (
    FAST_INTEGRITY_PROFILE,
    STRONG_INTEGRITY_PROFILE,
    STRUCTURAL_INTEGRITY_PROFILE,
    FSRError,
    FSRIntegrityError,
    FSRLimitError,
    FSRReader,
    FSRWriter,
)
from fastsim_recording_format import writer as writer_module
from fastsim_recording_format._binary import (
    FAST_HEADER_MINOR,
    FRAME_STRUCT,
    HEADER_MAJOR,
    HEADER_MINOR,
    HEADER_STRUCT,
    LEGACY_HEADER_MINOR,
    TRAILER_MAGIC,
    TRAILER_RESERVED,
    TRAILER_STRUCT,
)


class _ReadTrackingPort(BytesIO):
    def __init__(self, data: bytes) -> None:
        super().__init__(data)
        self.ranges: list[tuple[int, int]] = []

    def read(self, size: int = -1, /) -> bytes:
        start = self.tell()
        value = super().read(size)
        self.ranges.append((start, start + len(value)))
        return value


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


@pytest.mark.parametrize("integrity", ["structural", "fast", "strong"])
def test_every_tail_truncation_fails_closed(integrity: str) -> None:
    data = build_sample(integrity=integrity)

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

    with pytest.raises(FSRIntegrityError, match="frame_sha256"):
        FSRReader(BytesIO(data))


def test_initial_validation_reads_each_indexed_payload_once_and_exposes_exact_file_digest() -> None:
    data = build_sample()
    reference = read_sample(data).records()[0]
    payload_start = reference.offset + FRAME_STRUCT.size + reference.metadata_length
    payload_end = payload_start + reference.payload_length
    port = _ReadTrackingPort(data)

    reader = FSRReader(port)

    payload_bytes_read = sum(max(0, min(end, payload_end) - max(start, payload_start)) for start, end in port.ranges)
    assert payload_bytes_read == reference.payload_length
    assert reader.file_sha256 == hashlib.sha256(data).hexdigest()


def test_structural_open_and_metadata_access_never_read_payload_bytes() -> None:
    data = build_sample(integrity="structural")
    reference = FSRReader(BytesIO(data)).records()[0]
    payload_start = reference.offset + FRAME_STRUCT.size + reference.metadata_length
    payload_end = payload_start + reference.payload_length
    port = _ReadTrackingPort(data)

    reader = FSRReader(port)
    reader.read_metadata(reader.records()[0])

    payload_bytes_read = sum(max(0, min(end, payload_end) - max(start, payload_start)) for start, end in port.ranges)
    assert payload_bytes_read == 0


def test_structural_payload_and_file_digest_are_independent_explicit_reads() -> None:
    data = build_sample(integrity="structural")
    reference = FSRReader(BytesIO(data)).records()[0]
    payload_start = reference.offset + FRAME_STRUCT.size + reference.metadata_length
    payload_end = payload_start + reference.payload_length
    port = _ReadTrackingPort(data)
    reader = FSRReader(port)

    assert reader.read_payload(reader.records()[0]) == b"joint-0"
    reads_after_payload = len(port.ranges)
    assert reader.file_sha256 == hashlib.sha256(data).hexdigest()
    reads_after_digest = len(port.ranges)
    assert reader.file_sha256 == hashlib.sha256(data).hexdigest()

    payload_bytes_read = sum(max(0, min(end, payload_end) - max(start, payload_start)) for start, end in port.ranges)
    assert payload_bytes_read == reference.payload_length * 2
    assert reads_after_digest > reads_after_payload
    assert len(port.ranges) == reads_after_digest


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


def test_fast_profile_keeps_one_lowercase_frame_sha_and_exact_file_sha() -> None:
    data = build_sample()
    reader = read_sample(data)

    # Golden output produced by the released 0.2.2 writer for this fixture.
    assert hashlib.sha256(data).hexdigest() == "7758abe5185837ca339810d75a5c3f88c453b2ac8aa9035842478f6f279d0833"
    assert reader.footer.binary_version == (HEADER_MAJOR, FAST_HEADER_MINOR)
    assert reader.footer.integrity_profile == FAST_INTEGRITY_PROFILE
    assert reader.footer.content_sha256 is None
    assert reader.file_sha256 == hashlib.sha256(build_sample()).hexdigest()
    for record in reader.records(include_gaps=True):
        assert len(bytes.fromhex(record.frame_sha256)) == hashlib.sha256().digest_size
        assert record.frame_sha256 == record.frame_sha256.lower()
        assert record.metadata_sha256 is None
        assert record.payload_sha256 is None


@pytest.mark.parametrize(
    ("integrity", "expected_scans"),
    [("structural", 0), ("fast", 1), ("strong", 3)],
)
def test_writer_payload_sha_scan_budget(
    monkeypatch: pytest.MonkeyPatch,
    integrity: str,
    expected_scans: int,
) -> None:
    payload = bytes(1_234_567)
    payload_scans = 0
    real_sha256 = hashlib.sha256

    class _CountingDigest:
        def __init__(self, data: bytes | memoryview = b"") -> None:
            self._digest = real_sha256()
            if data:
                self.update(data)

        def update(self, data: bytes | memoryview) -> None:
            nonlocal payload_scans
            if memoryview(data).nbytes == len(payload):
                payload_scans += 1
            self._digest.update(data)

        def digest(self) -> bytes:
            return self._digest.digest()

        def hexdigest(self) -> str:
            return self._digest.hexdigest()

        def copy(self) -> object:
            return self._digest.copy()

    monkeypatch.setattr(writer_module.hashlib, "sha256", _CountingDigest)
    port = BytesIO()
    writer = FSRWriter(port, integrity=integrity)
    writer.write_manifest({"run_id": "payload-scan-budget"})
    writer.define_schema("bytes/1", {"type": "object"})
    writer.define_stream("data", "bytes/1", required=True)
    writer.write_record(
        "data",
        record_sequence=1,
        source_sequence=1,
        generation=0,
        tick=0,
        sim_time_s=0.0,
        payload=payload,
    )
    writer.finalize(completion={"status": "complete"}, last_record_sequence=1)

    assert payload_scans == expected_scans


def test_structural_is_default_and_does_not_publish_payload_digests() -> None:
    port = BytesIO()
    writer = FSRWriter(port)
    assert writer.integrity_profile == STRUCTURAL_INTEGRITY_PROFILE
    writer.write_manifest({"run_id": "structural-default"})
    writer.define_schema("bytes/1", {"type": "object"})
    writer.define_stream("data", "bytes/1", required=True)
    writer.write_record(
        "data",
        record_sequence=1,
        source_sequence=1,
        generation=0,
        tick=0,
        sim_time_s=0.0,
        payload=b"payload",
    )
    writer.finalize(completion={"status": "complete"}, last_record_sequence=1)

    reader = FSRReader(port)
    assert reader.footer.binary_version == (HEADER_MAJOR, HEADER_MINOR)
    assert reader.footer.integrity_profile == STRUCTURAL_INTEGRITY_PROFILE
    record = reader.records()[0]
    assert record.frame_sha256 is None
    assert record.metadata_sha256 is None
    assert record.payload_sha256 is None


def test_legacy_strong_profile_remains_readable_with_full_sha_inventory() -> None:
    data = build_sample(integrity="strong")
    reader = read_sample(data)

    # Golden output produced by the released 0.1.2 writer for this fixture.
    assert hashlib.sha256(data).hexdigest() == "e8b91b150b6be53c2a5b33b836940edd8c768c1e51c3f73eacca47919cebb7c8"
    assert reader.footer.binary_version == (HEADER_MAJOR, LEGACY_HEADER_MINOR)
    assert reader.footer.integrity_profile == STRONG_INTEGRITY_PROFILE
    assert reader.footer.content_sha256 is not None
    assert len(bytes.fromhex(reader.footer.content_sha256)) == hashlib.sha256().digest_size
    assert reader.footer.content_sha256 == reader.footer.content_sha256.lower()
    for record in reader.records(include_gaps=True):
        assert record.metadata_sha256 is not None
        assert record.payload_sha256 is not None
