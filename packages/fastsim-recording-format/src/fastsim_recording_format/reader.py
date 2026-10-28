"""Fail-closed reader and offline index for ``fastsim-recording/1``."""

from __future__ import annotations

import bisect
import copy
import hashlib
import io
import json
import re
from collections.abc import Callable, Iterator, Mapping
from dataclasses import dataclass, replace
from typing import Any, cast

from ._binary import (
    COMPRESSED_HEADER_MINOR,
    FAST_HEADER_MINOR,
    FRAME_NAMES,
    FRAME_STRUCT,
    HEADER_MAJOR,
    HEADER_MINOR,
    HEADER_STRUCT,
    LEGACY_HEADER_MINOR,
    TRAILER_MAGIC,
    TRAILER_RESERVED,
    TRAILER_STRUCT,
    FrameKind,
    checked_add,
    decode_frame_prefix,
    decode_record_payload,
    hash_range,
    port_size,
    read_exact,
    require_range,
    require_sha256,
    validate_header,
)
from ._canonical import decode_canonical_object
from ._validation import (
    require_bool,
    require_exact_keys,
    require_float,
    require_identifier,
    require_int,
    require_mapping,
    require_string,
)
from .errors import FSRFormatError, FSRIntegrityError, FSRLimitError, FSRStateError
from .model import (
    CANONICAL_PROFILE,
    FAST_INTEGRITY_PROFILE,
    FORMAT_SCHEMA,
    GAP_SCHEMA,
    STRONG_INTEGRITY_PROFILE,
    STRUCTURAL_INTEGRITY_PROFILE,
    AssetRef,
    BinaryReadPort,
    Footer,
    FSRLimits,
    GapRecord,
    RecordRef,
    SeekMode,
    StreamDefinition,
)
from .writer import (
    _ASSET_SCHEMA,
    _FOOTER_SCHEMA,
    _MANIFEST_SCHEMA,
    _RECORD_SCHEMA,
    _SCHEMA_SCHEMA,
    _STREAM_SCHEMA,
)

_INDEX_FRAME_KEYS_STRONG = {
    "frame_sha256",
    "generation",
    "kind",
    "metadata_length",
    "metadata_sha256",
    "offset",
    "ordinal",
    "payload_length",
    "payload_sha256",
    "record_sequence",
    "sim_time_s",
    "size_bytes",
    "source_sequence",
    "stream_id",
    "tick",
}
_INDEX_FRAME_KEYS_FAST = _INDEX_FRAME_KEYS_STRONG - {"metadata_sha256", "payload_sha256"}
_INDEX_FRAME_KEYS_STRUCTURAL = _INDEX_FRAME_KEYS_FAST - {"frame_sha256"}
_INDEX_STREAM_KEYS = {
    "first_record_sequence",
    "frame_count",
    "gap_count",
    "last_record_sequence",
    "record_count",
    "sha256",
    "stream_id",
    "total_payload_bytes",
}
_INDEX_STREAM_KEYS_STRUCTURAL = _INDEX_STREAM_KEYS - {"sha256"}
_FOOTER_KEYS_STRONG = {
    "canonical_profile",
    "command_replayable",
    "completion",
    "content_end_offset",
    "content_sha256",
    "data_record_count",
    "format",
    "frame_count",
    "gap_count",
    "index_offset",
    "index_sha256",
    "index_size_bytes",
    "primary_integrity",
    "schema",
    "schema_count",
    "semantic_cut",
    "stream_count",
}
_FOOTER_KEYS_FAST = (_FOOTER_KEYS_STRONG - {"content_sha256"}) | {"integrity_profile"}


@dataclass(slots=True)
class _ObservedStream:
    digest: Any | None
    frame_count: int = 0
    record_count: int = 0
    gap_count: int = 0
    total_payload_bytes: int = 0
    first_record_sequence: int | None = None
    last_record_sequence: int | None = None
    next_source_sequence: int = 1
    last_tick_key: tuple[int, int] | None = None
    last_time_key: tuple[int, float] | None = None


_JSON_DELIMITER = re.compile(rb'[{}\[\]"]')
_JSON_STRING_DELIMITER = re.compile(rb'[\\"]')


class _IndexCursor:
    """Bounded cursor over canonical index metadata that survives external seeks."""

    def __init__(self, port: BinaryReadPort, *, offset: int, size: int, limits: FSRLimits) -> None:
        self._port = port
        self._next_offset = offset
        self._remaining = size
        self._limits = limits
        self._entry_limits = (
            None if limits.max_json_depth <= 2 else replace(limits, max_json_depth=limits.max_json_depth - 2)
        )
        self._buffer = b""
        self._buffer_position = 0

    def expect(self, expected: bytes) -> None:
        for expected_byte in expected:
            actual = self.read_byte()
            if actual != expected_byte:
                raise FSRFormatError("index is not in canonical byte form")

    def peek_byte(self) -> int | None:
        if not self._ensure_buffer():
            return None
        return self._buffer[self._buffer_position]

    def read_byte(self) -> int:
        if not self._ensure_buffer():
            raise FSRFormatError("index metadata is truncated")
        value = self._buffer[self._buffer_position]
        self._buffer_position += 1
        return value

    def read_object(self, *, field: str) -> dict[str, Any]:
        first = self.read_byte()
        if first != ord("{"):
            raise FSRFormatError(f"{field} must be a canonical JSON object")
        data = bytearray((first,))
        depth = 1
        in_string = False
        escaped = False
        while depth:
            if not self._ensure_buffer():
                raise FSRFormatError("index metadata is truncated")
            start = self._buffer_position
            if escaped:
                end = start + 1
            else:
                pattern = _JSON_STRING_DELIMITER if in_string else _JSON_DELIMITER
                match = pattern.search(self._buffer, start)
                end = len(self._buffer) if match is None else match.end()
            if len(data) + end - start > self._limits.max_metadata_bytes:
                raise FSRLimitError(f"{field} exceeds the per-entry metadata limit")
            data.extend(self._buffer[start:end])
            self._buffer_position = end
            value = self._buffer[end - 1]
            if in_string:
                if escaped:
                    escaped = False
                elif value == ord("\\"):
                    escaped = True
                elif value == ord('"'):
                    in_string = False
                continue
            if value == ord('"'):
                in_string = True
            elif value in (ord("{"), ord("[")):
                depth += 1
            elif value in (ord("}"), ord("]")):
                depth -= 1
                if depth < 0:
                    raise FSRFormatError(f"{field} has an unmatched closing delimiter")
        if self._entry_limits is None:
            raise FSRLimitError(f"{field} exceeds JSON depth {self._limits.max_json_depth}")
        return decode_canonical_object(bytes(data), limits=self._entry_limits)

    def read_canonical_string(self, *, field: str, maximum_bytes: int = 1_024) -> str:
        first = self.read_byte()
        if first != ord('"'):
            raise FSRFormatError(f"{field} is not in canonical byte form")
        data = bytearray((first,))
        escaped = False
        while True:
            value = self.read_byte()
            data.append(value)
            if len(data) > maximum_bytes:
                raise FSRLimitError(f"{field} exceeds {maximum_bytes} bytes")
            if escaped:
                escaped = False
            elif value == ord("\\"):
                escaped = True
            elif value == ord('"'):
                break
        try:
            decoded = json.loads(bytes(data).decode("utf-8", errors="strict"))
        except (UnicodeError, ValueError) as exc:
            raise FSRFormatError(f"invalid JSON string in {field}") from exc
        if not isinstance(decoded, str):
            raise FSRFormatError(f"{field} must be a JSON string")
        try:
            canonical = json.dumps(decoded, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
        except (UnicodeError, ValueError) as exc:
            raise FSRFormatError(f"invalid JSON string in {field}") from exc
        if canonical != data:
            raise FSRFormatError(f"{field} is not in canonical byte form")
        return decoded

    def ensure_exhausted(self) -> None:
        if self.peek_byte() is not None:
            raise FSRFormatError("index contains trailing bytes")

    def _ensure_buffer(self) -> bool:
        if self._buffer_position < len(self._buffer):
            return True
        if self._remaining == 0:
            return False
        self._port.seek(self._next_offset, io.SEEK_SET)
        chunk = self._port.read(min(self._remaining, self._limits.io_chunk_bytes))
        if not isinstance(chunk, bytes) or not chunk:
            raise FSRFormatError("index metadata is truncated")
        if len(chunk) > self._remaining:
            raise FSRFormatError("binary port returned more index bytes than requested")
        self._buffer = chunk
        self._buffer_position = 0
        self._next_offset += len(chunk)
        self._remaining -= len(chunk)
        return True


def _iter_index_array(
    cursor: _IndexCursor,
    *,
    field: str,
    maximum: int,
) -> Iterator[dict[str, Any]]:
    if cursor.peek_byte() == ord("]"):
        cursor.read_byte()
        return
    position = 0
    while True:
        if position >= maximum:
            raise FSRLimitError(f"{field} contains more than {maximum} entries")
        yield cursor.read_object(field=f"{field}[{position}]")
        delimiter = cursor.read_byte()
        if delimiter == ord("]"):
            return
        if delimiter != ord(","):
            raise FSRFormatError(f"{field} is not a canonical JSON array")
        position += 1


def _expect_index_key(cursor: _IndexCursor, expected: str, seen: set[str], *, first: bool = False) -> None:
    cursor.expect(b"" if first else b",")
    actual = cursor.read_canonical_string(field="index key", maximum_bytes=256)
    if actual in seen:
        raise FSRFormatError(f"duplicate JSON key: {actual!r}")
    seen.add(actual)
    if actual != expected:
        raise FSRFormatError(f"index has invalid or non-canonical key {actual!r}; expected {expected!r}")
    cursor.expect(b":")


def _finish_index_object(cursor: _IndexCursor, seen: set[str]) -> None:
    if cursor.peek_byte() == ord("}"):
        cursor.read_byte()
        return
    if cursor.peek_byte() == ord(","):
        cursor.read_byte()
        extra = cursor.read_canonical_string(field="index key", maximum_bytes=256)
        if extra in seen:
            raise FSRFormatError(f"duplicate JSON key: {extra!r}")
        raise FSRFormatError(f"index has unexpected key {extra!r}")
    raise FSRFormatError("index object is not in canonical byte form")


class FSRReader:
    """Validate an entire FSR container before exposing indexed records.

    The reader never extracts entries and never interprets embedded strings as paths.
    The caller retains ownership of the port and must not mutate it while the reader is
    in use.
    """

    def __init__(self, port: BinaryReadPort, *, limits: FSRLimits | None = None, validation: str = "full") -> None:
        if validation not in {"full", "finalized"}:
            raise ValueError("validation must be full or finalized")
        self._validation_scope = validation
        self._port = port
        self._limits = FSRLimits.for_reading() if limits is None else limits
        self._reader_token = object()
        self._validated = False
        self._file_size = port_size(port)
        self._manifest: dict[str, Any] = {}
        self._schemas: dict[str, dict[str, Any]] = {}
        self._streams: dict[str, StreamDefinition] = {}
        self._assets: dict[str, AssetRef] = {}
        self._records: tuple[RecordRef, ...] = ()
        self._gaps: tuple[RecordRef, ...] = ()
        self._by_stream: dict[str, tuple[RecordRef, ...]] = {}
        self._footer: Footer | None = None
        self._file_sha256: str | None = None
        self._binary_version = (0, 0)
        self._integrity_profile = STRONG_INTEGRITY_PROFILE
        self._validate()
        self._validated = True

    @property
    def validation_scope(self) -> str:
        """Opening evidence scope; finalized does not independently scan all data."""
        return self._validation_scope

    @property
    def manifest(self) -> dict[str, Any]:
        self._ensure_validated()
        return copy.deepcopy(self._manifest)

    @property
    def schemas(self) -> dict[str, dict[str, Any]]:
        self._ensure_validated()
        return copy.deepcopy(self._schemas)

    @property
    def streams(self) -> dict[str, StreamDefinition]:
        self._ensure_validated()
        return copy.deepcopy(self._streams)

    @property
    def assets(self) -> dict[str, AssetRef]:
        """Return immutable embedded asset declarations keyed by stable asset ID."""

        self._ensure_validated()
        return copy.deepcopy(self._assets)

    def read_asset(self, asset_id: str) -> tuple[dict[str, Any], bytes]:
        """Read and revalidate one embedded asset payload on demand."""

        self._ensure_validated()
        asset_id = require_identifier(asset_id, field="asset_id")
        try:
            ref = self._assets[asset_id]
        except KeyError:
            raise KeyError(asset_id) from None
        if ref._reader_token is not self._reader_token:
            raise FSRStateError("asset reference belongs to a different reader")
        self._port.seek(ref.offset, io.SEEK_SET)
        prefix = read_exact(self._port, FRAME_STRUCT.size)
        header = decode_frame_prefix(
            prefix, allow_compression=self._binary_version == (HEADER_MAJOR, COMPRESSED_HEADER_MINOR)
        )
        if (
            header.kind is not FrameKind.ASSET
            or header.metadata_length != ref.metadata_length
            or header.payload_length != ref.payload_length
            or header.size_bytes != ref.size_bytes
        ):
            raise FSRIntegrityError("asset frame changed after validation")
        metadata_bytes = read_exact(self._port, header.metadata_length)
        metadata = decode_canonical_object(metadata_bytes, limits=self._limits)
        self._validate_primary_metadata(FrameKind.ASSET, metadata, header.payload_length)
        if metadata["asset_id"] != ref.asset_id:
            raise FSRIntegrityError("asset identity changed after validation")
        payload = read_exact(self._port, header.payload_length)
        if ref.frame_sha256 is not None:
            digest = hashlib.sha256(prefix)
            digest.update(metadata_bytes)
            digest.update(payload)
            if digest.hexdigest() != ref.frame_sha256:
                raise FSRIntegrityError("asset frame digest changed after validation")
        if ref.payload_sha256 is not None and hashlib.sha256(payload).hexdigest() != ref.payload_sha256:
            raise FSRIntegrityError("asset payload digest changed after validation")
        return metadata, payload

    @property
    def footer(self) -> Footer:
        self._ensure_validated()
        assert self._footer is not None
        return copy.deepcopy(self._footer)

    @property
    def file_size(self) -> int:
        self._ensure_validated()
        return self._file_size

    @property
    def file_sha256(self) -> str:
        """Lazily return SHA-256 of the exact file bytes.

        Structural recordings do not scan payloads during open. Accessing this
        property is therefore an explicit request for one full-file pass; the result
        is cached for subsequent calls.
        """

        self._ensure_validated()
        if self._file_sha256 is None:
            if port_size(self._port) != self._file_size:
                raise FSRIntegrityError("recording size changed after validation")
            original = self._port.tell()
            try:
                self._file_sha256 = hash_range(self._port, 0, self._file_size, limits=self._limits)
            finally:
                self._port.seek(original, io.SEEK_SET)
        return self._file_sha256

    @property
    def limits(self) -> FSRLimits:
        """Immutable safety limits used for this validated reader."""

        self._ensure_validated()
        return self._limits

    def records(self, stream_id: str | None = None, *, include_gaps: bool = False) -> tuple[RecordRef, ...]:
        self._ensure_validated()
        if stream_id is None:
            if not include_gaps:
                return self._records
            return tuple(sorted((*self._records, *self._gaps), key=lambda item: item.record_sequence))
        stream_id = require_identifier(stream_id, field="stream_id")
        if stream_id not in self._streams:
            raise KeyError(stream_id)
        records = self._by_stream.get(stream_id, ())
        if not include_gaps:
            return records
        gaps = tuple(item for item in self._gaps if item.stream_id == stream_id)
        return tuple(sorted((*records, *gaps), key=lambda item: item.record_sequence))

    def gaps(self, stream_id: str | None = None) -> tuple[RecordRef, ...]:
        self._ensure_validated()
        if stream_id is None:
            return self._gaps
        stream_id = require_identifier(stream_id, field="stream_id")
        if stream_id not in self._streams:
            raise KeyError(stream_id)
        return tuple(item for item in self._gaps if item.stream_id == stream_id)

    def read_metadata(self, record: RecordRef) -> dict[str, Any]:
        metadata, _ = self._read_ref(record, include_payload=False)
        return metadata

    def read_payload(self, record: RecordRef) -> bytes:
        _, payload = self._read_ref(record, include_payload=True)
        return payload

    def read_record(self, record: RecordRef) -> tuple[dict[str, Any], bytes]:
        return self._read_ref(record, include_payload=True)

    def read_gap(self, record: RecordRef) -> GapRecord:
        if record.kind != "gap":
            raise FSRStateError("record is not a gap")
        metadata = self.read_metadata(record)
        return GapRecord(
            stream_id=cast(str, metadata["stream_id"]),
            reason=cast(str, metadata["reason"]),
            first_record_sequence=cast(int, metadata["first_record_sequence"]),
            last_record_sequence=cast(int, metadata["last_record_sequence"]),
            first_source_sequence=cast(int, metadata["first_source_sequence"]),
            last_source_sequence=cast(int, metadata["last_source_sequence"]),
            generation=cast(int, metadata["generation"]),
            first_tick=cast(int, metadata["first_tick"]),
            last_tick=cast(int, metadata["last_tick"]),
            item_count=cast(int, metadata["item_count"]),
            byte_count=cast(int, metadata["byte_count"]),
        )

    def seek(
        self,
        stream_id: str,
        *,
        generation: int | None = None,
        tick: int | None = None,
        sim_time_s: float | None = None,
        mode: SeekMode = "at_or_after",
    ) -> RecordRef | None:
        """Find a data record without decoding payload bytes.

        ``tick`` and ``sim_time_s`` are mutually exclusive and require ``generation``
        because both clocks may reset at a generation barrier. Gaps are intentionally
        excluded; use :meth:`gaps` to inspect loss ranges.
        """

        self._ensure_validated()
        stream_id = require_identifier(stream_id, field="stream_id")
        if stream_id not in self._streams:
            raise KeyError(stream_id)
        if mode not in {"exact", "at_or_after", "at_or_before"}:
            raise ValueError("mode must be 'exact', 'at_or_after', or 'at_or_before'")
        if tick is not None and sim_time_s is not None:
            raise ValueError("tick and sim_time_s are mutually exclusive")
        if (tick is not None or sim_time_s is not None) and generation is None:
            raise ValueError("generation is required when seeking by tick or simulation time")
        if generation is not None:
            generation = require_int(generation, field="generation")
        records = self._by_stream.get(stream_id, ())
        if not records:
            return None
        if tick is not None:
            tick = require_int(tick, field="tick")
            target_low = (cast(int, generation), tick, -1)
            target_high = (cast(int, generation), tick, (1 << 64) - 1)
            return _select_bisected(
                records,
                target_low,
                target_high,
                mode,
                key=lambda item: (item.generation, item.tick, item.record_sequence),
            )
        if sim_time_s is not None:
            sim_time_s = require_float(sim_time_s, field="sim_time_s")
            time_low = (cast(int, generation), sim_time_s, -1)
            time_high = (cast(int, generation), sim_time_s, (1 << 64) - 1)
            return _select_bisected(
                records,
                time_low,
                time_high,
                mode,
                key=lambda item: (item.generation, cast(float, item.sim_time_s), item.record_sequence),
            )
        if generation is None:
            return records[0] if mode != "at_or_before" else records[-1]
        low = (generation, -1)
        high = (generation, (1 << 64) - 1)
        return _select_bisected(
            records,
            low,
            high,
            mode,
            key=lambda item: (item.generation, item.record_sequence),
        )

    def iter_records(
        self,
        stream_id: str,
        *,
        start_generation: int | None = None,
        start_tick: int | None = None,
        start_sim_time_s: float | None = None,
    ) -> Iterator[RecordRef]:
        first = self.seek(
            stream_id,
            generation=start_generation,
            tick=start_tick,
            sim_time_s=start_sim_time_s,
            mode="at_or_after",
        )
        if first is None:
            return
        records = self.records(stream_id)
        start = bisect.bisect_left(records, first.record_sequence, key=lambda item: item.record_sequence)
        yield from records[start:]

    def _validate(self) -> None:
        minimum = HEADER_STRUCT.size + FRAME_STRUCT.size * 2 + TRAILER_STRUCT.size
        if self._file_size < minimum:
            raise FSRFormatError("input is too small to contain a finalized FSR file")
        if self._file_size > self._limits.max_file_bytes:
            raise FSRLimitError(f"input is {self._file_size} bytes; limit is {self._limits.max_file_bytes}")
        self._port.seek(0, io.SEEK_SET)
        header = read_exact(self._port, HEADER_STRUCT.size)
        self._binary_version = validate_header(header)
        if self._binary_version == (HEADER_MAJOR, LEGACY_HEADER_MINOR):
            self._integrity_profile = STRONG_INTEGRITY_PROFILE
        elif self._binary_version == (HEADER_MAJOR, FAST_HEADER_MINOR):
            self._integrity_profile = FAST_INTEGRITY_PROFILE
        elif self._binary_version in {(HEADER_MAJOR, HEADER_MINOR), (HEADER_MAJOR, COMPRESSED_HEADER_MINOR)}:
            self._integrity_profile = STRUCTURAL_INTEGRITY_PROFILE
        else:  # validate_header is the single source of supported binary versions.
            raise FSRFormatError(f"unsupported FSR binary version {self._binary_version}")

        trailer_offset = self._file_size - TRAILER_STRUCT.size
        self._port.seek(trailer_offset, io.SEEK_SET)
        trailer = read_exact(self._port, TRAILER_STRUCT.size)
        magic, footer_offset, footer_size, footer_digest, reserved = TRAILER_STRUCT.unpack(trailer)
        if magic != TRAILER_MAGIC or reserved != TRAILER_RESERVED:
            raise FSRFormatError("invalid FSR trailer magic or reserved bytes")
        if footer_size > self._limits.max_footer_bytes:
            raise FSRLimitError(f"footer frame is {footer_size} bytes; limit is {self._limits.max_footer_bytes}")
        if footer_size < FRAME_STRUCT.size:
            raise FSRFormatError("footer frame is smaller than its prefix")
        require_range(
            footer_offset,
            footer_size,
            lower=HEADER_STRUCT.size,
            upper=trailer_offset,
            label="footer",
        )
        if checked_add(footer_offset, footer_size) != trailer_offset:
            raise FSRIntegrityError("footer does not end immediately before the fixed trailer")
        footer_frame, footer_metadata = self._read_metadata_frame(
            footer_offset,
            footer_size,
            expected_kind=FrameKind.FOOTER,
            metadata_limit=self._limits.max_footer_bytes,
        )
        if not hashlib.sha256(footer_frame).digest() == footer_digest:
            raise FSRIntegrityError("footer SHA-256 does not match the fixed trailer")
        footer_values = self._validate_footer(
            footer_metadata,
            footer_offset,
            integrity_profile=self._integrity_profile,
        )

        index_offset = footer_values["index_offset"]
        index_size = footer_values["index_size_bytes"]
        if self._validation_scope == "finalized":
            from ._indexed import load_finalized_index
            load_finalized_index(self, footer_values)
            return
        index_cursor = self._open_index_cursor(
            index_offset,
            index_size,
            expected_sha256=cast(str, footer_values["index_sha256"]),
        )

        semantic_last = cast(int, footer_values["semantic_cut"]["last_record_sequence"])
        file_digest = None if self._integrity_profile == STRUCTURAL_INTEGRITY_PROFILE else hashlib.sha256(header)
        refs, gaps, frame_count = self._validate_index_and_frames(
            index_cursor,
            index_offset,
            semantic_last=semantic_last,
            integrity_profile=self._integrity_profile,
            file_digest=file_digest,
        )
        if file_digest is not None:
            self._update_digest_range(file_digest, index_offset, index_size)
        if self._integrity_profile == STRONG_INTEGRITY_PROFILE and (
            file_digest is None or file_digest.hexdigest() != footer_values["content_sha256"]
        ):
            raise FSRIntegrityError("recording content SHA-256 does not match the footer")
        if file_digest is not None:
            file_digest.update(footer_frame)
            file_digest.update(trailer)
            self._file_sha256 = file_digest.hexdigest()
        self._validate_footer_counts(footer_values, frame_count, refs, gaps)
        by_stream: dict[str, list[RecordRef]] = {stream_id: [] for stream_id in self._streams}
        for record in refs:
            by_stream[record.stream_id].append(record)
        self._records = tuple(refs)
        self._gaps = tuple(gaps)
        self._by_stream = {key: tuple(value) for key, value in by_stream.items()}
        self._footer = Footer(
            format=FORMAT_SCHEMA,
            canonical_profile=CANONICAL_PROFILE,
            binary_version=self._binary_version,
            integrity_profile=cast(Any, self._integrity_profile),
            primary_integrity=cast(Any, footer_values["primary_integrity"]),
            command_replayable=footer_values["command_replayable"],
            completion=copy.deepcopy(footer_values["completion"]),
            last_record_sequence=footer_values["semantic_cut"]["last_record_sequence"],
            frame_count=footer_values["frame_count"],
            data_record_count=footer_values["data_record_count"],
            gap_count=footer_values["gap_count"],
            stream_count=footer_values["stream_count"],
            schema_count=footer_values["schema_count"],
            content_sha256=cast(str | None, footer_values.get("content_sha256")),
            index_sha256=footer_values["index_sha256"],
        )

    def _validate_footer(
        self, metadata: dict[str, Any], footer_offset: int, *, integrity_profile: str
    ) -> dict[str, Any]:
        return validate_footer(metadata, footer_offset, integrity_profile=integrity_profile, limits=self._limits)

    def _validate_index_and_frames(
        self,
        index: _IndexCursor,
        index_offset: int,
        *,
        semantic_last: int,
        integrity_profile: str,
        file_digest: Any | None,
    ) -> tuple[list[RecordRef], list[RecordRef], int]:
        seen_index_keys: set[str] = set()
        index.expect(b"{")
        _expect_index_key(index, "canonical_profile", seen_index_keys, first=True)
        index.expect(b'"fastsim-fsr-cjson/1"')
        _expect_index_key(index, "format", seen_index_keys)
        index.expect(b'"fastsim-recording/1"')
        _expect_index_key(index, "frames", seen_index_keys)
        index.expect(b"[")

        cursor = HEADER_STRUCT.size
        manifest_seen = False
        expected_record_sequence = 1
        current_generation: int | None = None
        observed_streams: dict[str, _ObservedStream] = {}
        records: list[RecordRef] = []
        gaps: list[RecordRef] = []
        frame_count = 0

        frame_entries = _iter_index_array(index, field="index.frames", maximum=self._limits.max_frames)
        for ordinal, raw_entry in enumerate(frame_entries):
            frame_count += 1
            entry = require_mapping(raw_entry, field=f"index.frames[{ordinal}]")
            digest_keys: tuple[str, ...]
            if integrity_profile == STRONG_INTEGRITY_PROFILE:
                expected_frame_keys = _INDEX_FRAME_KEYS_STRONG
            elif integrity_profile == FAST_INTEGRITY_PROFILE:
                expected_frame_keys = _INDEX_FRAME_KEYS_FAST
            else:
                expected_frame_keys = _INDEX_FRAME_KEYS_STRUCTURAL
            require_exact_keys(entry, expected_frame_keys, field=f"index.frames[{ordinal}]")
            if require_int(entry["ordinal"], field="index frame ordinal") != ordinal:
                raise FSRIntegrityError("index frame ordinals are not contiguous")
            kind_name = require_string(entry["kind"], field="index frame kind", max_length=16)
            try:
                kind = next(item for item, name in FRAME_NAMES.items() if name == kind_name)
            except StopIteration as exc:
                raise FSRFormatError(f"unsupported indexed frame kind: {kind_name!r}") from exc
            if kind in {FrameKind.INDEX, FrameKind.FOOTER}:
                raise FSRIntegrityError("index cannot inventory itself or the footer")
            self._validate_index_projection_types(entry, kind, ordinal)
            offset = require_int(entry["offset"], field="index frame offset")
            size_bytes = require_int(entry["size_bytes"], field="index frame size", minimum=FRAME_STRUCT.size)
            metadata_length = require_int(entry["metadata_length"], field="metadata_length")
            payload_length = require_int(entry["payload_length"], field="payload_length")
            if metadata_length > self._limits.max_metadata_bytes:
                raise FSRLimitError("indexed metadata length exceeds the configured limit")
            if payload_length > self._limits.max_payload_bytes:
                raise FSRLimitError("indexed payload length exceeds the configured limit")
            if size_bytes != checked_add(FRAME_STRUCT.size, metadata_length, payload_length):
                raise FSRIntegrityError("indexed frame size does not equal prefix + metadata + payload")
            if offset != cursor:
                relation = "overlap" if offset < cursor else "unindexed range"
                raise FSRIntegrityError(f"index contains a frame {relation} at offset {offset}; expected {cursor}")
            require_range(offset, size_bytes, lower=HEADER_STRUCT.size, upper=index_offset, label="data frame")
            if checked_add(offset, size_bytes) > index_offset:
                raise FSRIntegrityError("data frame overlaps the index")
            metadata, actual_digests = self._scan_inventory_frame(
                offset,
                size_bytes,
                expected_kind=kind,
                expected_metadata_length=metadata_length,
                expected_payload_length=payload_length,
                integrity_profile=integrity_profile,
                file_digest=file_digest,
            )
            if integrity_profile == STRONG_INTEGRITY_PROFILE:
                digest_keys = ("frame_sha256", "metadata_sha256", "payload_sha256")
            elif integrity_profile == FAST_INTEGRITY_PROFILE:
                digest_keys = ("frame_sha256",)
            else:
                digest_keys = ()
            for key in digest_keys:
                expected_digest = require_sha256(entry[key], field=f"index frame {key}")
                if actual_digests[key] != expected_digest:
                    raise FSRIntegrityError(f"{key} mismatch for frame ordinal {ordinal}")
            derived = self._validate_primary_metadata(kind, metadata, payload_length)
            for key in ("stream_id", "record_sequence", "source_sequence", "generation", "tick", "sim_time_s"):
                if entry[key] != derived[key]:
                    raise FSRIntegrityError(f"index field {key!r} disagrees with frame ordinal {ordinal}")

            if kind is FrameKind.MANIFEST:
                if manifest_seen:
                    raise FSRIntegrityError("recording contains duplicate Run manifests")
                manifest_seen = True
                self._manifest = copy.deepcopy(cast(dict[str, Any], metadata["manifest"]))
            elif kind is FrameKind.SCHEMA:
                schema_id = cast(str, metadata["schema_id"])
                if schema_id in self._schemas:
                    raise FSRIntegrityError(f"duplicate schema definition: {schema_id!r}")
                self._schemas[schema_id] = copy.deepcopy(cast(dict[str, Any], metadata["document"]))
                if len(self._schemas) > self._limits.max_schemas:
                    raise FSRLimitError("schema definition count exceeds the configured limit")
            elif kind is FrameKind.STREAM:
                stream_id = cast(str, metadata["stream_id"])
                if stream_id in self._streams:
                    raise FSRIntegrityError(f"duplicate stream definition: {stream_id!r}")
                schema_id = cast(str, metadata["record_schema_id"])
                if schema_id not in self._schemas:
                    raise FSRIntegrityError(f"stream {stream_id!r} references an undefined schema")
                self._streams[stream_id] = StreamDefinition(
                    stream_id=stream_id,
                    record_schema_id=schema_id,
                    required=cast(bool, metadata["required"]),
                    media_type=cast(str, metadata["media_type"]),
                    payload_codec=cast(str, metadata["payload_codec"]),
                    attributes=copy.deepcopy(cast(dict[str, Any], metadata["attributes"])),
                )
                stream_digest = None if integrity_profile == STRUCTURAL_INTEGRITY_PROFILE else hashlib.sha256()
                observed_streams[stream_id] = _ObservedStream(digest=stream_digest)
                if len(self._streams) > self._limits.max_streams:
                    raise FSRLimitError("stream definition count exceeds the configured limit")
            elif kind is FrameKind.ASSET:
                asset_id = cast(str, metadata["asset_id"])
                if asset_id in self._assets:
                    raise FSRIntegrityError(f"duplicate asset definition: {asset_id!r}")
                if len(self._assets) >= self._limits.max_assets:
                    raise FSRLimitError("asset definition count exceeds the configured limit")
                self._assets[asset_id] = AssetRef(
                    asset_id=asset_id,
                    media_type=cast(str, metadata["media_type"]),
                    payload_codec=cast(str, metadata["payload_codec"]),
                    attributes=copy.deepcopy(cast(dict[str, Any], metadata["attributes"])),
                    ordinal=ordinal,
                    offset=cast(int, entry["offset"]),
                    size_bytes=cast(int, entry["size_bytes"]),
                    metadata_length=metadata_length,
                    payload_length=payload_length,
                    frame_sha256=cast(str | None, entry.get("frame_sha256")),
                    metadata_sha256=cast(str | None, entry.get("metadata_sha256")),
                    payload_sha256=cast(str | None, entry.get("payload_sha256")),
                    _reader_token=self._reader_token,
                )
            elif kind in {FrameKind.RECORD, FrameKind.GAP}:
                stream_id = cast(str, metadata["stream_id"])
                if stream_id not in self._streams:
                    raise FSRIntegrityError(f"data references undefined stream: {stream_id!r}")
                if kind is FrameKind.GAP and self._streams[stream_id].required:
                    raise FSRIntegrityError(f"required stream {stream_id!r} cannot contain a committed gap")
                stream = observed_streams[stream_id]
                generation = cast(int, derived["generation"])
                if current_generation is not None and generation < current_generation:
                    raise FSRIntegrityError("record generations move backwards")
                current_generation = generation
                first_sequence = cast(int, derived["record_sequence"])
                if first_sequence != expected_record_sequence:
                    raise FSRIntegrityError(
                        f"ordered sequence starts at {first_sequence}; expected {expected_record_sequence}"
                    )
                first_source = cast(int, derived["source_sequence"])
                if first_source != stream.next_source_sequence:
                    raise FSRIntegrityError(
                        f"source sequence for {stream_id!r} starts at {first_source}; "
                        f"expected {stream.next_source_sequence}"
                    )
                if stream.digest is not None:
                    stream.digest.update(bytes.fromhex(actual_digests["frame_sha256"]))
                stream.frame_count += 1
                stream.total_payload_bytes += payload_length
                if stream.first_record_sequence is None:
                    stream.first_record_sequence = first_sequence
                if kind is FrameKind.RECORD:
                    stream.record_count += 1
                    stream.last_record_sequence = first_sequence
                    stream.next_source_sequence = first_source + 1
                    expected_record_sequence += 1
                    record_ref = self._make_ref(ordinal, kind, entry, metadata_length, payload_length)
                    self._validate_stream_clock(stream, record_ref)
                    records.append(record_ref)
                else:
                    last_sequence = cast(int, metadata["last_record_sequence"])
                    last_source = cast(int, metadata["last_source_sequence"])
                    self._validate_gap_clock(
                        stream,
                        stream_id,
                        generation,
                        cast(int, metadata["first_tick"]),
                        cast(int, metadata["last_tick"]),
                    )
                    stream.gap_count += 1
                    stream.last_record_sequence = last_sequence
                    stream.next_source_sequence = last_source + 1
                    expected_record_sequence = last_sequence + 1
                    gaps.append(self._make_ref(ordinal, kind, entry, metadata_length, payload_length))
            cursor = checked_add(cursor, size_bytes)

        if cursor != index_offset:
            raise FSRIntegrityError("indexed frames do not cover the complete data region")
        if not manifest_seen:
            raise FSRIntegrityError("recording does not contain a Run manifest")
        actual_last = expected_record_sequence - 1
        if semantic_last != actual_last:
            raise FSRIntegrityError(f"semantic cut is {semantic_last}, but ordered data ends at {actual_last}")
        if integrity_profile != STRONG_INTEGRITY_PROFILE:
            _expect_index_key(index, "integrity_profile", seen_index_keys)
            expected_profile = (
                b'"fast-frame-sha256"' if integrity_profile == FAST_INTEGRITY_PROFILE else b'"structural-validation"'
            )
            index.expect(expected_profile)
        _expect_index_key(index, "schema", seen_index_keys)
        index.expect(b'"fastsim-recording-index/1"')
        _expect_index_key(index, "streams", seen_index_keys)
        index.expect(b"[")
        stream_entries = _iter_index_array(index, field="index.streams", maximum=self._limits.max_streams)
        self._validate_stream_inventory(stream_entries, observed_streams)
        _finish_index_object(index, seen_index_keys)
        index.ensure_exhausted()
        return records, gaps, frame_count

    def _validate_primary_metadata(
        self,
        kind: FrameKind,
        metadata: dict[str, Any],
        payload_length: int,
    ) -> dict[str, Any]:
        derived: dict[str, Any] = {
            "stream_id": None,
            "record_sequence": None,
            "source_sequence": None,
            "generation": None,
            "tick": None,
            "sim_time_s": None,
        }
        if kind is FrameKind.MANIFEST:
            require_exact_keys(metadata, {"manifest", "schema"}, field="manifest frame")
            if metadata["schema"] != _MANIFEST_SCHEMA:
                raise FSRFormatError("unsupported manifest envelope schema")
            require_mapping(metadata["manifest"], field="manifest")
        elif kind is FrameKind.SCHEMA:
            require_exact_keys(metadata, {"document", "schema", "schema_id"}, field="schema frame")
            if metadata["schema"] != _SCHEMA_SCHEMA:
                raise FSRFormatError("unsupported schema-definition schema")
            require_identifier(metadata["schema_id"], field="schema_id")
            require_mapping(metadata["document"], field="schema document")
        elif kind is FrameKind.STREAM:
            require_exact_keys(
                metadata,
                {
                    "attributes",
                    "media_type",
                    "payload_codec",
                    "record_schema_id",
                    "required",
                    "schema",
                    "stream_id",
                },
                field="stream frame",
            )
            if metadata["schema"] != _STREAM_SCHEMA:
                raise FSRFormatError("unsupported stream-definition schema")
            require_identifier(metadata["stream_id"], field="stream_id")
            require_identifier(metadata["record_schema_id"], field="record_schema_id")
            require_bool(metadata["required"], field="required")
            require_string(metadata["media_type"], field="media_type", max_length=256)
            require_identifier(metadata["payload_codec"], field="payload_codec")
            require_mapping(metadata["attributes"], field="stream attributes")
        elif kind is FrameKind.ASSET:
            require_exact_keys(
                metadata,
                {"asset_id", "attributes", "media_type", "payload_codec", "schema"},
                field="asset frame",
            )
            if metadata["schema"] != _ASSET_SCHEMA:
                raise FSRFormatError("unsupported asset-envelope schema")
            require_identifier(metadata["asset_id"], field="asset_id")
            require_string(metadata["media_type"], field="media_type", max_length=256)
            require_identifier(metadata["payload_codec"], field="payload_codec")
            require_mapping(metadata["attributes"], field="asset attributes")
        elif kind is FrameKind.RECORD:
            require_exact_keys(
                metadata,
                {
                    "attributes",
                    "generation",
                    "record_schema_id",
                    "record_sequence",
                    "schema",
                    "sim_time_s",
                    "source_sequence",
                    "stream_id",
                    "tick",
                },
                field="record frame",
            )
            if metadata["schema"] != _RECORD_SCHEMA:
                raise FSRFormatError("unsupported record-envelope schema")
            stream_id = require_identifier(metadata["stream_id"], field="stream_id")
            schema_id = require_identifier(metadata["record_schema_id"], field="record_schema_id")
            if stream_id in self._streams and schema_id != self._streams[stream_id].record_schema_id:
                raise FSRIntegrityError("record schema does not match its stream definition")
            require_mapping(metadata["attributes"], field="record attributes")
            derived = {
                "stream_id": stream_id,
                "record_sequence": require_int(metadata["record_sequence"], field="record_sequence", minimum=1),
                "source_sequence": require_int(metadata["source_sequence"], field="source_sequence", minimum=1),
                "generation": require_int(metadata["generation"], field="generation"),
                "tick": require_int(metadata["tick"], field="tick"),
                "sim_time_s": require_float(metadata["sim_time_s"], field="sim_time_s"),
            }
        elif kind is FrameKind.GAP:
            require_exact_keys(
                metadata,
                {
                    "byte_count",
                    "first_record_sequence",
                    "first_source_sequence",
                    "first_tick",
                    "generation",
                    "item_count",
                    "last_record_sequence",
                    "last_source_sequence",
                    "last_tick",
                    "reason",
                    "schema",
                    "stream_id",
                },
                field="gap frame",
            )
            if metadata["schema"] != GAP_SCHEMA or payload_length != 0:
                raise FSRFormatError("gap frame has an invalid schema or non-empty payload")
            stream_id = require_identifier(metadata["stream_id"], field="stream_id")
            first = require_int(metadata["first_record_sequence"], field="first_record_sequence", minimum=1)
            last = require_int(metadata["last_record_sequence"], field="last_record_sequence", minimum=first)
            first_source = require_int(metadata["first_source_sequence"], field="first_source_sequence", minimum=1)
            last_source = require_int(
                metadata["last_source_sequence"], field="last_source_sequence", minimum=first_source
            )
            first_tick = require_int(metadata["first_tick"], field="first_tick")
            require_int(metadata["last_tick"], field="last_tick", minimum=first_tick)
            item_count = require_int(metadata["item_count"], field="item_count", minimum=1)
            if last - first + 1 != item_count or last_source - first_source + 1 != item_count:
                raise FSRIntegrityError("gap sequence ranges do not equal item_count")
            require_int(metadata["byte_count"], field="byte_count")
            require_identifier(metadata["reason"], field="reason")
            derived = {
                "stream_id": stream_id,
                "record_sequence": first,
                "source_sequence": first_source,
                "generation": require_int(metadata["generation"], field="generation"),
                "tick": first_tick,
                "sim_time_s": None,
            }
        else:
            raise FSRFormatError(f"unexpected primary frame kind: {kind.name}")
        if kind in {FrameKind.MANIFEST, FrameKind.SCHEMA, FrameKind.STREAM} and payload_length != 0:
            raise FSRFormatError(f"{kind.name.lower()} frame payload must be empty")
        return derived

    def _scan_inventory_frame(
        self,
        offset: int,
        size_bytes: int,
        *,
        expected_kind: FrameKind,
        expected_metadata_length: int,
        expected_payload_length: int,
        integrity_profile: str,
        file_digest: Any | None,
    ) -> tuple[dict[str, Any], dict[str, str]]:
        self._port.seek(offset, io.SEEK_SET)
        prefix = read_exact(self._port, FRAME_STRUCT.size)
        header = decode_frame_prefix(
            prefix, allow_compression=self._binary_version == (HEADER_MAJOR, COMPRESSED_HEADER_MINOR)
        )
        if header.kind is not expected_kind:
            raise FSRIntegrityError("frame kind disagrees with the index")
        if header.metadata_length != expected_metadata_length or header.payload_length != expected_payload_length:
            raise FSRIntegrityError("frame lengths disagree with the index")
        if header.size_bytes != size_bytes:
            raise FSRIntegrityError("frame size disagrees with the index")
        metadata_bytes = read_exact(self._port, header.metadata_length)
        metadata = decode_canonical_object(metadata_bytes, limits=self._limits)
        if file_digest is not None:
            file_digest.update(prefix)
            file_digest.update(metadata_bytes)
        if integrity_profile == STRUCTURAL_INTEGRITY_PROFILE:
            payload_end = checked_add(offset, header.size_bytes)
            position = self._port.seek(payload_end, io.SEEK_SET)
            if not isinstance(position, int):
                position = self._port.tell()
            if position != payload_end:
                raise FSRFormatError("binary port failed to seek over frame payload")
            return metadata, {}
        frame_digest = hashlib.sha256(prefix)
        frame_digest.update(metadata_bytes)
        payload_digest = hashlib.sha256() if integrity_profile == STRONG_INTEGRITY_PROFILE else None
        remaining = header.payload_length
        while remaining:
            chunk = self._port.read(min(remaining, self._limits.io_chunk_bytes))
            if not isinstance(chunk, bytes) or not chunk:
                raise FSRFormatError("truncated frame payload")
            if len(chunk) > remaining:
                raise FSRFormatError("binary port returned more bytes than requested")
            if payload_digest is not None:
                payload_digest.update(chunk)
            frame_digest.update(chunk)
            assert file_digest is not None
            file_digest.update(chunk)
            remaining -= len(chunk)
        digests = {"frame_sha256": frame_digest.hexdigest()}
        if payload_digest is not None:
            digests["metadata_sha256"] = hashlib.sha256(metadata_bytes).hexdigest()
            digests["payload_sha256"] = payload_digest.hexdigest()
        return metadata, digests

    def _validate_stream_inventory(
        self,
        raw_streams: Iterator[dict[str, Any]],
        observed: dict[str, _ObservedStream],
    ) -> None:
        expected_ids = sorted(self._streams)
        actual_count = 0
        for position, raw in enumerate(raw_streams):
            item = require_mapping(raw, field=f"index.streams[{position}]")
            expected_keys = (
                _INDEX_STREAM_KEYS_STRUCTURAL
                if self._integrity_profile == STRUCTURAL_INTEGRITY_PROFILE
                else _INDEX_STREAM_KEYS
            )
            require_exact_keys(item, expected_keys, field=f"index.streams[{position}]")
            stream_id = require_identifier(item["stream_id"], field="stream inventory id")
            actual_count += 1
            if position >= len(expected_ids) or stream_id != expected_ids[position]:
                raise FSRIntegrityError("stream inventory IDs are missing, duplicated, or not canonically ordered")
            if stream_id not in observed:
                raise FSRIntegrityError(f"stream inventory references undefined stream {stream_id!r}")
            state = observed[stream_id]
            frame_count = require_int(item["frame_count"], field="stream inventory frame_count")
            require_int(item["record_count"], field="stream inventory record_count")
            require_int(item["gap_count"], field="stream inventory gap_count")
            require_int(item["total_payload_bytes"], field="stream inventory total_payload_bytes")
            first_sequence = item["first_record_sequence"]
            last_sequence = item["last_record_sequence"]
            if frame_count == 0:
                if first_sequence is not None or last_sequence is not None:
                    raise FSRFormatError("empty stream inventory must use null sequence bounds")
            else:
                require_int(first_sequence, field="stream inventory first_record_sequence", minimum=1)
                require_int(last_sequence, field="stream inventory last_record_sequence", minimum=1)
            expected: dict[str, Any] = {
                "first_record_sequence": state.first_record_sequence,
                "frame_count": state.frame_count,
                "gap_count": state.gap_count,
                "last_record_sequence": state.last_record_sequence,
                "record_count": state.record_count,
                "stream_id": stream_id,
                "total_payload_bytes": state.total_payload_bytes,
            }
            if state.digest is not None:
                expected["sha256"] = state.digest.hexdigest()
                require_sha256(item["sha256"], field="stream inventory sha256")
            if dict(item) != expected:
                raise FSRIntegrityError(f"stream inventory mismatch for {stream_id!r}")
        if actual_count != len(expected_ids):
            raise FSRIntegrityError("stream inventory IDs are missing, duplicated, or not canonically ordered")

    def _validate_index_projection_types(
        self,
        entry: Mapping[str, Any],
        kind: FrameKind,
        ordinal: int,
    ) -> None:
        projected = ("stream_id", "record_sequence", "source_sequence", "generation", "tick", "sim_time_s")
        if kind in {FrameKind.MANIFEST, FrameKind.SCHEMA, FrameKind.STREAM, FrameKind.ASSET}:
            if any(entry[key] is not None for key in projected):
                raise FSRFormatError(f"definition frame ordinal {ordinal} has non-null data index fields")
            return
        require_identifier(entry["stream_id"], field=f"index.frames[{ordinal}].stream_id")
        require_int(entry["record_sequence"], field=f"index.frames[{ordinal}].record_sequence", minimum=1)
        require_int(entry["source_sequence"], field=f"index.frames[{ordinal}].source_sequence", minimum=1)
        require_int(entry["generation"], field=f"index.frames[{ordinal}].generation")
        require_int(entry["tick"], field=f"index.frames[{ordinal}].tick")
        if kind is FrameKind.GAP:
            if entry["sim_time_s"] is not None:
                raise FSRFormatError(f"gap frame ordinal {ordinal} must use null sim_time_s")
            return
        if type(entry["sim_time_s"]) is not float:
            raise FSRFormatError(f"index.frames[{ordinal}].sim_time_s must be a JSON floating-point number")
        require_float(entry["sim_time_s"], field=f"index.frames[{ordinal}].sim_time_s")

    def _validate_footer_counts(
        self,
        footer: dict[str, Any],
        frame_count: int,
        records: list[RecordRef],
        gaps: list[RecordRef],
    ) -> None:
        if footer["frame_count"] != frame_count:
            raise FSRIntegrityError("footer frame_count does not match the index")
        expected = {
            "data_record_count": len(records),
            "gap_count": len(gaps),
            "stream_count": len(self._streams),
            "schema_count": len(self._schemas),
        }
        for key, value in expected.items():
            if footer[key] != value:
                raise FSRIntegrityError(f"footer {key} does not match validated content")
        if gaps and footer["primary_integrity"] != "degraded":
            raise FSRIntegrityError("a recording containing gaps must declare degraded primary integrity")

    def _open_index_cursor(self, offset: int, size_bytes: int, *, expected_sha256: str) -> _IndexCursor:
        self._port.seek(offset, io.SEEK_SET)
        prefix = read_exact(self._port, FRAME_STRUCT.size)
        header = decode_frame_prefix(
            prefix, allow_compression=self._binary_version == (HEADER_MAJOR, COMPRESSED_HEADER_MINOR)
        )
        if header.kind is not FrameKind.INDEX:
            raise FSRFormatError("expected index frame")
        if header.payload_length != 0:
            raise FSRFormatError("index frame cannot contain a binary payload")
        if header.size_bytes != size_bytes:
            raise FSRIntegrityError("index frame size does not match its prefix")
        if header.metadata_length > self._limits.max_index_bytes - FRAME_STRUCT.size:
            raise FSRLimitError("index metadata exceeds its configured limit")
        digest = hashlib.sha256(prefix)
        self._update_digest_range(digest, offset + FRAME_STRUCT.size, header.metadata_length)
        if digest.hexdigest() != expected_sha256:
            raise FSRIntegrityError("index SHA-256 does not match the footer inventory")
        return _IndexCursor(
            self._port,
            offset=offset + FRAME_STRUCT.size,
            size=header.metadata_length,
            limits=self._limits,
        )

    def _update_digest_range(self, digest: Any, offset: int, size_bytes: int) -> None:
        self._port.seek(offset, io.SEEK_SET)
        remaining = size_bytes
        while remaining:
            chunk = self._port.read(min(remaining, self._limits.io_chunk_bytes))
            if not isinstance(chunk, bytes) or not chunk:
                raise FSRFormatError("binary range is truncated")
            if len(chunk) > remaining:
                raise FSRFormatError("binary port returned more bytes than requested")
            digest.update(chunk)
            remaining -= len(chunk)

    def _read_metadata_frame(
        self,
        offset: int,
        size_bytes: int,
        *,
        expected_kind: FrameKind,
        metadata_limit: int,
    ) -> tuple[bytes, dict[str, Any]]:
        self._port.seek(offset, io.SEEK_SET)
        frame = read_exact(self._port, size_bytes)
        if len(frame) < FRAME_STRUCT.size:
            raise FSRFormatError("metadata frame is truncated")
        header = decode_frame_prefix(frame[: FRAME_STRUCT.size])
        if header.kind is not expected_kind:
            raise FSRFormatError(f"expected {expected_kind.name.lower()} frame")
        if header.payload_length != 0:
            raise FSRFormatError(f"{expected_kind.name.lower()} frame cannot contain a binary payload")
        if header.metadata_length > metadata_limit:
            raise FSRLimitError(f"{expected_kind.name.lower()} metadata exceeds its configured limit")
        if header.size_bytes != size_bytes:
            raise FSRIntegrityError(f"{expected_kind.name.lower()} frame size does not match its prefix")
        metadata_bytes = frame[FRAME_STRUCT.size :]
        metadata = decode_canonical_object(metadata_bytes, limits=self._limits, limit=metadata_limit)
        return frame, metadata

    def _make_ref(
        self,
        ordinal: int,
        kind: FrameKind,
        entry: Mapping[str, Any],
        metadata_length: int,
        payload_length: int,
    ) -> RecordRef:
        return RecordRef(
            ordinal=ordinal,
            kind=cast(Any, kind.name.lower()),
            stream_id=cast(str, entry["stream_id"]),
            offset=cast(int, entry["offset"]),
            size_bytes=cast(int, entry["size_bytes"]),
            metadata_length=metadata_length,
            payload_length=payload_length,
            frame_sha256=cast(str | None, entry.get("frame_sha256")),
            metadata_sha256=cast(str | None, entry.get("metadata_sha256")),
            payload_sha256=cast(str | None, entry.get("payload_sha256")),
            record_sequence=cast(int, entry["record_sequence"]),
            source_sequence=cast(int, entry["source_sequence"]),
            generation=cast(int, entry["generation"]),
            tick=cast(int, entry["tick"]),
            sim_time_s=cast(float | None, entry["sim_time_s"]),
            _reader_token=self._reader_token,
        )

    def _validate_stream_clock(self, state: _ObservedStream, record: RecordRef) -> None:
        tick_key = (record.generation, record.tick)
        if state.last_tick_key is not None and tick_key < state.last_tick_key:
            raise FSRIntegrityError(f"ticks move backwards within stream {record.stream_id!r}")
        assert record.sim_time_s is not None
        time_key = (record.generation, record.sim_time_s)
        if state.last_time_key is not None and time_key < state.last_time_key:
            raise FSRIntegrityError(f"simulation time moves backwards within stream {record.stream_id!r}")
        state.last_tick_key = tick_key
        state.last_time_key = time_key

    @staticmethod
    def _validate_gap_clock(
        state: _ObservedStream,
        stream_id: str,
        generation: int,
        first_tick: int,
        last_tick: int,
    ) -> None:
        first_key = (generation, first_tick)
        last_key = (generation, last_tick)
        if state.last_tick_key is not None and first_key < state.last_tick_key:
            raise FSRIntegrityError(f"gap ticks move backwards within stream {stream_id!r}")
        if last_key < first_key:
            raise FSRIntegrityError(f"gap tick range is reversed within stream {stream_id!r}")
        state.last_tick_key = last_key

    def _read_ref(self, record: RecordRef, *, include_payload: bool) -> tuple[dict[str, Any], bytes]:
        self._ensure_validated()
        if not isinstance(record, RecordRef) or record._reader_token is not self._reader_token:
            raise FSRStateError("record reference belongs to a different FSRReader")
        if port_size(self._port) != self._file_size:
            raise FSRIntegrityError("recording size changed after validation")
        self._port.seek(record.offset, io.SEEK_SET)
        prefix = read_exact(self._port, FRAME_STRUCT.size)
        header = decode_frame_prefix(
            prefix, allow_compression=self._binary_version == (HEADER_MAJOR, COMPRESSED_HEADER_MINOR)
        )
        expected_kind = FrameKind.RECORD if record.kind == "record" else FrameKind.GAP
        if (
            header.kind is not expected_kind
            or header.metadata_length != record.metadata_length
            or header.payload_length != record.payload_length
            or header.size_bytes != record.size_bytes
        ):
            raise FSRIntegrityError("record frame changed after validation")
        metadata_bytes = read_exact(self._port, header.metadata_length)
        if record.metadata_sha256 is not None and hashlib.sha256(metadata_bytes).hexdigest() != record.metadata_sha256:
            raise FSRIntegrityError("record metadata changed after validation")
        if self._validation_scope == "finalized":
            # The admitted immutable input has a bounded indexed metadata length.
            # Avoid canonical serialization/tree walks on each selected read.
            try:
                metadata = json.loads(metadata_bytes)
            except (ValueError, UnicodeError, RecursionError) as exc:
                raise FSRFormatError("invalid indexed record metadata JSON") from exc
            if not isinstance(metadata, dict):
                raise FSRFormatError("indexed record metadata must be an object")
        else:
            metadata = decode_canonical_object(metadata_bytes, limits=self._limits)
        if self._integrity_profile == STRUCTURAL_INTEGRITY_PROFILE:
            derived = self._validate_primary_metadata(expected_kind, metadata, header.payload_length)
            expected_projection = {
                "stream_id": record.stream_id,
                "record_sequence": record.record_sequence,
                "source_sequence": record.source_sequence,
                "generation": record.generation,
                "tick": record.tick,
                "sim_time_s": record.sim_time_s,
            }
            if any(derived[key] != value for key, value in expected_projection.items()):
                raise FSRIntegrityError("record metadata changed after structural validation")
            if not include_payload:
                return metadata, b""
            return metadata, decode_record_payload(
                read_exact(self._port, header.payload_length), flags=header.flags, limits=self._limits
            )
        frame_digest = hashlib.sha256(prefix)
        frame_digest.update(metadata_bytes)
        payload_digest = hashlib.sha256() if record.payload_sha256 is not None else None
        payload_chunks: list[bytes] = []
        remaining = header.payload_length
        while remaining:
            chunk = self._port.read(min(remaining, self._limits.io_chunk_bytes))
            if not isinstance(chunk, bytes) or not chunk:
                raise FSRFormatError("record payload was truncated after validation")
            if len(chunk) > remaining:
                raise FSRFormatError("binary port returned more bytes than requested")
            frame_digest.update(chunk)
            if payload_digest is not None:
                payload_digest.update(chunk)
            if include_payload:
                payload_chunks.append(chunk)
            remaining -= len(chunk)
        if (
            payload_digest is not None and payload_digest.hexdigest() != record.payload_sha256
        ) or frame_digest.hexdigest() != record.frame_sha256:
            raise FSRIntegrityError("record payload or frame changed after validation")
        return metadata, b"".join(payload_chunks)

    def _ensure_validated(self) -> None:
        if not self._validated:
            raise FSRStateError("FSRReader has not completed validation")


def _select_bisected(
    records: tuple[RecordRef, ...],
    target_low: tuple[Any, ...],
    target_high: tuple[Any, ...],
    mode: SeekMode,
    *,
    key: Callable[[RecordRef], tuple[Any, ...]],
) -> RecordRef | None:
    if mode == "at_or_after":
        index = bisect.bisect_left(records, target_low, key=key)
        return records[index] if index < len(records) else None
    if mode == "at_or_before":
        index = bisect.bisect_right(records, target_high, key=key) - 1
        return records[index] if index >= 0 else None
    index = bisect.bisect_left(records, target_low, key=key)
    if index >= len(records) or key(records[index])[:-1] != target_low[:-1]:
        return None
    return records[index]


def validate_footer(
    metadata: dict[str, Any], footer_offset: int, *, integrity_profile: str, limits: FSRLimits
) -> dict[str, Any]:
    expected_keys = _FOOTER_KEYS_STRONG if integrity_profile == STRONG_INTEGRITY_PROFILE else _FOOTER_KEYS_FAST
    require_exact_keys(metadata, expected_keys, field="footer")
    if (
        metadata["schema"] != _FOOTER_SCHEMA
        or metadata["format"] != FORMAT_SCHEMA
        or metadata["canonical_profile"] != CANONICAL_PROFILE
    ):
        raise FSRFormatError("footer schema or recording format is unsupported")
    index_offset = require_int(metadata["index_offset"], field="footer.index_offset")
    index_size = require_int(metadata["index_size_bytes"], field="footer.index_size_bytes", minimum=1)
    if index_size > limits.max_index_bytes:
        raise FSRLimitError(f"index frame is {index_size} bytes; limit is {limits.max_index_bytes}")
    require_range(
        index_offset,
        index_size,
        lower=HEADER_STRUCT.size,
        upper=footer_offset,
        label="index",
    )
    if checked_add(index_offset, index_size) != footer_offset:
        raise FSRIntegrityError("index does not end immediately before the footer")
    content_end = require_int(metadata["content_end_offset"], field="footer.content_end_offset")
    if content_end != footer_offset:
        raise FSRIntegrityError("footer content_end_offset does not equal the footer offset")
    require_sha256(metadata["index_sha256"], field="footer.index_sha256")
    if integrity_profile == STRONG_INTEGRITY_PROFILE:
        require_sha256(metadata["content_sha256"], field="footer.content_sha256")
    elif metadata["integrity_profile"] != integrity_profile:
        raise FSRFormatError("footer integrity profile does not match the FSR binary version")
    completion = require_mapping(metadata["completion"], field="footer.completion")
    require_string(completion.get("status"), field="footer.completion.status", max_length=64)
    if metadata["primary_integrity"] not in {"complete", "degraded"}:
        raise FSRFormatError("footer.primary_integrity is unsupported")
    require_bool(metadata["command_replayable"], field="footer.command_replayable")
    for key in ("frame_count", "data_record_count", "gap_count", "stream_count", "schema_count"):
        require_int(metadata[key], field=f"footer.{key}")
    semantic_cut = require_mapping(metadata["semantic_cut"], field="footer.semantic_cut")
    require_exact_keys(semantic_cut, {"last_record_sequence"}, field="footer.semantic_cut")
    require_int(semantic_cut["last_record_sequence"], field="footer.semantic_cut.last_record_sequence")
    return metadata
