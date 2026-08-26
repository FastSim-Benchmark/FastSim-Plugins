"""Streaming append-only writer for the ``fastsim-recording/1`` container."""

from __future__ import annotations

import hashlib
import io
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

from ._binary import (
    FRAME_STRUCT,
    HEADER_BYTES,
    LEGACY_HEADER_BYTES,
    TRAILER_MAGIC,
    TRAILER_RESERVED,
    TRAILER_STRUCT,
    FrameKind,
    encode_frame_prefix,
    write_all,
)
from ._canonical import encode_canonical
from ._validation import (
    require_bool,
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
    BinaryWritePort,
    FSRLimits,
    GapRecord,
)

_STREAM_SCHEMA = "fastsim-stream-definition/1"
_SCHEMA_SCHEMA = "fastsim-schema-definition/1"
_MANIFEST_SCHEMA = "fastsim-run-manifest-envelope/1"
_RECORD_SCHEMA = "fastsim-record-envelope/1"
_INDEX_SCHEMA = "fastsim-recording-index/1"
_FOOTER_SCHEMA = "fastsim-recording-footer/1"


@dataclass(slots=True)
class _StreamState:
    definition: dict[str, Any]
    digest: Any
    frame_count: int = 0
    record_count: int = 0
    gap_count: int = 0
    total_payload_bytes: int = 0
    first_record_sequence: int | None = None
    last_record_sequence: int | None = None
    next_source_sequence: int = 1
    last_tick_key: tuple[int, int] | None = None
    last_time_key: tuple[int, float] | None = None


class FSRWriter:
    """Append canonical recording records to a caller-owned binary port.

    The port must be empty and seekable. The writer never closes it. Calls are expected
    from one writer thread; synchronization belongs to the Record plugin.
    """

    def __init__(
        self,
        port: BinaryWritePort,
        *,
        limits: FSRLimits | None = None,
        integrity: str = "fast",
    ) -> None:
        if integrity not in {"fast", "strong"}:
            raise ValueError("integrity must be 'fast' or 'strong'")
        self._port = port
        self._limits = limits or FSRLimits()
        self._integrity_profile = FAST_INTEGRITY_PROFILE if integrity == "fast" else STRONG_INTEGRITY_PROFILE
        self._finalized = False
        self._failed = False
        self._manifest: dict[str, Any] | None = None
        self._schemas: dict[str, dict[str, Any]] = {}
        self._streams: dict[str, _StreamState] = {}
        self._inventory: list[dict[str, Any]] = []
        self._next_record_sequence = 1
        self._current_generation: int | None = None
        self._record_count = 0
        self._gap_count = 0
        self._content_digest = hashlib.sha256() if integrity == "strong" else None

        try:
            original = port.tell()
            end = port.seek(0, io.SEEK_END)
            if not isinstance(end, int):
                end = port.tell()
            port.seek(original, io.SEEK_SET)
        except (AttributeError, OSError, ValueError) as exc:
            raise FSRFormatError("FSR output must be an empty, seekable binary port") from exc
        if original != 0 or end != 0:
            raise FSRStateError("FSRWriter requires an empty port positioned at offset 0")
        self._write_content(HEADER_BYTES if integrity == "fast" else LEGACY_HEADER_BYTES)

    @property
    def finalized(self) -> bool:
        return self._finalized

    @property
    def failed(self) -> bool:
        return self._failed

    @property
    def next_record_sequence(self) -> int:
        return self._next_record_sequence

    @property
    def integrity_profile(self) -> str:
        return self._integrity_profile

    def write_manifest(self, manifest: Mapping[str, Any]) -> None:
        self._ensure_open()
        if self._manifest is not None:
            raise FSRStateError("the recording already contains a Run manifest")
        manifest_value = dict(require_mapping(manifest, field="manifest"))
        metadata = {"manifest": manifest_value, "schema": _MANIFEST_SCHEMA}
        self._write_inventory_frame(FrameKind.MANIFEST, metadata, b"")
        self._manifest = manifest_value

    def define_schema(self, schema_id: str, document: Mapping[str, Any]) -> None:
        self._ensure_open()
        schema_id = require_identifier(schema_id, field="schema_id")
        if schema_id in self._schemas:
            raise FSRStateError(f"duplicate schema definition: {schema_id!r}")
        if len(self._schemas) >= self._limits.max_schemas:
            raise FSRLimitError(f"schema count exceeds {self._limits.max_schemas}")
        document_value = dict(require_mapping(document, field="document"))
        metadata = {
            "document": document_value,
            "schema": _SCHEMA_SCHEMA,
            "schema_id": schema_id,
        }
        self._write_inventory_frame(FrameKind.SCHEMA, metadata, b"")
        self._schemas[schema_id] = document_value

    def define_stream(
        self,
        stream_id: str,
        record_schema_id: str,
        *,
        required: bool,
        media_type: str = "application/octet-stream",
        payload_codec: str = "raw",
        attributes: Mapping[str, Any] | None = None,
    ) -> None:
        self._ensure_open()
        stream_id = require_identifier(stream_id, field="stream_id")
        record_schema_id = require_identifier(record_schema_id, field="record_schema_id")
        if stream_id in self._streams:
            raise FSRStateError(f"duplicate stream definition: {stream_id!r}")
        if len(self._streams) >= self._limits.max_streams:
            raise FSRLimitError(f"stream count exceeds {self._limits.max_streams}")
        if record_schema_id not in self._schemas:
            raise FSRStateError(f"stream references undefined schema: {record_schema_id!r}")
        required = require_bool(required, field="required")
        media_type = require_string(media_type, field="media_type", max_length=256)
        payload_codec = require_identifier(payload_codec, field="payload_codec")
        attributes_value = dict(require_mapping(attributes or {}, field="attributes"))
        metadata = {
            "attributes": attributes_value,
            "media_type": media_type,
            "payload_codec": payload_codec,
            "record_schema_id": record_schema_id,
            "required": required,
            "schema": _STREAM_SCHEMA,
            "stream_id": stream_id,
        }
        self._write_inventory_frame(FrameKind.STREAM, metadata, b"")
        self._streams[stream_id] = _StreamState(definition=metadata, digest=hashlib.sha256())

    def write_record(
        self,
        stream_id: str,
        *,
        record_sequence: int,
        source_sequence: int,
        generation: int,
        tick: int,
        sim_time_s: float,
        attributes: Mapping[str, Any] | None = None,
        payload: bytes | bytearray | memoryview = b"",
    ) -> None:
        self._ensure_open()
        stream_id, state = self._require_stream(stream_id)
        record_sequence = require_int(record_sequence, field="record_sequence", minimum=1)
        source_sequence = require_int(source_sequence, field="source_sequence", minimum=1)
        generation = require_int(generation, field="generation")
        tick = require_int(tick, field="tick")
        sim_time_s = require_float(sim_time_s, field="sim_time_s")
        if record_sequence != self._next_record_sequence:
            raise FSRIntegrityError(
                f"record_sequence {record_sequence} does not match next global sequence {self._next_record_sequence}"
            )
        if source_sequence != state.next_source_sequence:
            raise FSRIntegrityError(
                f"source_sequence {source_sequence} does not match next sequence {state.next_source_sequence} "
                f"for stream {stream_id!r}"
            )
        self._validate_generation(generation)
        self._validate_stream_record_clock(state, stream_id, generation, tick, sim_time_s)
        if not isinstance(payload, (bytes, bytearray, memoryview)):
            raise FSRFormatError("payload must be bytes-like")
        payload_view = _as_byte_view(payload)
        if payload_view.nbytes > self._limits.max_payload_bytes:
            raise FSRLimitError(f"payload is {payload_view.nbytes} bytes; limit is {self._limits.max_payload_bytes}")
        attributes_value = dict(require_mapping(attributes or {}, field="attributes"))
        metadata = {
            "attributes": attributes_value,
            "generation": generation,
            "record_schema_id": state.definition["record_schema_id"],
            "record_sequence": record_sequence,
            "schema": _RECORD_SCHEMA,
            "sim_time_s": sim_time_s,
            "source_sequence": source_sequence,
            "stream_id": stream_id,
            "tick": tick,
        }
        self._write_inventory_frame(FrameKind.RECORD, metadata, payload_view, stream_state=state)
        self._current_generation = generation
        state.last_tick_key = (generation, tick)
        state.last_time_key = (generation, sim_time_s)
        self._next_record_sequence += 1
        state.next_source_sequence += 1
        self._record_count += 1

    def write_gap(self, gap: GapRecord) -> None:
        self._ensure_open()
        if not isinstance(gap, GapRecord):
            raise FSRFormatError("gap must be a GapRecord")
        stream_id, state = self._require_stream(gap.stream_id)
        if bool(state.definition["required"]):
            raise FSRIntegrityError(f"required stream {stream_id!r} cannot contain a committed gap")
        reason = require_identifier(gap.reason, field="reason")
        first = require_int(gap.first_record_sequence, field="first_record_sequence", minimum=1)
        last = require_int(gap.last_record_sequence, field="last_record_sequence", minimum=first)
        first_source = require_int(gap.first_source_sequence, field="first_source_sequence", minimum=1)
        last_source = require_int(gap.last_source_sequence, field="last_source_sequence", minimum=first_source)
        generation = require_int(gap.generation, field="generation")
        first_tick = require_int(gap.first_tick, field="first_tick")
        last_tick = require_int(gap.last_tick, field="last_tick", minimum=first_tick)
        item_count = require_int(gap.item_count, field="item_count", minimum=1)
        byte_count = require_int(gap.byte_count, field="byte_count")
        if first != self._next_record_sequence:
            raise FSRIntegrityError(f"gap starts at record_sequence {first}; expected {self._next_record_sequence}")
        if last - first + 1 != item_count:
            raise FSRIntegrityError("gap item_count does not equal its global sequence range")
        if last_source - first_source + 1 != item_count:
            raise FSRIntegrityError("gap item_count does not equal its source sequence range")
        if first_source != state.next_source_sequence:
            raise FSRIntegrityError(
                f"gap source range starts at {first_source}; expected {state.next_source_sequence} "
                f"for stream {stream_id!r}"
            )
        self._validate_generation(generation)
        self._validate_stream_gap_clock(state, stream_id, generation, first_tick, last_tick)
        metadata = {
            "byte_count": byte_count,
            "first_record_sequence": first,
            "first_source_sequence": first_source,
            "first_tick": first_tick,
            "generation": generation,
            "item_count": item_count,
            "last_record_sequence": last,
            "last_source_sequence": last_source,
            "last_tick": last_tick,
            "reason": reason,
            "schema": GAP_SCHEMA,
            "stream_id": stream_id,
        }
        self._write_inventory_frame(FrameKind.GAP, metadata, b"", stream_state=state)
        self._current_generation = generation
        state.last_tick_key = (generation, last_tick)
        self._next_record_sequence = last + 1
        state.next_source_sequence = last_source + 1
        self._gap_count += 1

    def finalize(
        self,
        *,
        completion: Mapping[str, Any],
        last_record_sequence: int,
        primary_integrity: str = "complete",
        command_replayable: bool | None = None,
    ) -> None:
        self._ensure_open()
        if self._manifest is None:
            raise FSRStateError("a Run manifest must be written before finalization")
        completion_value = dict(require_mapping(completion, field="completion"))
        require_string(completion_value.get("status"), field="completion.status", max_length=64)
        last_record_sequence = require_int(last_record_sequence, field="last_record_sequence")
        actual_last = self._next_record_sequence - 1
        if last_record_sequence != actual_last:
            raise FSRIntegrityError(
                f"semantic cut is {last_record_sequence}, but ordered content ends at {actual_last}"
            )
        if primary_integrity not in {"complete", "degraded"}:
            raise FSRFormatError("primary_integrity must be 'complete' or 'degraded'")
        if self._gap_count and primary_integrity != "degraded":
            raise FSRIntegrityError("a recording containing gaps must declare degraded primary integrity")
        if command_replayable is None:
            command_replayable = primary_integrity == "complete"
        command_replayable = require_bool(command_replayable, field="command_replayable")

        index_metadata = self._build_index()
        index_bytes = encode_canonical(index_metadata, limits=self._limits, limit=self._limits.max_index_bytes)
        index_offset = self._tell()
        index_prefix = encode_frame_prefix(FrameKind.INDEX, len(index_bytes), 0)
        index_frame = index_prefix + index_bytes
        if len(index_frame) > self._limits.max_index_bytes:
            raise FSRLimitError(f"index frame exceeds {self._limits.max_index_bytes} bytes")
        index_sha256 = hashlib.sha256(index_frame).hexdigest()
        footer_metadata = {
            "canonical_profile": CANONICAL_PROFILE,
            "command_replayable": command_replayable,
            "completion": completion_value,
            "content_end_offset": index_offset + len(index_frame),
            "data_record_count": self._record_count,
            "format": FORMAT_SCHEMA,
            "frame_count": len(self._inventory),
            "gap_count": self._gap_count,
            "index_offset": index_offset,
            "index_sha256": index_sha256,
            "index_size_bytes": len(index_frame),
            "primary_integrity": primary_integrity,
            "schema": _FOOTER_SCHEMA,
            "schema_count": len(self._schemas),
            "semantic_cut": {"last_record_sequence": last_record_sequence},
            "stream_count": len(self._streams),
        }
        if self._content_digest is not None:
            prospective_content = self._content_digest.copy()
            prospective_content.update(index_frame)
            footer_metadata["content_sha256"] = prospective_content.hexdigest()
        else:
            footer_metadata["integrity_profile"] = self._integrity_profile
        footer_bytes = encode_canonical(
            footer_metadata,
            limits=self._limits,
            limit=self._limits.max_footer_bytes,
        )
        footer_offset = index_offset + len(index_frame)
        footer_prefix = encode_frame_prefix(FrameKind.FOOTER, len(footer_bytes), 0)
        footer_frame = footer_prefix + footer_bytes
        if len(footer_frame) > self._limits.max_footer_bytes:
            raise FSRLimitError(f"footer frame exceeds {self._limits.max_footer_bytes} bytes")
        footer_digest = hashlib.sha256(footer_frame).digest()
        trailer = TRAILER_STRUCT.pack(
            TRAILER_MAGIC,
            footer_offset,
            len(footer_frame),
            footer_digest,
            TRAILER_RESERVED,
        )
        self._ensure_capacity(len(index_frame) + len(footer_frame) + len(trailer))
        try:
            self._write_content(index_frame)
            write_all(self._port, footer_frame)
            write_all(self._port, trailer)
            if self._tell() != footer_offset + len(footer_frame) + len(trailer):
                raise OSError("binary port position does not match the finalized FSR size")
            self._port.flush()
        except Exception:
            self._failed = True
            raise
        self._finalized = True

    def _build_index(self) -> dict[str, Any]:
        streams: list[dict[str, Any]] = []
        for stream_id in sorted(self._streams):
            state = self._streams[stream_id]
            streams.append(
                {
                    "first_record_sequence": state.first_record_sequence,
                    "frame_count": state.frame_count,
                    "gap_count": state.gap_count,
                    "last_record_sequence": state.last_record_sequence,
                    "record_count": state.record_count,
                    "sha256": state.digest.hexdigest(),
                    "stream_id": stream_id,
                    "total_payload_bytes": state.total_payload_bytes,
                }
            )
        result = {
            "canonical_profile": CANONICAL_PROFILE,
            "format": FORMAT_SCHEMA,
            "frames": self._inventory,
            "schema": _INDEX_SCHEMA,
            "streams": streams,
        }
        if self._content_digest is None:
            result["integrity_profile"] = self._integrity_profile
        return result

    def _write_inventory_frame(
        self,
        kind: FrameKind,
        metadata: Mapping[str, Any],
        payload: bytes | bytearray | memoryview,
        *,
        stream_state: _StreamState | None = None,
    ) -> None:
        if len(self._inventory) >= self._limits.max_frames:
            raise FSRLimitError(f"frame count exceeds {self._limits.max_frames}")
        metadata_bytes = encode_canonical(metadata, limits=self._limits)
        payload_view = _as_byte_view(payload)
        if payload_view.nbytes > self._limits.max_payload_bytes:
            raise FSRLimitError(f"payload exceeds {self._limits.max_payload_bytes} bytes")
        prefix = encode_frame_prefix(kind, len(metadata_bytes), payload_view.nbytes)
        offset = self._tell()
        self._ensure_capacity(FRAME_STRUCT.size + len(metadata_bytes) + payload_view.nbytes)
        digest = hashlib.sha256()
        try:
            for part in (prefix, metadata_bytes, payload_view):
                digest.update(part)
                self._write_content(part)
        except Exception:
            self._failed = True
            raise
        frame_sha256 = digest.hexdigest()
        record_sequence: int | None = None
        source_sequence: int | None = None
        generation: int | None = None
        tick: int | None = None
        sim_time_s: float | None = None
        stream_id: str | None = None
        if kind is FrameKind.RECORD:
            stream_id = str(metadata["stream_id"])
            record_sequence = int(metadata["record_sequence"])
            source_sequence = int(metadata["source_sequence"])
            generation = int(metadata["generation"])
            tick = int(metadata["tick"])
            sim_time_s = float(metadata["sim_time_s"])
        elif kind is FrameKind.GAP:
            stream_id = str(metadata["stream_id"])
            record_sequence = int(metadata["first_record_sequence"])
            source_sequence = int(metadata["first_source_sequence"])
            generation = int(metadata["generation"])
            tick = int(metadata["first_tick"])
        entry = {
            "frame_sha256": frame_sha256,
            "generation": generation,
            "kind": kind.name.lower(),
            "metadata_length": len(metadata_bytes),
            "offset": offset,
            "ordinal": len(self._inventory),
            "payload_length": payload_view.nbytes,
            "record_sequence": record_sequence,
            "sim_time_s": sim_time_s,
            "size_bytes": FRAME_STRUCT.size + len(metadata_bytes) + payload_view.nbytes,
            "source_sequence": source_sequence,
            "stream_id": stream_id,
            "tick": tick,
        }
        if self._content_digest is not None:
            entry["metadata_sha256"] = hashlib.sha256(metadata_bytes).hexdigest()
            entry["payload_sha256"] = hashlib.sha256(payload_view).hexdigest()
        self._inventory.append(entry)
        if stream_state is not None:
            stream_state.digest.update(bytes.fromhex(frame_sha256))
            stream_state.frame_count += 1
            stream_state.total_payload_bytes += payload_view.nbytes
            if kind is FrameKind.RECORD:
                stream_state.record_count += 1
                last_sequence = record_sequence
            else:
                stream_state.gap_count += 1
                last_sequence = int(metadata["last_record_sequence"])
            if stream_state.first_record_sequence is None:
                stream_state.first_record_sequence = record_sequence
            stream_state.last_record_sequence = last_sequence

    def _write_content(self, data: bytes | bytearray | memoryview) -> None:
        view = _as_byte_view(data)
        start = self._tell()
        self._ensure_capacity(view.nbytes)
        if self._content_digest is not None:
            self._content_digest.update(view)
        write_all(self._port, view)
        if self._tell() != start + view.nbytes:
            raise OSError("binary port position does not match the completed write")

    def _ensure_capacity(self, additional_bytes: int) -> None:
        if additional_bytes < 0 or self._tell() > self._limits.max_file_bytes - additional_bytes:
            raise FSRLimitError(f"recording exceeds {self._limits.max_file_bytes} bytes")

    def _tell(self) -> int:
        position = self._port.tell()
        if not isinstance(position, int) or isinstance(position, bool) or position < 0:
            raise FSRFormatError("binary port returned an invalid position")
        return position

    def _require_stream(self, stream_id: str) -> tuple[str, _StreamState]:
        stream_id = require_identifier(stream_id, field="stream_id")
        try:
            return stream_id, self._streams[stream_id]
        except KeyError as exc:
            raise FSRStateError(f"undefined stream: {stream_id!r}") from exc

    def _validate_generation(self, generation: int) -> None:
        if self._current_generation is not None and generation < self._current_generation:
            raise FSRIntegrityError(f"generation moved backwards from {self._current_generation} to {generation}")

    @staticmethod
    def _validate_stream_record_clock(
        state: _StreamState,
        stream_id: str,
        generation: int,
        tick: int,
        sim_time_s: float,
    ) -> None:
        tick_key = (generation, tick)
        if state.last_tick_key is not None and tick_key < state.last_tick_key:
            raise FSRIntegrityError(f"ticks move backwards within stream {stream_id!r}")
        time_key = (generation, sim_time_s)
        if state.last_time_key is not None and time_key < state.last_time_key:
            raise FSRIntegrityError(f"simulation time moves backwards within stream {stream_id!r}")

    @staticmethod
    def _validate_stream_gap_clock(
        state: _StreamState,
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

    def _ensure_open(self) -> None:
        if self._finalized:
            raise FSRStateError("the recording has already been finalized")
        if self._failed:
            raise FSRStateError("the writer is failed after an incomplete binary write")


def _as_byte_view(data: bytes | bytearray | memoryview) -> memoryview:
    view = memoryview(data)
    if not view.contiguous:
        view = memoryview(view.tobytes())
    if view.itemsize != 1 or view.format not in {"B", "b", "c"} or view.ndim != 1:
        try:
            view = view.cast("B")
        except (TypeError, ValueError):
            view = memoryview(view.tobytes())
    return view
