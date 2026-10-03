"""Streaming append-only writer for the ``fastsim-recording/1`` container."""

from __future__ import annotations

import hashlib
import io
import struct
import tempfile
import zlib
from collections.abc import Iterator, Mapping
from dataclasses import dataclass, replace
from typing import Any, BinaryIO

from ._binary import (
    COMPRESSED_HEADER_BYTES,
    FAST_HEADER_BYTES,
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
    STRUCTURAL_INTEGRITY_PROFILE,
    BinaryWritePort,
    FSRLimits,
    GapRecord,
)

_STREAM_SCHEMA = "fastsim-stream-definition/1"
_SCHEMA_SCHEMA = "fastsim-schema-definition/1"
_MANIFEST_SCHEMA = "fastsim-run-manifest-envelope/1"
_ASSET_SCHEMA = "fastsim-asset-envelope/1"
_RECORD_SCHEMA = "fastsim-record-envelope/1"
_INDEX_SCHEMA = "fastsim-recording-index/1"
_FOOTER_SCHEMA = "fastsim-recording-footer/1"

_INDEX_HEAD = b'{"canonical_profile":"fastsim-fsr-cjson/1","format":"fastsim-recording/1","frames":['
_INDEX_MIDDLE_STRONG = b'],"schema":"fastsim-recording-index/1","streams":['
_INDEX_MIDDLE_FAST = b'],"integrity_profile":"fast-frame-sha256","schema":"fastsim-recording-index/1","streams":['
_INDEX_MIDDLE_STRUCTURAL = (
    b'],"integrity_profile":"structural-validation","schema":"fastsim-recording-index/1","streams":['
)
_INDEX_TAIL = b"]}"
# A canonical stream-inventory entry is bounded by fixed keys, a portable 256-byte
# ASCII identifier, one 64-byte digest, nulls, and seven unsigned 64-bit integers.
# Keep this deliberately generous so admission is O(1) while remaining provable.
_MAX_STREAM_INVENTORY_ENTRY_BYTES = 1_024


@dataclass(slots=True)
class _StreamState:
    definition: dict[str, Any]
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
        integrity: str = "structural",
        compression: str | None = None,
        compression_level: int = 6,
        compress_streams: set[str] | None = None,
    ) -> None:
        if integrity not in {"structural", "fast", "strong"}:
            raise ValueError("integrity must be 'structural', 'fast', or 'strong'")
        if compression not in {None, "zlib"}:
            raise ValueError("compression must be None or 'zlib'")
        if compression is not None and integrity != "structural":
            raise ValueError("compressed 1.3 currently supports structural integrity only")
        if (
            isinstance(compression_level, bool)
            or not isinstance(compression_level, int)
            or not 0 <= compression_level <= 9
        ):
            raise ValueError("compression_level must be an integer 0..9")
        self._compression = compression
        self._compression_level = compression_level
        self._compress_streams = None if compress_streams is None else frozenset(compress_streams)
        self._port = port
        self._limits = limits or FSRLimits()
        self._index_entry_limits = replace(
            self._limits,
            max_json_depth=max(1, self._limits.max_json_depth - 2),
        )
        self._integrity_profile = {
            "structural": STRUCTURAL_INTEGRITY_PROFILE,
            "fast": FAST_INTEGRITY_PROFILE,
            "strong": STRONG_INTEGRITY_PROFILE,
        }[integrity]
        self._finalized = False
        self._failed = False
        self._manifest: dict[str, Any] | None = None
        self._schemas: dict[str, dict[str, Any]] = {}
        self._streams: dict[str, _StreamState] = {}
        self._assets: set[str] = set()
        self._inventory_spool: BinaryIO | None = None
        self._stream_inventory_spool: BinaryIO | None = None
        self._inventory_count = 0
        self._inventory_bytes = 0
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
        self._inventory_spool = tempfile.TemporaryFile(mode="w+b")  # noqa: SIM115 - closed by abort/finalize
        try:
            header = {
                "structural": HEADER_BYTES,
                "fast": FAST_HEADER_BYTES,
                "strong": LEGACY_HEADER_BYTES,
            }[integrity]
            self._write_content(COMPRESSED_HEADER_BYTES if compression else header)
        except BaseException:
            self._close_inventory_spool()
            raise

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

    def abort(self) -> None:
        """Irreversibly abandon this writer and release its private index spool."""

        if self._finalized or self._failed:
            self._close_inventory_spool()
            return
        self._failed = True
        self._close_inventory_spool()

    def close(self) -> None:
        """Release private resources, abandoning an unfinalized writer."""

        self.abort()

    def __enter__(self) -> FSRWriter:
        self._ensure_open()
        return self

    def __exit__(self, exc_type: object, exc: object, traceback: object) -> None:
        if not self._finalized:
            self.abort()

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
        self._write_inventory_frame(
            FrameKind.STREAM,
            metadata,
            b"",
            prospective_stream_count=len(self._streams) + 1,
        )
        stream_digest = None if self._integrity_profile == STRUCTURAL_INTEGRITY_PROFILE else hashlib.sha256()
        self._streams[stream_id] = _StreamState(definition=metadata, digest=stream_digest)

    def write_asset(
        self,
        asset_id: str,
        *,
        media_type: str = "application/octet-stream",
        payload_codec: str = "raw",
        attributes: Mapping[str, Any] | None = None,
        payload: bytes | bytearray | memoryview = b"",
    ) -> None:
        """Embed one immutable, non-temporal asset before ordered data begins."""

        self._ensure_open()
        if self._next_record_sequence != 1 or self._record_count or self._gap_count:
            raise FSRStateError("assets must be written before the first ordered record")
        asset_id = require_identifier(asset_id, field="asset_id")
        if asset_id in self._assets:
            raise FSRStateError(f"duplicate asset definition: {asset_id!r}")
        if len(self._assets) >= self._limits.max_assets:
            raise FSRLimitError(f"asset count exceeds {self._limits.max_assets}")
        media_type = require_string(media_type, field="media_type", max_length=256)
        payload_codec = require_identifier(payload_codec, field="payload_codec")
        attributes_value = dict(require_mapping(attributes or {}, field="attributes"))
        metadata = {
            "asset_id": asset_id,
            "attributes": attributes_value,
            "media_type": media_type,
            "payload_codec": payload_codec,
            "schema": _ASSET_SCHEMA,
        }
        self._write_inventory_frame(FrameKind.ASSET, metadata, payload)
        self._assets.add(asset_id)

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
        try:
            self._finalize(
                completion=completion,
                last_record_sequence=last_record_sequence,
                primary_integrity=primary_integrity,
                command_replayable=command_replayable,
            )
        except BaseException:
            self._failed = True
            self._close_inventory_spool()
            raise
        self._finalized = True
        self._close_inventory_spool()

    def _finalize(
        self,
        *,
        completion: Mapping[str, Any],
        last_record_sequence: int,
        primary_integrity: str,
        command_replayable: bool | None,
    ) -> None:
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

        stream_spool, stream_bytes = self._build_stream_inventory_spool()
        self._stream_inventory_spool = stream_spool
        middle = self._index_middle
        index_metadata_length = len(_INDEX_HEAD) + self._inventory_bytes + len(middle) + stream_bytes + len(_INDEX_TAIL)
        index_offset = self._tell()
        index_prefix = encode_frame_prefix(FrameKind.INDEX, index_metadata_length, 0)
        index_size = FRAME_STRUCT.size + index_metadata_length
        if index_size > self._limits.max_index_bytes:
            raise FSRLimitError(f"index frame exceeds {self._limits.max_index_bytes} bytes")
        index_digest = hashlib.sha256(index_prefix)
        for part in self._iter_index_metadata(stream_spool):
            index_digest.update(part)
        index_sha256 = index_digest.hexdigest()
        footer_metadata = {
            "canonical_profile": CANONICAL_PROFILE,
            "command_replayable": command_replayable,
            "completion": completion_value,
            "content_end_offset": index_offset + index_size,
            "data_record_count": self._record_count,
            "format": FORMAT_SCHEMA,
            "frame_count": self._inventory_count,
            "gap_count": self._gap_count,
            "index_offset": index_offset,
            "index_sha256": index_sha256,
            "index_size_bytes": index_size,
            "primary_integrity": primary_integrity,
            "schema": _FOOTER_SCHEMA,
            "schema_count": len(self._schemas),
            "semantic_cut": {"last_record_sequence": last_record_sequence},
            "stream_count": len(self._streams),
        }
        if self._content_digest is not None:
            prospective_content = self._content_digest.copy()
            prospective_content.update(index_prefix)
            for part in self._iter_index_metadata(stream_spool):
                prospective_content.update(part)
            footer_metadata["content_sha256"] = prospective_content.hexdigest()
        else:
            footer_metadata["integrity_profile"] = self._integrity_profile
        footer_bytes = encode_canonical(
            footer_metadata,
            limits=self._limits,
            limit=self._limits.max_footer_bytes,
        )
        footer_offset = index_offset + index_size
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
        self._ensure_capacity(index_size + len(footer_frame) + len(trailer))
        try:
            self._write_content(index_prefix)
            for part in self._iter_index_metadata(stream_spool):
                self._write_content(part)
            write_all(self._port, footer_frame)
            write_all(self._port, trailer)
            if self._tell() != footer_offset + len(footer_frame) + len(trailer):
                raise OSError("binary port position does not match the finalized FSR size")
            self._port.flush()
        finally:
            stream_spool.close()
            self._stream_inventory_spool = None

    @property
    def _index_middle(self) -> bytes:
        if self._integrity_profile == STRUCTURAL_INTEGRITY_PROFILE:
            return _INDEX_MIDDLE_STRUCTURAL
        if self._integrity_profile == FAST_INTEGRITY_PROFILE:
            return _INDEX_MIDDLE_FAST
        return _INDEX_MIDDLE_STRONG

    def _build_stream_inventory_spool(self) -> tuple[BinaryIO, int]:
        spool = tempfile.TemporaryFile(mode="w+b")  # noqa: SIM115 - ownership transfers to finalize
        size = 0
        try:
            for position, stream_id in enumerate(sorted(self._streams)):
                state = self._streams[stream_id]
                item: dict[str, Any] = {
                    "first_record_sequence": state.first_record_sequence,
                    "frame_count": state.frame_count,
                    "gap_count": state.gap_count,
                    "last_record_sequence": state.last_record_sequence,
                    "record_count": state.record_count,
                    "stream_id": stream_id,
                    "total_payload_bytes": state.total_payload_bytes,
                }
                if state.digest is not None:
                    item["sha256"] = state.digest.hexdigest()
                encoded = encode_canonical(
                    item,
                    limits=self._index_entry_limits,
                    limit=self._limits.max_metadata_bytes,
                )
                if len(encoded) > _MAX_STREAM_INVENTORY_ENTRY_BYTES:
                    raise FSRLimitError("stream inventory entry exceeds its canonical size bound")
                if position:
                    write_all(spool, b",")
                    size += 1
                write_all(spool, encoded)
                size += len(encoded)
            return spool, size
        except BaseException:
            spool.close()
            raise

    def _iter_index_metadata(self, stream_spool: BinaryIO) -> Iterator[bytes]:
        yield _INDEX_HEAD
        yield from self._iter_spool(self._require_inventory_spool())
        yield self._index_middle
        yield from self._iter_spool(stream_spool)
        yield _INDEX_TAIL

    def _iter_spool(self, spool: BinaryIO) -> Iterator[bytes]:
        spool.seek(0, io.SEEK_SET)
        while True:
            chunk = spool.read(self._limits.io_chunk_bytes)
            if not chunk:
                return
            yield chunk

    def _write_inventory_frame(
        self,
        kind: FrameKind,
        metadata: Mapping[str, Any],
        payload: bytes | bytearray | memoryview,
        *,
        stream_state: _StreamState | None = None,
        prospective_stream_count: int | None = None,
    ) -> None:
        if self._inventory_count >= self._limits.max_frames:
            raise FSRLimitError(f"frame count exceeds {self._limits.max_frames}")
        metadata_bytes = encode_canonical(metadata, limits=self._limits)
        payload_view = _as_byte_view(payload)
        if payload_view.nbytes > self._limits.max_payload_bytes:
            raise FSRLimitError(f"payload exceeds {self._limits.max_payload_bytes} bytes")
        flags = 0
        if self._compression and kind is FrameKind.RECORD:
            stream_id = str(metadata["stream_id"])
            definition = self._streams[stream_id].definition
            # Never recompress any image stream; compressed video codecs also remain untouched.
            media = str(definition["media_type"])
            selected = self._compress_streams is None or stream_id in self._compress_streams
            if selected and not media.startswith(("image/", "video/")) and payload_view.nbytes >= 128:
                packed = struct.pack("<Q", payload_view.nbytes) + zlib.compress(payload_view, self._compression_level)
                if len(packed) < payload_view.nbytes:
                    payload_view = memoryview(packed)
                    flags = 1
        prefix = encode_frame_prefix(kind, len(metadata_bytes), payload_view.nbytes, flags=flags)
        offset = self._tell()
        self._ensure_capacity(FRAME_STRUCT.size + len(metadata_bytes) + payload_view.nbytes)
        frame_sha256: str | None = None
        if self._integrity_profile != STRUCTURAL_INTEGRITY_PROFILE:
            digest = hashlib.sha256(prefix)
            digest.update(metadata_bytes)
            digest.update(payload_view)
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
        entry: dict[str, Any] = {
            "generation": generation,
            "kind": kind.name.lower(),
            "metadata_length": len(metadata_bytes),
            "offset": offset,
            "ordinal": self._inventory_count,
            "payload_length": payload_view.nbytes,
            "record_sequence": record_sequence,
            "sim_time_s": sim_time_s,
            "size_bytes": FRAME_STRUCT.size + len(metadata_bytes) + payload_view.nbytes,
            "source_sequence": source_sequence,
            "stream_id": stream_id,
            "tick": tick,
        }
        if frame_sha256 is not None:
            entry["frame_sha256"] = frame_sha256
        if self._content_digest is not None:
            entry["metadata_sha256"] = hashlib.sha256(metadata_bytes).hexdigest()
            entry["payload_sha256"] = hashlib.sha256(payload_view).hexdigest()
        try:
            entry_bytes = encode_canonical(
                entry,
                limits=self._index_entry_limits,
                limit=self._limits.max_metadata_bytes,
            )
            if kind is FrameKind.STREAM:
                self._validate_stream_inventory_entry(str(metadata["stream_id"]))
        except FSRLimitError:
            self._failed = True
            self._close_inventory_spool()
            raise
        stream_count = len(self._streams) if prospective_stream_count is None else prospective_stream_count
        self._admit_index_entry(entry_bytes, stream_count=stream_count)
        try:
            spool = self._require_inventory_spool()
            if self._inventory_count:
                write_all(spool, b",")
            write_all(spool, entry_bytes)
            self._inventory_bytes += len(entry_bytes) + (1 if self._inventory_count else 0)
            for part in (prefix, metadata_bytes, payload_view):
                self._write_content(part)
        except BaseException:
            self._failed = True
            self._close_inventory_spool()
            raise
        self._inventory_count += 1
        if stream_state is not None:
            if stream_state.digest is not None:
                assert frame_sha256 is not None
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

    def _validate_stream_inventory_entry(self, stream_id: str) -> None:
        item: dict[str, Any] = {
            "first_record_sequence": None,
            "frame_count": 0,
            "gap_count": 0,
            "last_record_sequence": None,
            "record_count": 0,
            "stream_id": stream_id,
            "total_payload_bytes": 0,
        }
        if self._integrity_profile != STRUCTURAL_INTEGRITY_PROFILE:
            item["sha256"] = "0" * 64
        encoded = encode_canonical(
            item,
            limits=self._index_entry_limits,
            limit=self._limits.max_metadata_bytes,
        )
        if len(encoded) > _MAX_STREAM_INVENTORY_ENTRY_BYTES:
            raise FSRLimitError("stream inventory entry exceeds its canonical size bound")

    def _admit_index_entry(self, entry: bytes, *, stream_count: int) -> None:
        inventory_bytes = self._inventory_bytes + len(entry) + (1 if self._inventory_count else 0)
        stream_bytes = stream_count * _MAX_STREAM_INVENTORY_ENTRY_BYTES + max(0, stream_count - 1)
        projected = (
            FRAME_STRUCT.size
            + len(_INDEX_HEAD)
            + inventory_bytes
            + len(self._index_middle)
            + stream_bytes
            + len(_INDEX_TAIL)
        )
        if projected > self._limits.max_index_bytes:
            self._failed = True
            self._close_inventory_spool()
            raise FSRLimitError(f"frame would make the finalized index exceed {self._limits.max_index_bytes} bytes")

    def _require_inventory_spool(self) -> BinaryIO:
        if self._inventory_spool is None or self._inventory_spool.closed:
            raise FSRStateError("the writer's private index spool is closed")
        return self._inventory_spool

    def _close_inventory_spool(self) -> None:
        for name in ("_inventory_spool", "_stream_inventory_spool"):
            spool = getattr(self, name, None)
            if spool is not None and not spool.closed:
                spool.close()
            setattr(self, name, None)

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
            raise FSRStateError("the writer is failed or has been aborted")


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
