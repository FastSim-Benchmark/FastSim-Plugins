"""Index-backed opening for finalized, admitted immutable recordings.

No record metadata/payload scan and no claim of whole-content verification.
Selected reads use FSRReader's existing frame/metadata/digest checks.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, cast

import hashlib
import json
from ._binary import FRAME_STRUCT, HEADER_STRUCT, FrameKind, decode_frame_prefix, read_exact
from .errors import FSRFormatError, FSRIntegrityError, FSRLimitError
from .model import AssetRef, Footer, RecordRef, StreamDefinition, STRUCTURAL_INTEGRITY_PROFILE

if TYPE_CHECKING:
    from .reader import FSRReader


def load_finalized_index(reader: FSRReader, footer: dict[str, Any]) -> None:
    port, limits = reader._port, reader._limits
    end, size = footer["index_offset"], footer["index_size_bytes"]
    if size > limits.max_index_bytes:
        raise FSRLimitError("index exceeds configured allocation bound")
    port.seek(end)
    blob = read_exact(port, size)
    prefix = decode_frame_prefix(blob[: FRAME_STRUCT.size])
    if prefix.kind != FrameKind.INDEX or prefix.payload_length or prefix.size_bytes != size:
        raise FSRFormatError("invalid finalized index prefix")
    if hashlib.sha256(blob).hexdigest() != footer["index_sha256"]:
        raise FSRIntegrityError("index digest does not match footer")
    try:
        index = json.loads(blob[FRAME_STRUCT.size :])
    except (ValueError, UnicodeError, RecursionError) as exc:
        raise FSRFormatError("invalid finalized index JSON") from exc
    if not isinstance(index, dict) or index.get("schema") != "fastsim-recording-index/1":
        raise FSRFormatError("invalid finalized index schema")
    entries = index.get("frames")
    if not isinstance(entries, list) or len(entries) > limits.max_frames:
        raise FSRLimitError("invalid or oversized finalized frame inventory")
    records: list[RecordRef] = []
    gaps: list[RecordRef] = []
    cursor = HEADER_STRUCT.size
    kinds = {kind.name.lower(): kind for kind in FrameKind}
    manifest_seen = False
    for ordinal, entry in enumerate(entries):
        if not isinstance(entry, dict):
            raise FSRFormatError("invalid finalized frame entry")
        try:
            offset, length, metadata_length, payload_length = (
                entry[k] for k in ("offset", "size_bytes", "metadata_length", "payload_length")
            )
            kind = kinds[entry["kind"]]
        except (KeyError, TypeError) as exc:
            raise FSRFormatError("invalid finalized frame projection") from exc
        if any(type(v) is not int or v < 0 for v in (offset, length, metadata_length, payload_length)):
            raise FSRFormatError("invalid finalized frame bounds")
        if (
            entry.get("ordinal") != ordinal
            or offset != cursor
            or offset + length > end
            or length != FRAME_STRUCT.size + metadata_length + payload_length
        ):
            raise FSRIntegrityError("finalized frame inventory has gaps, overlaps or invalid bounds")
        if metadata_length > limits.max_metadata_bytes or payload_length > limits.max_payload_bytes:
            raise FSRLimitError("finalized frame exceeds allocation limits")
        reader._validate_index_projection_types(entry, kind, ordinal)
        if kind in (FrameKind.RECORD, FrameKind.GAP):
            if entry["stream_id"] not in reader._streams:
                raise FSRIntegrityError("finalized record references undefined stream")
            ref = reader._make_ref(ordinal, kind, entry, metadata_length, payload_length)
            (records if kind == FrameKind.RECORD else gaps).append(ref)
        else:
            if kind not in (FrameKind.MANIFEST, FrameKind.SCHEMA, FrameKind.STREAM, FrameKind.ASSET):
                raise FSRIntegrityError("unexpected indexed declaration kind")
            metadata, _ = reader._scan_inventory_frame(
                offset,
                length,
                expected_kind=kind,
                expected_metadata_length=metadata_length,
                expected_payload_length=payload_length,
                integrity_profile=STRUCTURAL_INTEGRITY_PROFILE,
                file_digest=None,
            )
            reader._validate_primary_metadata(kind, metadata, payload_length)
            if kind == FrameKind.MANIFEST:
                if manifest_seen:
                    raise FSRIntegrityError("duplicate manifest")
                reader._manifest = metadata["manifest"]
                manifest_seen = True
            elif kind == FrameKind.SCHEMA:
                key = metadata["schema_id"]
                if key in reader._schemas or len(reader._schemas) >= limits.max_schemas:
                    raise FSRIntegrityError("duplicate or excessive schemas")
                reader._schemas[key] = metadata["document"]
            elif kind == FrameKind.STREAM:
                key = metadata["stream_id"]
                if (
                    key in reader._streams
                    or len(reader._streams) >= limits.max_streams
                    or metadata["record_schema_id"] not in reader._schemas
                ):
                    raise FSRIntegrityError("invalid finalized stream declaration")
                reader._streams[key] = StreamDefinition(
                    **{
                        k: metadata[k]
                        for k in (
                            "stream_id",
                            "record_schema_id",
                            "required",
                            "media_type",
                            "payload_codec",
                            "attributes",
                        )
                    }
                )
            else:
                key = metadata["asset_id"]
                if key in reader._assets or len(reader._assets) >= limits.max_assets:
                    raise FSRIntegrityError("duplicate or excessive assets")
                reader._assets[key] = AssetRef(
                    **{k: metadata[k] for k in ("asset_id", "media_type", "payload_codec", "attributes")},
                    **cast(
                        dict[str, Any],
                        {
                            k: entry.get(k)
                            for k in (
                                "ordinal",
                                "offset",
                                "size_bytes",
                                "metadata_length",
                                "payload_length",
                                "frame_sha256",
                                "metadata_sha256",
                                "payload_sha256",
                            )
                        },
                    ),
                    _reader_token=reader._reader_token,
                )
        cursor += length
    if cursor != end or not manifest_seen:
        raise FSRIntegrityError("incomplete finalized inventory")
    reader._validate_footer_counts(footer, len(entries), records, gaps)
    reader._records, reader._gaps = tuple(records), tuple(gaps)
    by_stream: dict[str, list[RecordRef]] = {k: [] for k in reader._streams}
    for ref in records:
        by_stream[ref.stream_id].append(ref)
    reader._by_stream = {k: tuple(v) for k, v in by_stream.items()}
    reader._footer = Footer(
        format=footer["format"],
        canonical_profile=footer["canonical_profile"],
        binary_version=reader._binary_version,
        integrity_profile=cast(Any, reader._integrity_profile),
        primary_integrity=footer["primary_integrity"],
        command_replayable=footer["command_replayable"],
        completion=footer["completion"],
        last_record_sequence=footer["semantic_cut"]["last_record_sequence"],
        frame_count=footer["frame_count"],
        data_record_count=footer["data_record_count"],
        gap_count=footer["gap_count"],
        stream_count=footer["stream_count"],
        schema_count=footer["schema_count"],
        content_sha256=footer.get("content_sha256"),
        index_sha256=footer["index_sha256"],
    )
