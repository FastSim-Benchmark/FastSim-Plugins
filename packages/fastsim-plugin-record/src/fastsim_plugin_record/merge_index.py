"""Bounded index reader for already admitted/locally written merge inputs.

Not an independent integrity validator. The source artifact has already passed
Replay admission; the target spool was just produced by this same Record worker.
Read footer/index and declarations once, then read only selected record payloads.
"""

from __future__ import annotations

import hashlib
import json
from fastsim_recording_format import FSRLimits, RecordRef, StreamDefinition
from fastsim_recording_format.finalization import read_finalization
from fastsim_recording_format.model import AssetRef, Footer
from fastsim_recording_format._binary import (
    FRAME_STRUCT,
    HEADER_STRUCT,
    FrameKind,
    decode_frame_prefix,
    read_exact,
    validate_header,
)


class MergeIndexReader:
    def __init__(self, port, *, limits=None):
        self._port = port
        self._limits = limits or FSRLimits()
        evidence = read_finalization(port, limits=self._limits)
        self.file_size = evidence["file_size"]
        footer = evidence["footer"]
        self._data_end = footer["index_offset"]
        size = footer["index_size_bytes"]
        if size > self._limits.max_index_bytes:
            raise ValueError("merge index exceeds configured bound")
        port.seek(self._data_end)
        blob = read_exact(port, size)
        header = decode_frame_prefix(blob[: FRAME_STRUCT.size])
        if header.kind != FrameKind.INDEX or header.payload_length or header.size_bytes != size:
            raise ValueError("invalid merge index prefix")
        if hashlib.sha256(blob).hexdigest() != footer["index_sha256"]:
            raise ValueError("merge index digest mismatch")
        index = json.loads(blob[FRAME_STRUCT.size :])
        if not isinstance(index.get("frames"), list) or len(index["frames"]) > self._limits.max_frames:
            raise ValueError("invalid merge frame inventory")
        port.seek(0)
        version = validate_header(read_exact(port, HEADER_STRUCT.size))
        self.footer = Footer(
            format=footer["format"],
            canonical_profile=footer["canonical_profile"],
            binary_version=version,
            integrity_profile=footer["integrity_profile"],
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
        self._token = object()
        self.manifest = {}
        self.schemas = {}
        self.streams = {}
        self.assets = {}
        self._records = []
        self._by_stream = {}
        for entry in index["frames"]:
            self._check_range(entry)
            common = {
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
            }
            if entry["kind"] in {"record", "gap"}:
                ref = RecordRef(
                    **common,
                    _reader_token=self._token,
                    **{
                        k: entry[k]
                        for k in (
                            "kind",
                            "stream_id",
                            "record_sequence",
                            "source_sequence",
                            "generation",
                            "tick",
                            "sim_time_s",
                        )
                    },
                )
                self._records.append(ref)
                self._by_stream.setdefault(ref.stream_id, []).append(ref)
            else:
                metadata = self._read_metadata(entry["offset"], entry["metadata_length"])
                kind = entry["kind"]
                if kind == "manifest":
                    self.manifest = metadata["manifest"]
                elif kind == "schema":
                    self.schemas[metadata["schema_id"]] = metadata["document"]
                elif kind == "stream":
                    stream = StreamDefinition(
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
                    self.streams[stream.stream_id] = stream
                elif kind == "asset":
                    asset = AssetRef(
                        **common,
                        _reader_token=self._token,
                        **{k: metadata[k] for k in ("asset_id", "media_type", "payload_codec", "attributes")},
                    )
                    self.assets[asset.asset_id] = asset
                else:
                    raise ValueError("unexpected merge declaration kind")
        if not self.manifest or len(self._records) != self.footer.data_record_count + self.footer.gap_count:
            raise ValueError("merge index declaration/count mismatch")

    def _check_range(self, entry):
        offset, size = entry["offset"], entry["size_bytes"]
        metadata, payload = entry["metadata_length"], entry["payload_length"]
        if any(type(v) is not int or v < 0 for v in (offset, size, metadata, payload)):
            raise ValueError("invalid merge frame bounds")
        if (
            offset < HEADER_STRUCT.size
            or offset + size > self._data_end
            or size != FRAME_STRUCT.size + metadata + payload
        ):
            raise ValueError("merge frame range escapes data region")
        if metadata > self._limits.max_metadata_bytes or payload > self._limits.max_payload_bytes:
            raise ValueError("merge frame exceeds allocation bounds")

    def _read_metadata(self, offset, length):
        self._port.seek(offset + FRAME_STRUCT.size)
        return json.loads(read_exact(self._port, length))

    def records(self, stream_id=None, *, include_gaps=False):
        refs = self._records if stream_id is None else self._by_stream.get(stream_id, ())
        return tuple(r for r in refs if include_gaps or r.kind == "record")

    def _own(self, ref):
        if ref._reader_token is not self._token:
            raise ValueError("merge reference belongs to another input")

    def read_metadata(self, ref):
        self._own(ref)
        return self._read_metadata(ref.offset, ref.metadata_length)

    def read_payload(self, ref):
        self._own(ref)
        self._port.seek(ref.offset + FRAME_STRUCT.size + ref.metadata_length)
        return read_exact(self._port, ref.payload_length)

    def read_record(self, ref):
        self._own(ref)
        self._port.seek(ref.offset + FRAME_STRUCT.size)
        metadata = json.loads(read_exact(self._port, ref.metadata_length))
        return metadata, read_exact(self._port, ref.payload_length)

    def read_asset(self, asset_id):
        return self.read_record(self.assets[asset_id])
