"""Simulator-independent facade over the fully validated FSR reader."""

from __future__ import annotations

import os
import stat
from collections.abc import Callable, Iterator, Mapping
from dataclasses import replace
from pathlib import Path
from threading import Event, Lock
from typing import Any, BinaryIO, cast

from fastsim_recording_format import (
    DecodedRecord,
    Footer,
    FSRCodecError,
    FSRError,
    FSRLimits,
    FSRReader,
    FSRTerminalBranch,
    FSRTypedReader,
    RecordRef,
    SeekMode,
    StreamDefinition,
    resolve_terminal_branch,
)
from fastsim_recording_format import classify_stream as classify_fsr_stream

from ._contract import MAX_INPUT_BYTES_HARD
from .errors import ReplayCancelled, ReplayCodecError, ReplayInputError
from .model import OfflineRecord, StreamKind


class ReplayReader:
    """Validate once, then query observation/event/media streams by simulation time."""

    def __init__(self, port: BinaryIO, *, limits: FSRLimits | None = None, owns_port: bool = False, validation: str = "full") -> None:
        self._port = port
        self._owns_port = owns_port
        self._closed = False
        try:
            self._reader = FSRReader(port, limits=limits, validation=validation)
            self._typed_reader = FSRTypedReader.from_validated_reader(self._reader)
            self._terminal_branch = resolve_terminal_branch(self._reader)
        except FSRError as error:
            if owns_port:
                port.close()
            raise ReplayInputError(
                "FSR input failed format, structure, or selected digest-profile validation"
            ) from error
        except BaseException:
            if owns_port:
                port.close()
            raise

    @property
    def assets(self):
        return self._reader.assets

    def read_asset(self, asset_id):
        return self._reader.read_asset(asset_id)

    @classmethod
    def open(
        cls,
        path: str | os.PathLike[str],
        *,
        max_bytes: int = MAX_INPUT_BYTES_HARD,
        expected_sha256: str | None = None,
        limits: FSRLimits | None = None,
        _cancel_event: Event | None = None,
        validation: str = "full",
        _artifact_verified: bool = False,
    ) -> ReplayReader:
        if type(max_bytes) is not int or max_bytes < 1 or max_bytes > MAX_INPUT_BYTES_HARD:
            raise ValueError(f"max_bytes must be in [1,{MAX_INPUT_BYTES_HARD}]")
        if expected_sha256 is not None and (
            type(expected_sha256) is not str
            or len(expected_sha256) != 64
            or any(character not in "0123456789abcdef" for character in expected_sha256)
        ):
            raise ValueError("expected_sha256 must be a lowercase SHA-256 string or None")
        _raise_if_cancelled(_cancel_event)
        effective = limits or FSRLimits(max_file_bytes=max_bytes)
        if effective.max_file_bytes > max_bytes:
            effective = _limits_with_file_cap(effective, max_bytes)
        candidate = Path(path)
        flags = os.O_RDONLY | os.O_CLOEXEC | os.O_NONBLOCK
        if hasattr(os, "O_NOFOLLOW"):
            flags |= os.O_NOFOLLOW
        descriptor = -1
        try:
            descriptor = os.open(candidate, flags)
            metadata = os.fstat(descriptor)
            if not stat.S_ISREG(metadata.st_mode):
                raise ReplayInputError("FSR input must be a regular file")
            os.set_blocking(descriptor, True)
            raw_port = os.fdopen(descriptor, "rb", closefd=True)
            descriptor = -1
        except OSError as error:
            if descriptor >= 0:
                os.close(descriptor)
            raise ReplayInputError(f"cannot open FSR input: {type(error).__name__}") from error
        except BaseException:
            if descriptor >= 0:
                os.close(descriptor)
            raise
        port = cast(
            BinaryIO,
            _CancellableBinaryPort(raw_port, _cancel_event, effective.io_chunk_bytes)
            if _cancel_event is not None
            else raw_port,
        )
        try:
            _raise_if_cancelled(_cancel_event)
            size = metadata.st_size
            if size > max_bytes:
                raise ReplayInputError(f"FSR input is {size} bytes; configured maximum is {max_bytes}")
            reader = cls(port, limits=effective, owns_port=True, validation=validation)
            if expected_sha256 is not None and not _artifact_verified and reader.file_sha256 != expected_sha256:
                raise ReplayInputError("pinned FSR input digest differs from the compiled artifact digest")
            return reader
        except BaseException:
            port.close()
            raise

    @property
    def manifest(self) -> Mapping[str, Any]:
        self._require_open()
        return self._typed_reader.manifest

    @property
    def footer(self) -> Footer:
        self._require_open()
        return self._typed_reader.footer

    @property
    def file_sha256(self) -> str:
        """Lazily compute and cache the digest of the exact FSR bytes."""

        self._require_open()
        return self._typed_reader.file_sha256

    @property
    def streams(self) -> tuple[StreamDefinition, ...]:
        self._require_open()
        return self._typed_reader.streams

    @property
    def terminal_branch(self) -> FSRTerminalBranch:
        """Return the no-jump lineage selected for Replay and training export."""

        self._require_open()
        return self._terminal_branch

    def stream_kind(self, stream_id: str) -> StreamKind:
        self._require_open()
        return self._typed_reader.stream_kind(stream_id)

    def iter_records(
        self,
        stream_id: str,
        *,
        start_generation: int | None = None,
        start_tick: int | None = None,
        start_sim_time_s: float | None = None,
        _ref_filter: Callable[[RecordRef], bool] | None = None,
    ) -> Iterator[OfflineRecord]:
        self._require_open()
        source_sequence = 0
        for ref in self._reader.iter_records(
            stream_id,
            start_generation=start_generation,
            start_tick=start_tick,
            start_sim_time_s=start_sim_time_s,
        ):
            if not self._terminal_branch.contains(ref.record_sequence):
                continue
            source_sequence += 1
            if _ref_filter is not None and not _ref_filter(ref):
                continue
            yield self._projected_record(ref, source_sequence)

    def iter_observations(self) -> Iterator[OfflineRecord]:
        yield from self._iter_kinds({"observation", "calibration"})

    def iter_events(self) -> Iterator[OfflineRecord]:
        yield from self._iter_kinds({"event", "lifecycle"})

    def iter_media(self) -> Iterator[OfflineRecord]:
        yield from self._iter_kinds({"media"})

    def seek(
        self,
        stream_id: str,
        *,
        generation: int | None = None,
        tick: int | None = None,
        sim_time_s: float | None = None,
        mode: SeekMode = "at_or_after",
    ) -> OfflineRecord | None:
        self._require_open()
        ref = self._reader.seek(
            stream_id,
            generation=generation,
            tick=tick,
            sim_time_s=sim_time_s,
            mode=mode,
        )
        return None if ref is None else self.read(ref)

    def read(self, ref: RecordRef) -> OfflineRecord:
        self._require_open()
        try:
            return _offline_record(self._typed_reader.read(ref))
        except FSRCodecError as error:
            raise ReplayCodecError(str(error)) from error

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._owns_port:
            self._port.close()

    def __enter__(self) -> ReplayReader:
        self._require_open()
        return self

    def __exit__(self, exc_type: object, exc: object, traceback: object) -> None:
        del exc_type, exc, traceback
        self.close()

    def _iter_kinds(self, accepted: set[StreamKind]) -> Iterator[OfflineRecord]:
        stream_ids = {stream.stream_id for stream in self.streams if classify_stream(stream) in accepted}
        source_sequences: dict[str, int] = {}
        for ref in self._reader.records():
            if ref.stream_id in stream_ids and self._terminal_branch.contains(ref.record_sequence):
                source_sequence = source_sequences.get(ref.stream_id, 0) + 1
                source_sequences[ref.stream_id] = source_sequence
                yield self._projected_record(ref, source_sequence)

    def _projected_record(self, ref: RecordRef, source_sequence: int) -> OfflineRecord:
        record = self.read(ref)
        projected = self._terminal_branch.project(ref, source_sequence=source_sequence)
        return replace(record, ref=projected)

    def _require_open(self) -> None:
        if self._closed:
            raise ReplayInputError("ReplayReader is closed")


def classify_stream(stream: StreamDefinition) -> StreamKind:
    """Classify through the recording-format typed contract."""

    return classify_fsr_stream(stream)


def _offline_record(record: DecodedRecord) -> OfflineRecord:
    return OfflineRecord(
        stream=record.stream,
        kind=record.kind,
        ref=record.ref,
        metadata=record.metadata,
        payload=record.payload,
        decoded=record.decoded,
    )


def _limits_with_file_cap(limits: FSRLimits, cap: int) -> FSRLimits:
    values = {name: getattr(limits, name) for name in limits.__dataclass_fields__}
    values["max_file_bytes"] = cap
    return FSRLimits(**values)


class _CancellableBinaryPort:
    """Bound every regular-file operation and observe instance-local cancellation."""

    def __init__(self, port: BinaryIO, cancel_event: Event, io_chunk_bytes: int) -> None:
        self._port = port
        self._cancel_event = cancel_event
        self._io_chunk_bytes = io_chunk_bytes
        self._lock = Lock()

    @property
    def closed(self) -> bool:
        with self._lock:
            return self._port.closed

    def read(self, size: int = -1, /) -> bytes:
        if type(size) is not int or size < 0:
            raise ReplayInputError("cancellable FSR input requires bounded reads")
        with self._lock:
            self._check()
            value = self._port.read(min(size, self._io_chunk_bytes))
        if not isinstance(value, bytes):
            raise ReplayInputError("FSR input returned a non-bytes read")
        return value

    def seek(self, offset: int, whence: int = 0, /) -> int:
        with self._lock:
            self._check()
            return self._port.seek(offset, whence)

    def tell(self) -> int:
        with self._lock:
            self._check()
            return self._port.tell()

    def close(self) -> None:
        with self._lock:
            self._port.close()

    def _check(self) -> None:
        if self._cancel_event.is_set():
            raise ReplayCancelled("Replay source loading was cancelled")


def _raise_if_cancelled(cancel_event: Event | None) -> None:
    if cancel_event is not None and cancel_event.is_set():
        raise ReplayCancelled("Replay source loading was cancelled")


__all__ = ("ReplayReader", "classify_stream")
