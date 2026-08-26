"""Simulator-independent facade over the fully validated FSR reader."""

from __future__ import annotations

import hashlib
import os
import stat
from collections.abc import Iterator, Mapping
from pathlib import Path
from threading import Event, Lock
from typing import Any, BinaryIO, cast

from fastsim_recording_format import Footer, FSRError, FSRLimits, FSRReader, RecordRef, SeekMode, StreamDefinition

from ._contract import MAX_INPUT_BYTES_HARD
from .codecs import decode_payload
from .errors import ReplayCancelled, ReplayInputError
from .model import OfflineRecord, StreamKind, freeze_portable


class ReplayReader:
    """Validate once, then query observation/event/media streams by simulation time."""

    def __init__(self, port: BinaryIO, *, limits: FSRLimits | None = None, owns_port: bool = False) -> None:
        self._port = port
        self._owns_port = owns_port
        self._closed = False
        try:
            self._reader = FSRReader(port, limits=limits)
        except FSRError as error:
            if owns_port:
                port.close()
            raise ReplayInputError("FSR input failed complete format and integrity validation") from error
        except BaseException:
            if owns_port:
                port.close()
            raise

    @classmethod
    def open(
        cls,
        path: str | os.PathLike[str],
        *,
        max_bytes: int = MAX_INPUT_BYTES_HARD,
        expected_sha256: str | None = None,
        limits: FSRLimits | None = None,
        _cancel_event: Event | None = None,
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
            if expected_sha256 is not None:
                observed = _hash_port(port)
                if observed != expected_sha256:
                    raise ReplayInputError("pinned FSR input digest differs from the compiled artifact digest")
            return cls(port, limits=effective, owns_port=True)
        except BaseException:
            port.close()
            raise

    @property
    def manifest(self) -> Mapping[str, Any]:
        self._require_open()
        value = freeze_portable(self._reader.manifest)
        if not isinstance(value, Mapping):
            raise ReplayInputError("validated FSR manifest is not a portable mapping")
        return value

    @property
    def footer(self) -> Footer:
        self._require_open()
        return self._reader.footer

    @property
    def streams(self) -> tuple[StreamDefinition, ...]:
        self._require_open()
        return tuple(self._reader.streams[key] for key in sorted(self._reader.streams))

    def stream_kind(self, stream_id: str) -> StreamKind:
        self._require_open()
        try:
            stream = self._reader.streams[stream_id]
        except KeyError:
            raise KeyError(stream_id) from None
        return classify_stream(stream)

    def iter_records(
        self,
        stream_id: str,
        *,
        start_generation: int | None = None,
        start_tick: int | None = None,
        start_sim_time_s: float | None = None,
    ) -> Iterator[OfflineRecord]:
        self._require_open()
        for ref in self._reader.iter_records(
            stream_id,
            start_generation=start_generation,
            start_tick=start_tick,
            start_sim_time_s=start_sim_time_s,
        ):
            yield self.read(ref)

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
        metadata, payload = self._reader.read_record(ref)
        try:
            stream = self._reader.streams[ref.stream_id]
        except KeyError:
            raise ReplayInputError(f"record references undefined stream {ref.stream_id!r}") from None
        return OfflineRecord(
            stream=stream,
            kind=classify_stream(stream),
            ref=ref,
            metadata=freeze_portable(metadata),
            payload=payload,
            decoded=decode_payload(stream, payload),
        )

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
        refs: list[RecordRef] = []
        for stream in self.streams:
            if classify_stream(stream) in accepted:
                refs.extend(self._reader.records(stream.stream_id))
        for ref in sorted(refs, key=lambda item: item.record_sequence):
            yield self.read(ref)

    def _require_open(self) -> None:
        if self._closed:
            raise ReplayInputError("ReplayReader is closed")


def classify_stream(stream: StreamDefinition) -> StreamKind:
    raw_kind = stream.attributes.get("kind")
    if raw_kind in {
        "observation",
        "event",
        "lifecycle",
        "media",
        "calibration",
        "control.authored",
        "control.applied",
        "control.submitted",
        "control.rejected",
        "control.events",
        "control.results",
        "control.result",
    }:
        return cast(StreamKind, raw_kind)
    schema = stream.record_schema_id
    control_schema_kinds: dict[str, StreamKind] = {
        "fastsim-control/1": "control.authored",
        "fastsim-applied-control-frame/1": "control.applied",
        "fastsim-control-submission-attempt/1": "control.submitted",
        "fastsim-control-admission-failure/1": "control.rejected",
        "fastsim-control-event/1": "control.events",
        "fastsim-control-result/1": "control.results",
    }
    if schema in control_schema_kinds:
        return control_schema_kinds[schema]
    if schema.startswith("sensor.camera.rgb"):
        return "media"
    if "intrinsics" in schema or "extrinsics" in schema:
        return "calibration"
    if schema.startswith("fastsim-plugin-event"):
        return "event"
    if schema.startswith("fastsim-run-lifecycle"):
        return "lifecycle"
    if schema.startswith("fastsim-observation") or schema.startswith("sensor."):
        return "observation"
    return "unknown"


def _limits_with_file_cap(limits: FSRLimits, cap: int) -> FSRLimits:
    values = {name: getattr(limits, name) for name in limits.__dataclass_fields__}
    values["max_file_bytes"] = cap
    return FSRLimits(**values)


def _hash_port(port: BinaryIO) -> str:
    digest = hashlib.sha256()
    port.seek(0)
    while True:
        chunk = port.read(1 << 20)
        if not isinstance(chunk, bytes):
            raise ReplayInputError("FSR input returned a non-bytes read")
        if not chunk:
            break
        digest.update(chunk)
    port.seek(0)
    return digest.hexdigest()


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
