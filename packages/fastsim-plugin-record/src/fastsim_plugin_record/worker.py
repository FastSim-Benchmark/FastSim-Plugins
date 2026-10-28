"""Dedicated Record writer, global merge and post-seal FSR readback validation."""

from __future__ import annotations

import hashlib
import heapq
import json
import tempfile
import threading
import time
from collections.abc import Mapping, Sequence
from contextlib import suppress
from dataclasses import dataclass
from types import MappingProxyType
from typing import Any

from fastsim.api.output import RunOutputValidationReceipt
from fastsim_recording_format import (
    FAST_INTEGRITY_PROFILE,
    STRONG_INTEGRITY_PROFILE,
    STRUCTURAL_INTEGRITY_PROFILE,
    FSRLimits,
    FSRReader,
    FSRWriter,
    GapRecord,
)
from fastsim_recording_format.finalization import read_finalization

from .codecs import encode_portable_json
from .config import BatchingConfig
from .diagnostics import worker_failure_mapping
from .lanes import BoundedLane
from .model import CaptureItem, EmbeddedAsset, ImmutableEnvelope, StreamSpec, WorkerFailure
from .ports import (
    BoundedReadbackLeasePort,
    CoalescingAppendOnlyLeasePort,
    WorkerReadbackLease,
    WorkerWriteLease,
)


@dataclass(frozen=True, slots=True)
class WriterSummary:
    last_record_sequence: int
    primary_integrity: str
    integrity_profile: str
    command_replayable: bool
    bytes_written: int
    record_count: int
    gap_count: int
    batch_count: int
    payload_bytes: int
    batch_write_elapsed_s: float
    finalize_write_elapsed_s: float
    readback_validation_elapsed_s: float
    lane_metrics: Mapping[str, Mapping[str, object]]


@dataclass(frozen=True, slots=True)
class _PreparedCandidate:
    candidate: CaptureItem | GapRecord
    payload: bytes | memoryview | None
    payload_size: int


class RecordWorker:
    """One same-process worker that exclusively owns write and readback leases."""

    def __init__(
        self,
        *,
        lease: WorkerWriteLease,
        lanes: Sequence[BoundedLane],
        streams: Sequence[StreamSpec],
        manifest: Mapping[str, Any],
        batching: BatchingConfig,
        assets: Sequence[EmbeddedAsset] = (),
        integrity: str = "structural",
        compression: str = "auto",
        limits: FSRLimits | None = None,
        name: str = "fastsim-record-writer",
        replay_source_data: Any = None,
        replay_observation_overrides: tuple[str, ...] = (),
    ) -> None:
        if not lanes:
            raise ValueError("RecordWorker requires at least one lane")
        if not streams:
            raise ValueError("RecordWorker requires at least one stream")
        if not isinstance(batching, BatchingConfig):
            raise TypeError("RecordWorker requires a validated BatchingConfig")
        if integrity not in {"structural", "fast", "strong"}:
            raise ValueError("RecordWorker integrity must be structural, fast, or strong")
        stream_map: dict[str, StreamSpec] = {}
        for stream in streams:
            if stream.stream_id in stream_map:
                raise ValueError(f"duplicate Record stream {stream.stream_id!r}")
            stream_map[stream.stream_id] = stream
        self._replay_source_data = replay_source_data
        self._replay_observation_overrides = replay_observation_overrides
        self._lease = lease
        self._lanes = tuple(lanes)
        self._streams = MappingProxyType(stream_map)
        self._manifest = _freeze_manifest(manifest)
        self._assets = tuple(assets)
        self._batching = batching
        from .compression import resolve_compression
        self._compression = resolve_compression(compression, integrity)
        self._compression_policy = compression
        self._limits = FSRLimits() if limits is None else limits
        if not isinstance(self._limits, FSRLimits):
            raise TypeError("RecordWorker limits must be FSRLimits")
        self._integrity = integrity
        self._integrity_profile = {
            "structural": STRUCTURAL_INTEGRITY_PROFILE,
            "fast": FAST_INTEGRITY_PROFILE,
            "strong": STRONG_INTEGRITY_PROFILE,
        }[integrity]
        self._thread = threading.Thread(target=self._run, name=name, daemon=False)
        self._wake = threading.Event()
        self._ready = threading.Event()
        self._written = threading.Event()
        self._validated = threading.Event()
        self._lock = threading.Lock()
        self._cut: int | None = None
        self._completion: Mapping[str, Any] | None = None
        self._readback: WorkerReadbackLease | None = None
        self._cancelled = False
        self._stage = "not_started"
        self._failure_stage: str | None = None
        self._failure: WorkerFailure | None = None
        self._summary: WriterSummary | None = None
        self._validation_receipt: RunOutputValidationReceipt | None = None
        self._mission_completion: dict[str, Any] | None = None
        self._final_completion: dict[str, Any] | None = None
        self._record_count = 0
        self._gap_count = 0
        self._batch_count = 0
        self._payload_bytes = 0
        self._batch_write_elapsed_ns = 0
        self._finalize_write_elapsed_s = 0.0

    @property
    def failure(self) -> WorkerFailure | None:
        with self._lock:
            return self._failure

    @property
    def failure_stage(self) -> str | None:
        with self._lock:
            return self._failure_stage

    @property
    def summary(self) -> WriterSummary | None:
        with self._lock:
            return self._summary

    @property
    def validation_receipt(self) -> RunOutputValidationReceipt | None:
        with self._lock:
            return self._validation_receipt

    @property
    def is_alive(self) -> bool:
        return self._thread.is_alive()

    def diagnostics(self) -> Mapping[str, object]:
        with self._lock:
            return {
                "stage": self._stage,
                "failure_stage": self._failure_stage,
                "failure": worker_failure_mapping(self._failure),
                "cancelled": self._cancelled,
                "ready": self._ready.is_set(),
                "written": self._written.is_set(),
                "validated": self._validated.is_set(),
                "thread_alive": self._thread.is_alive(),
                "summary_available": self._summary is not None,
                "validation_receipt_available": self._validation_receipt is not None,
            }

    def start(self) -> None:
        self._thread.start()

    def wait_ready(self, timeout: float) -> bool:
        return self._ready.wait(timeout)

    def notify(self) -> None:
        self._wake.set()

    def request_finalize(self, *, last_record_sequence: int, completion: Mapping[str, Any]) -> None:
        if type(last_record_sequence) is not int or last_record_sequence < 0:
            raise ValueError("last_record_sequence must be a non-negative exact integer")
        frozen = _freeze_manifest(completion)
        with self._lock:
            if self._cut is not None:
                if self._cut != last_record_sequence or self._completion != frozen:
                    raise RuntimeError("Record terminal cut retry changed values")
                return
            self._cut = last_record_sequence
            self._completion = frozen
        for lane in self._lanes:
            lane.close()
        self._wake.set()

    def wait_written(self, timeout: float) -> bool:
        return self._written.wait(timeout)

    def provide_readback(self, lease: WorkerReadbackLease) -> None:
        with self._lock:
            if self._failure is not None:
                raise RuntimeError("cannot provide readback after writer failure")
            if not self._written.is_set():
                raise RuntimeError("readback is available only after writer completion")
            if self._readback is not None:
                if self._readback is not lease:
                    raise RuntimeError("Record readback lease can be provided exactly once")
                return
            self._readback = lease
        self._wake.set()

    def wait_validated(self, timeout: float) -> bool:
        return self._validated.wait(timeout)

    def cancel(self) -> None:
        with self._lock:
            self._cancelled = True
        self._wake.set()

    def join(self, timeout: float | None = None) -> None:
        self._thread.join(timeout)

    def _run(self) -> None:
        write_closed = False
        writer: FSRWriter | None = None
        replay_spool = None
        try:
            self._set_stage("lease_handoff")
            self._lease.handoff_to_worker(threading.get_ident())
            output_port = CoalescingAppendOnlyLeasePort(self._lease)
            if self._replay_source_data is not None:
                replay_spool = tempfile.TemporaryFile(mode="w+b")
            port = output_port if replay_spool is None else replay_spool
            writer = FSRWriter(port, limits=self._limits, integrity=self._integrity, compression=self._compression, compression_level=6)
            self._set_stage("writer_initialize")
            self._initialize_writer(writer)
            self._ready.set()
            self._set_stage("drain")
            self._drain_until_cut(writer, port)
            cut, completion = self._terminal_values()
            degraded = self._gap_count > 0 or any(lane.metrics().degraded for lane in self._lanes)
            self._set_stage("finalize_write")
            finalize_started = time.monotonic_ns()
            self._final_completion = _thaw_portable(completion)
            self._final_completion["recorder_finalization"] = {
                "schema": "fastsim-recorder-finalization/1",
                "run_id": self._manifest.get("run_id"),
                "mission_completion": self._mission_completion,
            }
            writer.finalize(
                completion=self._final_completion,
                last_record_sequence=cut,
                primary_integrity="degraded" if degraded else "complete",
                command_replayable=self._critical_streams_complete(),
            )
            if replay_spool is not None:
                from .source_merge import merge_retained_source
                from .merge_index import MergeIndexReader
                request, frames = self._replay_source_data()
                source_path = request.get("source_local_path")
                if not isinstance(source_path, str) or not source_path:
                    raise RuntimeError("Replay did not provide its resolved source artifact")
                with open(source_path, "rb") as source_port:
                    self._set_stage("source_index")
                    source_reader = MergeIndexReader(source_port, limits=self._limits)
                    self._set_stage("replay_index")
                    replay_reader = MergeIndexReader(replay_spool, limits=self._limits)
                    self._set_stage("source_merge")
                    merged = merge_retained_source(
                        source_reader, replay_reader, output_port,
                        source_sha256=request["source_fsr_sha256"], frames=frames,
                        integrity=self._integrity, compression=self._compression_policy, limits=self._limits, cancelled=lambda: self._cancelled,
                        timeline=request.get("timeline", "source"),
                        observation_overrides=self._replay_observation_overrides,
                    )
                self._manifest = _freeze_manifest(merged["manifest"])
                self._final_completion = merged["completion"]
                self._record_count = merged["record_count"]
                self._gap_count = merged["gap_count"]
                self._payload_bytes = merged["payload_bytes"]
                cut = merged["last_record_sequence"]
                degraded = False
                # merge_retained_source finalizes FSRWriter, which drains and
                # flushes output_port. No writes follow: another flush would
                # repeat the lease durability barrier on the shared filesystem.
            self._lease.close()
            self._finalize_write_elapsed_s = (time.monotonic_ns() - finalize_started) / 1_000_000_000
            write_closed = True
            with self._lock:
                self._summary = self._build_summary(
                    cut=cut,
                    degraded=degraded,
                    readback_validation_elapsed_s=0.0,
                )
            self._written.set()
            self._set_stage("wait_readback")
            readback = self._wait_for_readback()
            self._set_stage("readback_handoff")
            readback.handoff_to_worker(threading.get_ident())
            self._set_stage("readback_validation")
            validation_started = time.monotonic_ns()
            try:
                readback_port = BoundedReadbackLeasePort(readback)
                if self._integrity == "structural":
                    receipt = self._verify_finalization(read_finalization(readback_port, limits=self._limits))
                else:
                    receipt = self._verify_readback(FSRReader(readback_port, limits=self._limits))
                with self._lock:
                    self._validation_receipt = receipt
            finally:
                readback.close()
            validation_elapsed_s = (time.monotonic_ns() - validation_started) / 1_000_000_000
            with self._lock:
                self._summary = self._build_summary(
                    cut=cut,
                    degraded=degraded,
                    readback_validation_elapsed_s=validation_elapsed_s,
                )
            self._set_stage("complete")
            self._validated.set()
        except BaseException as error:
            with self._lock:
                failure_stage = self._stage
            if not write_closed:
                with suppress(BaseException):
                    self._lease.close()
            self._latch_failure(error, stage=failure_stage)
            self._ready.set()
            self._written.set()
            self._validated.set()
        finally:
            if writer is not None:
                writer.close()
            if replay_spool is not None:
                replay_spool.close()

    def _initialize_writer(self, writer: FSRWriter) -> None:
        writer.write_manifest(_thaw_portable(self._manifest))
        schemas: dict[str, Mapping[str, Any]] = {}
        for spec in self._streams.values():
            existing = schemas.get(spec.schema_id)
            if existing is not None and existing != spec.schema_document:
                raise ValueError(f"schema {spec.schema_id!r} has conflicting documents")
            if existing is None:
                writer.define_schema(spec.schema_id, _thaw_portable(spec.schema_document))
                schemas[spec.schema_id] = spec.schema_document
            writer.define_stream(
                spec.stream_id,
                spec.schema_id,
                required=spec.required,
                media_type=spec.media_type,
                payload_codec=spec.payload_codec,
                attributes=spec.attributes,
            )
        for asset in self._assets:
            writer.write_asset(
                asset.asset_id,
                media_type=asset.media_type,
                payload_codec=asset.payload_codec,
                attributes=asset.attributes,
                payload=asset.payload,
            )

    def _drain_until_cut(self, writer: FSRWriter, port: CoalescingAppendOnlyLeasePort) -> None:
        pending: list[tuple[int, int, CaptureItem | GapRecord]] = []
        pending_bytes = 0
        ordinal = 0
        max_pending_items = sum(lane.max_items for lane in self._lanes)
        max_pending_bytes = sum(lane.max_bytes for lane in self._lanes)
        batch: list[_PreparedCandidate] = []
        batch_bytes = 0
        batch_generation: int | None = None
        batch_first_sim_time: float | None = None
        batch_last_sim_time: float | None = None
        expected = writer.next_record_sequence
        while True:
            self._raise_lane_failure()
            with self._lock:
                if self._cancelled:
                    raise RuntimeError("Record worker cancelled")
                cut = self._cut
            while len(pending) < max_pending_items:
                selected_lane: BoundedLane | None = None
                selected: CaptureItem | GapRecord | None = None
                for lane in self._lanes:
                    candidate = lane.peek()
                    if candidate is not None and (
                        selected is None or _first_sequence(candidate) < _first_sequence(selected)
                    ):
                        selected = candidate
                        selected_lane = lane
                if selected_lane is None or selected is None:
                    break
                candidate_bytes = _candidate_bytes(selected)
                if pending and pending_bytes + candidate_bytes > max_pending_bytes:
                    break
                popped = selected_lane.pop()
                if popped is None:
                    continue
                sequence = _first_sequence(popped)
                heapq.heappush(pending, (sequence, ordinal, popped))
                ordinal += 1
                pending_bytes += _candidate_bytes(popped)

            candidate = None if not pending else pending[0][2]
            if candidate is None or _first_sequence(candidate) > expected:
                recovered = None
                for lane in self._lanes:
                    recovered = lane.pop_record_sequence(expected)
                    if recovered is not None:
                        break
                if recovered is not None:
                    heapq.heappush(pending, (expected, ordinal, recovered))
                    ordinal += 1
                    pending_bytes += _candidate_bytes(recovered)
                    continue
            if candidate is not None:
                first = _first_sequence(candidate)
                if first < expected:
                    raise RuntimeError(f"late or overlapping Record sequence {first}; expected {expected}")
                if first == expected:
                    heapq.heappop(pending)
                    pending_bytes -= _candidate_bytes(candidate)
                    candidate_generation, candidate_sim_time = _candidate_clock(candidate)
                    if batch and candidate_generation != batch_generation:
                        self._flush_batch(writer, port, batch)
                        batch = []
                        batch_bytes = 0
                        batch_first_sim_time = None
                        batch_last_sim_time = None
                    if not batch:
                        batch_generation = candidate_generation
                    prepared = self._prepare_candidate(candidate)
                    batch.append(prepared)
                    batch_bytes += prepared.payload_size
                    if candidate_sim_time is not None:
                        if batch_first_sim_time is None:
                            batch_first_sim_time = candidate_sim_time
                        batch_last_sim_time = candidate_sim_time
                    expected = _last_sequence(candidate) + 1
                    if self._batch_reached(
                        item_count=len(batch),
                        byte_count=batch_bytes,
                        first_sim_time=batch_first_sim_time,
                        last_sim_time=batch_last_sim_time,
                    ):
                        self._flush_batch(writer, port, batch)
                        batch = []
                        batch_bytes = 0
                        batch_generation = None
                        batch_first_sim_time = None
                        batch_last_sim_time = None
                    continue
            if cut is not None:
                if expected > cut:
                    if candidate is not None and _first_sequence(candidate) <= cut:
                        raise RuntimeError("Record queue retained content at or before terminal cut")
                    self._flush_batch(writer, port, batch)
                    return
                if candidate is None or _first_sequence(candidate) > expected:
                    raise RuntimeError(f"unexplained global Record sequence hole at {expected} before cut {cut}")
            self._wake.wait(0.05)
            self._wake.clear()

    def _batch_reached(
        self,
        *,
        item_count: int,
        byte_count: int,
        first_sim_time: float | None,
        last_sim_time: float | None,
    ) -> bool:
        duration_reached = (
            first_sim_time is not None
            and last_sim_time is not None
            and last_sim_time - first_sim_time >= self._batching.max_sim_duration_s
        )
        return item_count >= self._batching.max_items or byte_count >= self._batching.max_bytes or duration_reached

    def _flush_batch(
        self,
        writer: FSRWriter,
        port: CoalescingAppendOnlyLeasePort,
        batch: Sequence[_PreparedCandidate],
    ) -> None:
        if not batch:
            return
        started = time.monotonic_ns()
        for prepared in batch:
            self._write_prepared(writer, prepared)
        port.flush()
        self._batch_write_elapsed_ns += time.monotonic_ns() - started
        self._batch_count += 1

    def _prepare_candidate(self, candidate: CaptureItem | GapRecord) -> _PreparedCandidate:
        if isinstance(candidate, GapRecord):
            return _PreparedCandidate(candidate=candidate, payload=None, payload_size=0)
        try:
            spec = self._streams[candidate.stream_id]
        except KeyError as error:
            raise RuntimeError(f"Record item references undeclared stream {candidate.stream_id!r}") from error
        source = candidate.payload.value if isinstance(candidate.payload, ImmutableEnvelope) else candidate.payload
        payload = spec.encoder(source)
        if not isinstance(payload, bytes | memoryview):
            raise TypeError(f"encoder for {candidate.stream_id!r} must return immutable bytes-like data")
        if isinstance(payload, memoryview) and not payload.readonly:
            raise TypeError(f"encoder for {candidate.stream_id!r} returned a mutable memoryview")
        payload_size = len(payload) if isinstance(payload, bytes) else payload.nbytes
        encoded_limit = (
            candidate.estimated_size_bytes if spec.max_encoded_size_bytes is None else spec.max_encoded_size_bytes
        )
        if payload_size > encoded_limit:
            if spec.max_encoded_size_bytes is None:
                raise RuntimeError(
                    f"encoded payload for {candidate.stream_id!r} exceeded its admitted conservative byte bound"
                )
            raise RuntimeError(f"encoded payload for {candidate.stream_id!r} exceeded its declared encoded byte limit")
        return _PreparedCandidate(candidate=candidate, payload=payload, payload_size=payload_size)

    def _write_prepared(self, writer: FSRWriter, prepared: _PreparedCandidate) -> None:
        candidate = prepared.candidate
        if isinstance(candidate, GapRecord):
            writer.write_gap(candidate)
            self._gap_count += 1
            return
        payload = prepared.payload
        assert payload is not None
        writer.write_record(
            candidate.stream_id,
            record_sequence=candidate.record_sequence,
            source_sequence=candidate.source_sequence,
            generation=candidate.generation,
            tick=candidate.tick,
            sim_time_s=candidate.sim_time_s,
            attributes=_thaw_portable(candidate.attributes),
            payload=payload,
        )
        if candidate.stream_id == "run.lifecycle" and candidate.attributes.get("event_kind") == "completion_requested":
            event = json.loads(bytes(payload))
            details = event.get("details") if isinstance(event, dict) else None
            if isinstance(details, dict) and str(details.get("reason_code", "")).startswith("MISSION_"):
                run_id = event.get("run_id")
                self._mission_completion = {
                    **{
                        key: details.get(key)
                        for key in ("outcome", "reason_code", "requester_instance", "request_id", "completion_sequence")
                    },
                    "run_id": run_id,
                    "run_id_verified": isinstance(run_id, str)
                    and bool(run_id)
                    and run_id == self._manifest.get("run_id"),
                    "record_sequence": candidate.record_sequence,
                }
        self._record_count += 1
        self._payload_bytes += prepared.payload_size

    def _build_summary(
        self,
        *,
        cut: int,
        degraded: bool,
        readback_validation_elapsed_s: float,
    ) -> WriterSummary:
        lane_metrics: dict[str, Mapping[str, object]] = {}
        for lane in self._lanes:
            metrics = lane.metrics()
            lane_metrics[lane.name.value] = MappingProxyType(
                {
                    "capacity_items": lane.max_items,
                    "capacity_bytes": lane.max_bytes,
                    "depth_items": metrics.depth_items,
                    "depth_bytes": metrics.depth_bytes,
                    "high_water_items": metrics.high_water_items,
                    "high_water_bytes": metrics.high_water_bytes,
                    "enqueued": metrics.enqueued,
                    "dequeued": metrics.dequeued,
                    "lost_items": metrics.lost_items,
                    "lost_bytes": metrics.lost_bytes,
                    "failed": metrics.failed,
                    "degraded": metrics.degraded,
                }
            )
        return WriterSummary(
            last_record_sequence=cut,
            primary_integrity="degraded" if degraded else "complete",
            integrity_profile=self._integrity_profile,
            command_replayable=self._critical_streams_complete(),
            bytes_written=self._lease.bytes_written,
            record_count=self._record_count,
            gap_count=self._gap_count,
            batch_count=self._batch_count,
            payload_bytes=self._payload_bytes,
            batch_write_elapsed_s=self._batch_write_elapsed_ns / 1_000_000_000,
            finalize_write_elapsed_s=self._finalize_write_elapsed_s,
            readback_validation_elapsed_s=readback_validation_elapsed_s,
            lane_metrics=MappingProxyType(lane_metrics),
        )

    def _terminal_values(self) -> tuple[int, Mapping[str, Any]]:
        with self._lock:
            assert self._cut is not None and self._completion is not None
            return self._cut, self._completion

    def _wait_for_readback(self) -> WorkerReadbackLease:
        while True:
            with self._lock:
                if self._cancelled:
                    raise RuntimeError("Record worker cancelled before readback")
                if self._readback is not None:
                    return self._readback
            self._wake.wait(0.05)
            self._wake.clear()

    def _verify_finalization(self, evidence: Mapping[str, Any]) -> RunOutputValidationReceipt:
        summary = self.summary
        if summary is None:
            raise RuntimeError("Record writer summary is unavailable")
        footer = evidence["footer"]
        if (
            footer["semantic_cut"]["last_record_sequence"] != summary.last_record_sequence
            or footer["primary_integrity"] != summary.primary_integrity
            or footer["command_replayable"] != summary.command_replayable
            or footer["data_record_count"] != summary.record_count
            or footer["gap_count"] != summary.gap_count
            or footer["integrity_profile"] != summary.integrity_profile
            or footer["completion"] != self._final_completion
            or evidence["file_size"] != self._lease.bytes_written
        ):
            raise RuntimeError("Record readback footer differs from the writer summary")
        return RunOutputValidationReceipt(
            validator_schema="fastsim-fsr-validation/1",
            validation_profile="writer-finalization-footer",
            validated_bytes=evidence["file_size"],
            integrity="structural",
            content_sha256=None,
            footer_identity=evidence["footer_identity"],
        )

    def _verify_readback(
        self,
        reader: FSRReader,
    ) -> RunOutputValidationReceipt:
        summary = self.summary
        if summary is None:
            raise RuntimeError("Record writer summary is unavailable")
        if _freeze_manifest(reader.manifest) != self._manifest:
            raise RuntimeError("Record readback manifest differs from the written manifest")
        footer = reader.footer
        if (
            footer.last_record_sequence != summary.last_record_sequence
            or footer.primary_integrity != summary.primary_integrity
            or footer.command_replayable != summary.command_replayable
            or footer.data_record_count != summary.record_count
            or footer.gap_count != summary.gap_count
            or footer.integrity_profile != summary.integrity_profile
        ):
            raise RuntimeError("Record readback footer differs from the writer summary")
        footer_identity = encode_portable_json(
            {
                "canonical_profile": footer.canonical_profile,
                "command_replayable": footer.command_replayable,
                "completion": footer.completion,
                "content_sha256": footer.content_sha256,
                "format": footer.format,
                "index_sha256": footer.index_sha256,
                "integrity_profile": footer.integrity_profile,
                "last_record_sequence": footer.last_record_sequence,
                "primary_integrity": footer.primary_integrity,
            }
        )
        structural = footer.integrity_profile == STRUCTURAL_INTEGRITY_PROFILE
        validation_profile = {
            STRUCTURAL_INTEGRITY_PROFILE: "structural-container",
            FAST_INTEGRITY_PROFILE: "frame-and-file-sha256",
            STRONG_INTEGRITY_PROFILE: "strong-inventory-and-file-sha256",
        }[footer.integrity_profile]
        return RunOutputValidationReceipt(
            validator_schema="fastsim-fsr-validation/1",
            validation_profile=validation_profile,
            validated_bytes=reader.file_size,
            integrity="structural" if structural else "sha256",
            content_sha256=None if structural else reader.file_sha256,
            footer_identity=f"sha256:{hashlib.sha256(footer_identity).hexdigest()}",
        )

    def _critical_streams_complete(self) -> bool:
        # FSRWriter rejects every gap targeting a required stream before finalization.
        return self._replay_source_data is None

    def _raise_lane_failure(self) -> None:
        for lane in self._lanes:
            failure = lane.failure
            if failure is not None:
                raise failure

    def _set_stage(self, stage: str) -> None:
        with self._lock:
            self._stage = stage

    def _latch_failure(self, error: BaseException, *, stage: str) -> None:
        message = str(error).strip() or type(error).__name__
        with self._lock:
            if self._failure is None:
                self._failure = WorkerFailure(type(error).__name__.upper(), message[:4096])
                self._failure_stage = stage
                self._stage = "failed"


def _first_sequence(value: CaptureItem | GapRecord) -> int:
    return value.record_sequence if isinstance(value, CaptureItem) else value.first_record_sequence


def _last_sequence(value: CaptureItem | GapRecord) -> int:
    return value.record_sequence if isinstance(value, CaptureItem) else value.last_record_sequence


def _candidate_bytes(value: CaptureItem | GapRecord) -> int:
    return value.estimated_size_bytes if isinstance(value, CaptureItem) else value.byte_count


def _candidate_clock(value: CaptureItem | GapRecord) -> tuple[int, float | None]:
    if isinstance(value, CaptureItem):
        return value.generation, value.sim_time_s
    return value.generation, None


def _freeze_manifest(value: Mapping[str, Any]) -> Mapping[str, Any]:
    def freeze(item: object) -> Any:
        if item is None or type(item) in {bool, int, float, str}:
            return item
        if isinstance(item, bytes):
            return item
        if isinstance(item, Mapping):
            result: dict[str, Any] = {}
            for key, nested in item.items():
                if type(key) is not str:
                    raise TypeError("manifest keys must be exact strings")
                result[key] = freeze(nested)
            return MappingProxyType(result)
        if isinstance(item, list | tuple):
            return tuple(freeze(nested) for nested in item)
        raise TypeError("manifest must be deeply portable")

    frozen = freeze(value)
    assert isinstance(frozen, Mapping)
    return frozen


def _thaw_portable(value: Mapping[str, Any]) -> dict[str, Any]:
    def thaw(item: object) -> Any:
        if item is None or type(item) in {bool, int, float, str, bytes}:
            return item
        if isinstance(item, Mapping):
            return {key: thaw(nested) for key, nested in item.items()}
        if isinstance(item, tuple):
            return [thaw(nested) for nested in item]
        raise TypeError("frozen portable metadata contains a non-portable value")

    return {key: thaw(item) for key, item in value.items()}


__all__ = ("RecordWorker", "WriterSummary")
