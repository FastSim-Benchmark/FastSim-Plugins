"""Checkpoint lineage and continuous terminal-branch projection for FSR."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, replace
from typing import Any

from .errors import FSRFormatError
from .model import RecordRef
from .reader import FSRReader
from .typed import FSRTypedReader

_LIFECYCLE_STREAM_ID = "run.lifecycle"
_CREATED = "checkpoint_created"
_RESTORED = "checkpoint_restored"


@dataclass(frozen=True, slots=True)
class FSRBranchSegment:
    """One retained global record range and its continuous clock offset."""

    first_record_sequence: int
    last_record_sequence: int
    tick_offset: int = 0
    sim_time_offset_s: float = 0.0
    clock_generation: int | None = None

    def __post_init__(self) -> None:
        if (
            type(self.first_record_sequence) is not int
            or type(self.last_record_sequence) is not int
            or self.first_record_sequence <= 0
            or self.last_record_sequence < self.first_record_sequence
        ):
            raise ValueError("FSR branch segment record range is invalid")
        if type(self.tick_offset) is not int:
            raise TypeError("FSR branch segment tick_offset must be an exact integer")
        if not math.isfinite(self.sim_time_offset_s):
            raise ValueError("FSR branch segment sim_time_offset_s must be finite")
        if self.clock_generation is not None and (
            type(self.clock_generation) is not int or self.clock_generation <= 0
        ):
            raise ValueError("FSR branch segment clock_generation must be positive or None")

    def contains(self, record_sequence: int) -> bool:
        return self.first_record_sequence <= record_sequence <= self.last_record_sequence


@dataclass(frozen=True, slots=True)
class FSRTerminalBranch:
    """The branch ending at the Run's terminal outcome.

    Failed attempts remain in the FSR container; this view only selects and
    retimes the ancestry that led to the final outcome.
    """

    segments: tuple[FSRBranchSegment, ...]
    restore_count: int
    external_root_count: int

    def contains(self, record_sequence: int) -> bool:
        if type(record_sequence) is not int or record_sequence <= 0:
            return False
        return self._segment(record_sequence) is not None

    def project(self, ref: RecordRef, *, source_sequence: int | None = None) -> RecordRef:
        segment = self._segment(ref.record_sequence)
        if segment is None:
            raise ValueError("record is outside the FSR terminal branch")
        same_clock = segment.clock_generation is None or segment.clock_generation == ref.generation
        tick = ref.tick - (segment.tick_offset if same_clock else 0)
        sim_time = None if ref.sim_time_s is None else ref.sim_time_s - (
            segment.sim_time_offset_s if same_clock else 0.0
        )
        if tick < 0 or (sim_time is not None and sim_time < -1.0e-9):
            raise FSRFormatError("checkpoint branch clock projection became negative")
        return replace(
            ref,
            source_sequence=ref.source_sequence if source_sequence is None else source_sequence,
            tick=max(0, tick),
            sim_time_s=None if sim_time is None else max(0.0, sim_time),
        )

    def _segment(self, record_sequence: int) -> FSRBranchSegment | None:
        for segment in self.segments:
            if segment.contains(record_sequence):
                return segment
        return None


@dataclass(frozen=True, slots=True)
class _CheckpointNode:
    checkpoint_id: str
    capture_record_sequence: int
    source_generation: int
    source_tick: int
    source_sim_time_s: float
    lineage: tuple[FSRBranchSegment, ...]


def resolve_terminal_branch(reader: FSRReader) -> FSRTerminalBranch:
    """Resolve checkpoint DAG ancestry without copying any record payload."""

    if not isinstance(reader, FSRReader):
        raise TypeError("terminal branch resolution requires an FSRReader")
    last = reader.footer.last_record_sequence
    if last == 0:
        return FSRTerminalBranch((), 0, 0)
    if _LIFECYCLE_STREAM_ID not in reader.streams:
        return FSRTerminalBranch((FSRBranchSegment(1, last),), 0, 0)

    typed = FSRTypedReader.from_validated_reader(reader)
    lifecycle = []
    for ref in reader.iter_records(_LIFECYCLE_STREAM_ID):
        if reader.validation_scope == "finalized":
            # Record publishes the exact lifecycle kind in the envelope. Read
            # payloads only for checkpoint events; legacy missing tags fall back.
            attributes = reader.read_metadata(ref).get("attributes", {})
            event_kind = attributes.get("event_kind")
            if isinstance(event_kind, str) and event_kind not in {_CREATED, _RESTORED}:
                continue
        decoded = typed.read(ref).decoded
        if not isinstance(decoded, Mapping) or decoded.get("event_kind") not in {_CREATED, _RESTORED}:
            continue
        details = decoded.get("details")
        if not isinstance(details, Mapping):
            raise FSRFormatError("checkpoint lifecycle record has no details mapping")
        lifecycle.append((ref, decoded["event_kind"], details))

    closed: tuple[FSRBranchSegment, ...] = ()
    active_start = 1
    active_tick_offset = 0
    active_time_offset = 0.0
    active_clock_generation: int | None = None
    nodes_by_sequence: dict[int, _CheckpointNode] = {}
    nodes_by_id: dict[str, _CheckpointNode] = {}
    restores = 0
    external_roots = 0

    for ref, kind, details in lifecycle:
        sequence = ref.record_sequence
        if sequence < active_start:
            raise FSRFormatError("checkpoint lifecycle sequence moved behind its active branch")
        if kind == _CREATED:
            checkpoint_id = _text(details.get("checkpoint_id"), "checkpoint_id")
            source_tick = _nonnegative_int(details.get("source_tick"), "checkpoint source_tick")
            source_time = _nonnegative_float(
                details.get("source_sim_time_s"),
                "checkpoint source_sim_time_s",
            )
            lineage = _append_segment(
                closed,
                active_start,
                sequence,
                active_tick_offset,
                active_time_offset,
                active_clock_generation,
            )
            node = _CheckpointNode(checkpoint_id, sequence, ref.generation, source_tick, source_time, lineage)
            previous = nodes_by_id.get(checkpoint_id)
            if previous is not None and previous != node:
                raise FSRFormatError("checkpoint_id was reused for a different lifecycle node")
            nodes_by_id[checkpoint_id] = node
            nodes_by_sequence[sequence] = node
            continue

        restores += 1
        checkpoint_id = _text(details.get("checkpoint_id"), "checkpoint_id")
        capture_sequence = details.get("checkpoint_capture_record_sequence")
        external = details.get("external_root")
        if type(external) is not bool:
            raise FSRFormatError("checkpoint restore external_root must be boolean")
        initial_commit = details.get("initial_commit", False)
        if type(initial_commit) is not bool:
            raise FSRFormatError("checkpoint restore initial_commit must be boolean")
        restore_tick = ref.tick
        restore_time = 0.0 if ref.sim_time_s is None else ref.sim_time_s
        if external:
            external_roots += 1
            if initial_commit:
                # Startup restore happens inside backend prepare, before tick-zero
                # WorldState/Observation commit.  Earlier records in this FSR
                # therefore already describe the restored root and must remain.
                continue
            closed = ()
            active_start = sequence + 1
            active_tick_offset = restore_tick
            active_time_offset = restore_time
            active_clock_generation = ref.generation
            continue
        if type(capture_sequence) is not int or capture_sequence <= 0:
            raise FSRFormatError("local checkpoint restore has no capture record sequence")
        restored_node = nodes_by_sequence.get(capture_sequence)
        if restored_node is None or restored_node.checkpoint_id != checkpoint_id:
            raise FSRFormatError("checkpoint restore references an unknown local capture")
        closed = restored_node.lineage
        active_start = sequence + 1
        projected_tick = restored_node.source_tick - int(
            _offset_at(restored_node.lineage, capture_sequence, generation=restored_node.source_generation, tick=True)
        )
        projected_time = restored_node.source_sim_time_s - float(
            _offset_at(restored_node.lineage, capture_sequence, generation=restored_node.source_generation, tick=False)
        )
        active_tick_offset = restore_tick - projected_tick
        active_time_offset = restore_time - projected_time
        active_clock_generation = ref.generation

    segments = _append_segment(
        closed,
        active_start,
        last,
        active_tick_offset,
        active_time_offset,
        active_clock_generation,
    )
    return FSRTerminalBranch(segments, restores, external_roots)


def _append_segment(
    segments: tuple[FSRBranchSegment, ...],
    first: int,
    last: int,
    tick_offset: int,
    time_offset: float,
    clock_generation: int | None = None,
) -> tuple[FSRBranchSegment, ...]:
    if first > last:
        return segments
    candidate = FSRBranchSegment(first, last, tick_offset, time_offset, clock_generation)
    if segments:
        previous = segments[-1]
        if (
            previous.last_record_sequence + 1 == first
            and previous.tick_offset == tick_offset
            and previous.clock_generation == clock_generation
            and math.isclose(previous.sim_time_offset_s, time_offset, rel_tol=0.0, abs_tol=1.0e-12)
        ):
            return (*segments[:-1], replace(previous, last_record_sequence=last))
    return (*segments, candidate)


def _offset_at(segments: tuple[FSRBranchSegment, ...], sequence: int, *, generation: int, tick: bool) -> int | float:
    for segment in segments:
        if segment.contains(sequence):
            if segment.clock_generation is not None and segment.clock_generation != generation:
                return 0
            return segment.tick_offset if tick else segment.sim_time_offset_s
    raise FSRFormatError("checkpoint capture is outside its recorded lineage")


def _text(value: Any, label: str) -> str:
    if type(value) is not str or not value or len(value) > 256:
        raise FSRFormatError(f"{label} is invalid")
    return value


def _nonnegative_int(value: Any, label: str) -> int:
    if type(value) is not int or value < 0:
        raise FSRFormatError(f"{label} is invalid")
    return value


def _nonnegative_float(value: Any, label: str) -> float:
    if type(value) not in {int, float}:
        raise FSRFormatError(f"{label} is invalid")
    try:
        result = float(value)
    except OverflowError as exc:
        raise FSRFormatError(f"{label} is invalid") from exc
    if not math.isfinite(result) or result < 0.0:
        raise FSRFormatError(f"{label} is invalid")
    return result


__all__ = ("FSRBranchSegment", "FSRTerminalBranch", "resolve_terminal_branch")
