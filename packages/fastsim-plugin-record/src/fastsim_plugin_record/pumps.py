"""Bounded service pumps from scoped subscriptions into Record lanes."""

from __future__ import annotations

import math
import threading
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any, Protocol, cast

from fastsim_recording_format import GapRecord

from .lanes import BoundedLane
from .model import CaptureItem, ImmutableEnvelope, PublishStatus
from .streams import (
    CONTROL_APPLIED_STREAM_ID,
    CONTROL_AUTHORED_STREAM_ID,
    CONTROL_EVENT_STREAM_ID,
    CONTROL_REJECTED_STREAM_ID,
    CONTROL_RESULT_STREAM_ID,
    CONTROL_SUBMITTED_STREAM_ID,
    LIFECYCLE_STREAM_ID,
    OBSERVATION_NUMERIC_STREAM_ID,
    PLUGIN_EVENT_STREAM_ID,
)

SOURCE_LIFECYCLE = "lifecycle"
SOURCE_CONTROL = "control"
SOURCE_EVENTS = "events"
SOURCE_OBSERVATIONS = "observations"


class Subscription(Protocol):
    @property
    def closed(self) -> bool: ...

    def get(self, timeout: float | None = None) -> object: ...

    def close(self) -> None: ...


@dataclass(frozen=True, slots=True)
class TerminalSemanticCut:
    last_record_sequence: int
    last_lifecycle_sequence: int
    last_control_audit_sequence: int
    last_plugin_event_sequence: int
    last_observation_sequence: int

    def __post_init__(self) -> None:
        for name in self.__dataclass_fields__:
            value = getattr(self, name)
            minimum = 1 if name == "last_record_sequence" else 0
            if type(value) is not int or value < minimum:
                raise ValueError(f"TerminalSemanticCut.{name} is invalid")

    def source_target(self, source: str) -> int:
        return {
            SOURCE_LIFECYCLE: self.last_lifecycle_sequence,
            SOURCE_CONTROL: self.last_control_audit_sequence,
            SOURCE_EVENTS: self.last_plugin_event_sequence,
            SOURCE_OBSERVATIONS: self.last_observation_sequence,
        }[source]


@dataclass(frozen=True, slots=True)
class PumpEmission:
    capture: CaptureItem | GapRecord
    source: str
    source_sequence: int
    terminal_cut: TerminalSemanticCut | None = None

    def __post_init__(self) -> None:
        if self.source not in {SOURCE_LIFECYCLE, SOURCE_CONTROL, SOURCE_EVENTS, SOURCE_OBSERVATIONS}:
            raise ValueError("PumpEmission source is invalid")
        if type(self.source_sequence) is not int or self.source_sequence < 1:
            raise ValueError("PumpEmission source_sequence must be positive")


class FailureLatch:
    def __init__(self) -> None:
        self._error: BaseException | None = None
        self._event = threading.Event()
        self._lock = threading.Lock()

    @property
    def error(self) -> BaseException | None:
        with self._lock:
            return self._error

    def fail(self, error: BaseException) -> None:
        with self._lock:
            if self._error is None:
                self._error = error
        self._event.set()


class TerminalCutTracker:
    def __init__(self) -> None:
        self._latest = {
            SOURCE_LIFECYCLE: 0,
            SOURCE_CONTROL: 0,
            SOURCE_EVENTS: 0,
            SOURCE_OBSERVATIONS: 0,
        }
        self._cut: TerminalSemanticCut | None = None
        self._ready = threading.Event()
        self._lock = threading.Lock()

    @property
    def cut(self) -> TerminalSemanticCut | None:
        with self._lock:
            return self._cut

    def report(self, source: str, sequence: int) -> None:
        with self._lock:
            previous = self._latest[source]
            if sequence != previous + 1:
                raise RuntimeError(f"{source} source sequence {sequence} does not follow {previous}")
            cut = self._cut
            if cut is not None and sequence > cut.source_target(source):
                raise RuntimeError(f"{source} source advanced beyond TerminalSemanticCut")
            self._latest[source] = sequence
            self._update_ready_locked()

    def publish_cut(self, cut: TerminalSemanticCut) -> None:
        with self._lock:
            if self._cut is not None:
                if self._cut != cut:
                    raise RuntimeError("TerminalSemanticCut changed after publication")
                return
            for source in self._latest:
                if self._latest[source] > cut.source_target(source):
                    raise RuntimeError(f"TerminalSemanticCut is behind consumed {source} source")
            self._cut = cut
            self._update_ready_locked()

    def source_complete(self, source: str) -> bool:
        with self._lock:
            return self._cut is not None and self._latest[source] == self._cut.source_target(source)

    def wait_ready(self, timeout: float) -> bool:
        return self._ready.wait(timeout)

    def _update_ready_locked(self) -> None:
        if self._cut is not None and all(
            self._latest[source] == self._cut.source_target(source) for source in self._latest
        ):
            self._ready.set()


class CapturePump:
    """A service thread that performs validation and non-waiting lane admission only."""

    def __init__(
        self,
        *,
        name: str,
        source: str,
        subscription: Subscription,
        translate: Callable[[object], PumpEmission],
        lane_for: Callable[[str], BoundedLane],
        tracker: TerminalCutTracker,
        failures: FailureLatch,
        notify_writer: Callable[[], None],
    ) -> None:
        self._source = source
        self._subscription = subscription
        self._translate = translate
        self._lane_for = lane_for
        self._tracker = tracker
        self._failures = failures
        self._notify_writer = notify_writer
        self._closed = threading.Event()
        self._started = False
        self._thread = threading.Thread(target=self._run, name=name, daemon=False)

    def start(self) -> None:
        self._thread.start()
        self._started = True

    def close(self) -> None:
        if self._closed.is_set():
            return
        self._closed.set()
        self._subscription.close()

    def join(self, timeout: float | None = None) -> None:
        if self._started:
            self._thread.join(timeout)

    @property
    def is_alive(self) -> bool:
        return self._thread.is_alive()

    @property
    def thread_identity(self) -> int | None:
        return self._thread.ident

    def _run(self) -> None:
        try:
            if self._tracker.source_complete(self._source):
                return
            while not self._closed.is_set():
                try:
                    raw = self._subscription.get(0.05)
                except TimeoutError:
                    continue
                emission = self._translate(raw)
                if emission.source != self._source:
                    raise RuntimeError("subscription translator changed its source identity")
                if isinstance(emission.capture, GapRecord):
                    raise RuntimeError(f"required {self._source} source exposed an upstream gap")
                lane = self._lane_for(emission.capture.stream_id)
                status = lane.try_publish(emission.capture)
                if status not in {PublishStatus.ACCEPTED, PublishStatus.DROPPED, PublishStatus.DEGRADED}:
                    raise RuntimeError(f"Record {lane.name.value} lane rejected {self._source}: {status.value}")
                self._tracker.report(self._source, emission.source_sequence)
                if emission.terminal_cut is not None:
                    if self._source != SOURCE_LIFECYCLE:
                        raise RuntimeError("TerminalSemanticCut may appear only in run.lifecycle")
                    self._tracker.publish_cut(emission.terminal_cut)
                self._notify_writer()
                if self._tracker.source_complete(self._source):
                    return
        except BaseException as error:
            if not self._closed.is_set():
                self._failures.fail(error)
                self._notify_writer()


class ControlTranslator:
    def __init__(self) -> None:
        self._stream_sequences: dict[str, int] = {}

    def __call__(self, value: object) -> PumpEmission:
        if isinstance(value, PumpEmission):
            return value
        kind_value = getattr(value, "kind", None)
        kind = getattr(kind_value, "value", kind_value)
        if type(kind) is not str:
            raise RuntimeError("control.audit emitted a non-string item kind")
        stream_id = {
            "submitted": CONTROL_SUBMITTED_STREAM_ID,
            "submission_rejected": CONTROL_REJECTED_STREAM_ID,
            "chunk_accepted": CONTROL_AUTHORED_STREAM_ID,
            "control_event": CONTROL_EVENT_STREAM_ID,
            "applied_frame": CONTROL_APPLIED_STREAM_ID,
            "chunk_result": CONTROL_RESULT_STREAM_ID,
        }.get(kind)
        if stream_id is None:
            raise RuntimeError("control.audit emitted an unknown item kind")
        record_sequence = _positive(getattr(value, "record_sequence", None), "control record_sequence")
        audit_sequence = _positive(getattr(value, "sequence", None), "control sequence")
        generation = _nonnegative(getattr(value, "generation", None), "control generation")
        tick = _optional_nonnegative(getattr(value, "sim_tick", None))
        sim_time = _optional_nonnegative_float(getattr(value, "sim_time_s", None))
        estimated = _positive(getattr(value, "estimated_size_bytes", None), "control estimated_size_bytes")
        source_sequence = self._stream_sequences.get(stream_id, 0) + 1
        self._stream_sequences[stream_id] = source_sequence
        capture = CaptureItem(
            stream_id=stream_id,
            record_sequence=record_sequence,
            source_sequence=source_sequence,
            generation=generation,
            tick=0 if tick is None else tick,
            sim_time_s=0.0 if sim_time is None else sim_time,
            payload=ImmutableEnvelope(cast(Any, value).payload),
            estimated_size_bytes=estimated,
            attributes={
                "audit_kind": str(kind),
                "audit_schema_version": str(getattr(value, "schema_version", "fastsim-control-audit/1")),
                "audit_sequence": audit_sequence,
            },
        )
        return PumpEmission(capture, SOURCE_CONTROL, audit_sequence)


@dataclass(frozen=True, slots=True)
class SelectedObservationEnvelope:
    run_id: str
    generation: int
    sim_tick: int
    sim_time_s: float
    source_sequence: int
    schema_version: str
    values: tuple[tuple[str, object], ...]
    barrier: bool


class ObservationTranslator:
    def __init__(self, selected_channels: frozenset[str]) -> None:
        self._selected_channels = selected_channels
        self._stream_sequence = 0

    def __call__(self, value: object) -> PumpEmission:
        if isinstance(value, PumpEmission):
            return value
        record_sequence = _positive(getattr(value, "record_sequence", None), "observation record_sequence")
        source_sequence = _positive(getattr(value, "sequence", None), "observation sequence")
        generation = _positive(getattr(value, "generation", None), "observation generation")
        values = getattr(value, "values", None)
        barrier = values is None
        selected: tuple[tuple[str, object], ...]
        if barrier:
            selected = ()
            tick = 0
            sim_time = 0.0
        else:
            if not isinstance(values, Mapping):
                raise RuntimeError("observation snapshot values must be an immutable mapping")
            selected = tuple((key, values[key]) for key in sorted(values) if key in self._selected_channels)
            tick = _nonnegative(getattr(value, "sim_tick", None), "observation tick")
            sim_time = _optional_nonnegative_float(getattr(value, "sim_time_s", None)) or 0.0
        envelope = SelectedObservationEnvelope(
            run_id=str(getattr(value, "run_id", "")),
            generation=generation,
            sim_tick=tick,
            sim_time_s=sim_time,
            source_sequence=source_sequence,
            schema_version=str(getattr(value, "schema_version", "")),
            values=selected,
            barrier=barrier,
        )
        self._stream_sequence += 1
        estimate = min(
            67_108_864,
            max(4096, 4096 + sum(_observation_value_bound(item) for _, item in selected)),
        )
        capture = CaptureItem(
            OBSERVATION_NUMERIC_STREAM_ID,
            record_sequence,
            self._stream_sequence,
            generation,
            tick,
            sim_time,
            ImmutableEnvelope(envelope),
            estimate,
            {"barrier": barrier},
        )
        return PumpEmission(capture, SOURCE_OBSERVATIONS, source_sequence)


def translate_lifecycle(value: object) -> PumpEmission:
    if isinstance(value, PumpEmission):
        return value
    record_sequence = _positive(getattr(value, "record_sequence", None), "lifecycle record_sequence")
    source_sequence = _positive(getattr(value, "lifecycle_sequence", None), "lifecycle sequence")
    committed = getattr(value, "committed", None)
    generation, tick, sim_time = _clock(committed)
    event_kind = getattr(value, "event_kind", None)
    terminal = None
    if event_kind == "terminal_semantic_cut":
        details = getattr(value, "details", None)
        if not isinstance(details, Mapping):
            raise RuntimeError("TerminalSemanticCut lifecycle details must be a mapping")
        terminal = TerminalSemanticCut(
            last_record_sequence=_positive(details.get("last_record_sequence"), "cut last_record_sequence"),
            last_lifecycle_sequence=_nonnegative(
                details.get("last_lifecycle_sequence"), "cut last_lifecycle_sequence"
            ),
            last_control_audit_sequence=_nonnegative(
                details.get("last_control_audit_sequence"), "cut last_control_audit_sequence"
            ),
            last_plugin_event_sequence=_nonnegative(
                details.get("last_plugin_event_sequence"), "cut last_plugin_event_sequence"
            ),
            last_observation_sequence=_nonnegative(
                details.get("last_observation_sequence"), "cut last_observation_sequence"
            ),
        )
    capture = CaptureItem(
        LIFECYCLE_STREAM_ID,
        record_sequence,
        source_sequence,
        generation,
        tick,
        sim_time,
        ImmutableEnvelope(value),
        1_048_576,
        {"event_kind": str(event_kind)},
    )
    return PumpEmission(capture, SOURCE_LIFECYCLE, source_sequence, terminal)


def translate_event(value: object) -> PumpEmission:
    if isinstance(value, PumpEmission):
        return value
    record_sequence = _positive(getattr(value, "record_sequence", None), "event record_sequence")
    source_sequence = _positive(getattr(value, "journal_sequence", None), "event journal_sequence")
    generation, tick, sim_time = _clock(getattr(value, "committed", None))
    capture = CaptureItem(
        PLUGIN_EVENT_STREAM_ID,
        record_sequence,
        source_sequence,
        generation,
        tick,
        sim_time,
        ImmutableEnvelope(value),
        1_048_576,
        {"topic": str(getattr(value, "qualified_topic", "unknown"))},
    )
    return PumpEmission(capture, SOURCE_EVENTS, source_sequence)


def _clock(committed: object) -> tuple[int, int, float]:
    if committed is None:
        return 0, 0, 0.0
    return (
        _nonnegative(getattr(committed, "generation", None), "committed generation"),
        _nonnegative(getattr(committed, "sim_tick", None), "committed tick"),
        _optional_nonnegative_float(getattr(committed, "sim_time_s", None)) or 0.0,
    )


def _observation_value_bound(sample: object) -> int:
    value = getattr(sample, "value", None)
    if value is None:
        return 1024
    raw = getattr(value, "nbytes", None)
    if type(raw) is int and raw >= 0:
        return 2048 + ((raw + 2) // 3) * 4
    if isinstance(value, bytes):
        return 2048 + ((len(value) + 2) // 3) * 4
    return 8192


def _positive(value: object, label: str) -> int:
    if type(value) is not int or value < 1:
        raise RuntimeError(f"{label} must be a positive exact integer")
    return value


def _nonnegative(value: object, label: str) -> int:
    if type(value) is not int or value < 0:
        raise RuntimeError(f"{label} must be a non-negative exact integer")
    return value


def _optional_nonnegative(value: object) -> int | None:
    if value is None:
        return None
    return _nonnegative(value, "optional tick")


def _optional_nonnegative_float(value: object) -> float | None:
    if value is None:
        return None
    if (
        not isinstance(value, int | float)
        or isinstance(value, bool)
        or not math.isfinite(float(value))
        or float(value) < 0.0
    ):
        raise RuntimeError("optional simulation time must be non-negative")
    return float(value)


__all__ = (
    "SOURCE_CONTROL",
    "SOURCE_EVENTS",
    "SOURCE_LIFECYCLE",
    "SOURCE_OBSERVATIONS",
    "CapturePump",
    "ControlTranslator",
    "FailureLatch",
    "ObservationTranslator",
    "PumpEmission",
    "Subscription",
    "TerminalCutTracker",
    "TerminalSemanticCut",
    "translate_event",
    "translate_lifecycle",
)
