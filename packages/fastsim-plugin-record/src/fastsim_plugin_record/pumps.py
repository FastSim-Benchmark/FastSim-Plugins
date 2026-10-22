"""Bounded service pumps from scoped subscriptions into Record lanes."""

from __future__ import annotations

import math
import threading
from collections.abc import Callable, Mapping
from dataclasses import dataclass, replace
from types import MappingProxyType
from typing import Any, Protocol, cast

from fastsim.api.recording import TerminalSemanticCut
from fastsim.plan import thaw
from fastsim_recording_format import FSRGeometryTransform, FSRGeometryTransformSnapshot, GapRecord

from .channels import (
    CalibrationProfile,
    ObservationCapturePlan,
    ObservationChannelConfigurationError,
    ObservationChannelRoute,
    calibration_profile,
)
from .diagnostics import FailureDiagnostic, exception_mapping, portable_diagnostic
from .lanes import BoundedLane
from .model import CaptureItem, ImmutableEnvelope, PublishStatus, RenderStateCapture
from .streams import (
    CONTROL_APPLIED_STREAM_ID,
    CONTROL_AUTHORED_STREAM_ID,
    CONTROL_EVENT_STREAM_ID,
    CONTROL_REJECTED_STREAM_ID,
    CONTROL_RESULT_STREAM_ID,
    CONTROL_SUBMITTED_STREAM_ID,
    FLUID_EMISSION_STREAM_ID,
    LIFECYCLE_STREAM_ID,
    OBSERVATION_NUMERIC_STREAM_ID,
    PLUGIN_EVENT_STREAM_ID,
    RENDER_STATE_CADENCE_SCHEMA_ID,
    RENDER_STATE_CADENCE_STREAM_ID,
    RENDER_STATE_STREAM_ID,
)

SOURCE_LIFECYCLE = "lifecycle"
SOURCE_CONTROL = "control"
SOURCE_EVENTS = "events"
SOURCE_OBSERVATIONS = "observations"
SOURCE_MEDIA = "media"
SOURCE_FLUID = "fluid"
SOURCE_RENDER_STATE = "render_state"
OBSERVATION_CHANNEL_ENVELOPE_SCHEMA = "fastsim.observation-channel-envelope/v2"
OBSERVATION_CHANNEL_BARRIER_SCHEMA = "fastsim.observation-channel-generation-barrier/v2"


class Subscription(Protocol):
    @property
    def closed(self) -> bool: ...

    def get(self, timeout: float | None = None) -> object: ...

    def close(self) -> None: ...


@dataclass(frozen=True, slots=True)
class PumpEmission:
    capture: CaptureItem | GapRecord
    source: str
    source_sequence: int
    terminal_cut: TerminalSemanticCut | None = None

    def __post_init__(self) -> None:
        if self.source not in {
            SOURCE_LIFECYCLE,
            SOURCE_CONTROL,
            SOURCE_EVENTS,
            SOURCE_OBSERVATIONS,
            SOURCE_MEDIA,
            SOURCE_FLUID,
            SOURCE_RENDER_STATE,
        }:
            raise ValueError("PumpEmission source is invalid")
        if type(self.source_sequence) is not int or self.source_sequence < 1:
            raise ValueError("PumpEmission source_sequence must be positive")


class FailureLatch:
    def __init__(self) -> None:
        self._error: BaseException | None = None
        self._diagnostic: FailureDiagnostic | None = None
        self._event = threading.Event()
        self._lock = threading.Lock()

    @property
    def error(self) -> BaseException | None:
        with self._lock:
            return self._error

    @property
    def diagnostic(self) -> FailureDiagnostic | None:
        with self._lock:
            return self._diagnostic

    def fail(
        self,
        error: BaseException,
        *,
        stage: str = "unknown",
        source: str | None = None,
        lane: str | None = None,
    ) -> None:
        with self._lock:
            if self._error is None:
                self._error = error
                self._diagnostic = FailureDiagnostic.from_error(
                    error,
                    stage=stage,
                    source=source,
                    lane=lane,
                )
        self._event.set()


class ReplayProvenanceTracker:
    """Latch authenticated Replay source provenance for the output FSR footer."""

    def __init__(self, manifest: Mapping[str, Any]) -> None:
        plugins = manifest.get("plugins", ())
        self._instances = frozenset(
            item.get("instance")
            for item in plugins
            if isinstance(item, Mapping)
            and item.get("identity") == "plugin://fastsim/replay"
            and type(item.get("instance")) is str
        )
        self._value: Mapping[str, str] | None = None
        self._merge_request: dict[str, Any] | None = None
        self._prepared_seen = False
        self._frame_maps: list[dict[str, Any]] = []
        self._lock = threading.Lock()

    def observe(self, value: object) -> None:
        topic = getattr(value, "local_topic", None)
        if topic not in {"prepared", "frame_applied"}:
            return
        if getattr(value, "publisher_instance", None) not in self._instances:
            return
        payload = getattr(value, "payload", None)
        if topic == "frame_applied":
            if not isinstance(payload, Mapping) or payload.get("schema") != "fastsim-replay-frame-map/1":
                raise RuntimeError("invalid Replay frame mapping")
            with self._lock:
                if self._merge_request is not None:
                    self._frame_maps.append(thaw(payload))
            return
        with self._lock:
            self._prepared_seen = True
        if not isinstance(payload, Mapping) or payload.get("schema") != "fastsim-replay-provenance/1":
            return
        mode = payload.get("mode")
        source_sha256 = payload.get("source_fsr_sha256")
        if mode not in {"render", "resimulate"} or not _sha256(source_sha256):
            raise RuntimeError("Replay prepared event contains invalid source provenance")
        selected = MappingProxyType(
            {
                "mode": cast(str, mode),
                "schema": "fastsim-replay-provenance/1",
                "source_fsr_sha256": cast(str, source_sha256),
            }
        )
        with self._lock:
            if self._value is not None and self._value != selected:
                raise RuntimeError("Replay source provenance changed within one recording")
            self._value = selected
            if payload.get("source_data") == "retained_frames":
                self._merge_request = dict(payload)

    @property
    def prepared_seen(self):
        with self._lock:
            return self._prepared_seen

    @property
    def has_replay(self):
        return bool(self._instances)

    @property
    def source_data_enabled(self):
        with self._lock:
            return self._merge_request is not None

    def merge_request(self):
        with self._lock:
            if self._merge_request is None:
                raise RuntimeError("Record replay_source_data requires Replay render.source_data=retained_frames")
            return dict(self._merge_request), list(self._frame_maps)

    @property
    def value(self) -> Mapping[str, str] | None:
        with self._lock:
            return self._value


class EventTranslator:
    def __init__(self, provenance: ReplayProvenanceTracker) -> None:
        self._provenance = provenance

    def __call__(self, value: object) -> PumpEmission:
        self._provenance.observe(value)
        return translate_event(value)


class TerminalCutTracker:
    def __init__(self) -> None:
        self._latest = {
            SOURCE_LIFECYCLE: 0,
            SOURCE_CONTROL: 0,
            SOURCE_EVENTS: 0,
            SOURCE_OBSERVATIONS: 0,
            SOURCE_MEDIA: 0,
        }
        self._cut: TerminalSemanticCut | None = None
        self._ready = threading.Event()
        self._lock = threading.Lock()

    def enable_fluid(self) -> None:
        """Add the optional fluid source before any pump can publish."""

        with self._lock:
            if self._cut is not None or SOURCE_FLUID in self._latest:
                raise RuntimeError("fluid source must be enabled exactly once before the terminal cut")
            self._latest[SOURCE_FLUID] = 0

    def enable_render_state(self) -> None:
        """Add the optional render-state source before any pump can publish."""

        with self._lock:
            if self._cut is not None or SOURCE_RENDER_STATE in self._latest:
                raise RuntimeError("render-state source must be enabled exactly once before the terminal cut")
            self._latest[SOURCE_RENDER_STATE] = 0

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
            if cut is not None and sequence > _cut_source_target(cut, source):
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
                if self._latest[source] > _cut_source_target(cut, source):
                    raise RuntimeError(f"TerminalSemanticCut is behind consumed {source} source")
            self._cut = cut
            self._update_ready_locked()

    def source_complete(self, source: str) -> bool:
        with self._lock:
            return self._cut is not None and self._latest[source] == _cut_source_target(self._cut, source)

    def wait_ready(self, timeout: float) -> bool:
        return self._ready.wait(timeout)

    def diagnostics(self) -> Mapping[str, object]:
        with self._lock:
            cut = self._cut
            return {
                "latest_source_sequences": dict(self._latest),
                "ready": self._ready.is_set(),
                "terminal_cut": (
                    None
                    if cut is None
                    else {
                        "run_id": cut.run_id,
                        "record_sequence": cut.record_sequence,
                        "lifecycle_sequence": cut.lifecycle_sequence,
                        "control_audit_sequence": cut.control_audit_sequence,
                        "plugin_event_sequence": cut.plugin_event_sequence,
                        "observation_sequence": cut.observation_sequence,
                        "media_sequence": getattr(cut, "media_sequence", 0),
                        "fluid_audit_sequence": getattr(cut, "fluid_audit_sequence", 0),
                        "render_state_sequence": getattr(cut, "render_state_sequence", 0),
                    }
                ),
            }

    def _update_ready_locked(self) -> None:
        if self._cut is not None and all(
            self._latest[source] == _cut_source_target(self._cut, source) for source in self._latest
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
        capacity_items: int | None = None,
        max_item_bytes: int | None = None,
    ) -> None:
        self._source = source
        self._subscription = subscription
        self._translate = translate
        self._lane_for = lane_for
        self._tracker = tracker
        self._failures = failures
        self._notify_writer = notify_writer
        self._capacity_items = capacity_items
        self._max_item_bytes = max_item_bytes
        self._closed = threading.Event()
        self._started = False
        self._state_lock = threading.Lock()
        self._exit_reason = "not_started"
        self._exit_failure: FailureDiagnostic | None = None
        self._thread = threading.Thread(target=self._run, name=name, daemon=False)

    def start(self) -> None:
        with self._state_lock:
            self._exit_reason = "running"
        self._thread.start()
        self._started = True

    def close(self) -> None:
        if self._closed.is_set():
            return
        self._closed.set()
        with self._state_lock:
            if self._exit_reason == "not_started":
                self._exit_reason = "closed_before_start"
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

    def diagnostics(self) -> Mapping[str, object]:
        with self._state_lock:
            exit_reason = self._exit_reason
            exit_failure = self._exit_failure
        subscription = self._subscription
        closed = _subscription_attribute(subscription, "closed", coerce_bool=True)
        dropped = _subscription_attribute(subscription, "dropped")
        dropped_items = _subscription_attribute(subscription, "dropped_items")
        dropped_bytes = _subscription_attribute(subscription, "dropped_bytes")
        queued_items = _subscription_attribute(subscription, "queued_items")
        if dropped is None:
            dropped = dropped_items
        subscription_diagnostics = {
            "capacity_items": self._capacity_items,
            "max_item_bytes": self._max_item_bytes,
            "closed": closed,
            "dropped": dropped,
            "dropped_items": dropped_items,
            "dropped_bytes": dropped_bytes,
        }
        if queued_items is not None:
            subscription_diagnostics["queued_items"] = queued_items
        return {
            "source": self._source,
            "thread_alive": self.is_alive,
            "thread_identity": self.thread_identity,
            "exit_reason": exit_reason,
            "exit_failure": None if exit_failure is None else exit_failure.to_mapping(),
            "subscription": subscription_diagnostics,
        }

    def _run(self) -> None:
        lane_name: str | None = None
        stage = "tracker.source_complete"
        try:
            if self._tracker.source_complete(self._source):
                self._set_exit("terminal_cut_complete")
                return
            while not self._closed.is_set():
                lane_name = None
                stage = "subscription.get"
                try:
                    raw = self._subscription.get(0.05)
                except TimeoutError:
                    continue
                stage = "translate"
                emission = self._translate(raw)
                if emission.source != self._source:
                    raise RuntimeError("subscription translator changed its source identity")
                stage = "lane.resolve"
                lane = self._lane_for(emission.capture.stream_id)
                lane_name = lane.name.value
                stage = "lane.publish"
                status = (
                    lane.try_publish_gap(emission.capture)
                    if isinstance(emission.capture, GapRecord)
                    else lane.try_publish(emission.capture)
                )
                if status not in {PublishStatus.ACCEPTED, PublishStatus.DROPPED, PublishStatus.DEGRADED}:
                    lane_failure = lane.failure
                    if lane_failure is not None:
                        raise lane_failure
                    raise RuntimeError(f"Record {lane.name.value} lane rejected {self._source}: {status.value}")
                stage = "tracker.report"
                self._tracker.report(self._source, emission.source_sequence)
                if emission.terminal_cut is not None:
                    stage = "tracker.publish_cut"
                    if self._source != SOURCE_LIFECYCLE:
                        raise RuntimeError("TerminalSemanticCut may appear only in run.lifecycle")
                    self._tracker.publish_cut(emission.terminal_cut)
                stage = "writer.notify"
                self._notify_writer()
                stage = "tracker.source_complete"
                if self._tracker.source_complete(self._source):
                    self._set_exit("terminal_cut_complete")
                    return
            self._set_exit("closed_by_owner")
        except BaseException as error:
            if self._closed.is_set():
                self._set_exit("closed_by_owner")
                return
            diagnostic = FailureDiagnostic.from_error(
                error,
                stage=stage,
                source=self._source,
                lane=lane_name,
            )
            self._set_exit("failed", diagnostic)
            self._failures.fail(
                error,
                stage=stage,
                source=self._source,
                lane=lane_name,
            )
            self._notify_writer()

    def _set_exit(self, reason: str, failure: FailureDiagnostic | None = None) -> None:
        with self._state_lock:
            self._exit_reason = reason
            self._exit_failure = failure


class ControlTranslator:
    def __init__(self) -> None:
        self._stream_sequences: dict[str, int] = {}
        self._written_deformable_topologies: dict[str, object] = {}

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
        publication = tuple(
            getattr(value, name, None)
            for name in ("publication_generation", "publication_sim_tick", "publication_sim_time_s")
        )
        has_publication = any(item is not None for item in publication)
        if has_publication:
            if any(item is None for item in publication):
                raise RuntimeError("control audit publication clock must contain all three fields")
            publication_generation = _positive(publication[0], "control publication generation")
            publication_tick = _nonnegative(publication[1], "control publication tick")
            publication_time = _optional_nonnegative_float(publication[2])
        # Command Replay schedules authored controls using the outer source clock.
        # Results and rejections use publication clocks consistently per stream.
        if has_publication and kind in {"chunk_result", "submission_rejected"}:
            record_generation = publication_generation
            record_tick = publication_tick
            record_time = publication_time
            clock_source = "publication"
        else:
            if tick is None or sim_time is None:
                raise RuntimeError("control audit requires a publication clock when its source clock is absent")
            record_generation, record_tick, record_time = generation, tick, sim_time
            clock_source = "legacy_source"
        assert record_time is not None
        estimated = _positive(getattr(value, "estimated_size_bytes", None), "control estimated_size_bytes")
        source_sequence = self._stream_sequences.get(stream_id, 0) + 1
        self._stream_sequences[stream_id] = source_sequence
        capture = CaptureItem(
            stream_id=stream_id,
            record_sequence=record_sequence,
            source_sequence=source_sequence,
            generation=record_generation,
            tick=record_tick,
            sim_time_s=record_time,
            payload=ImmutableEnvelope(cast(Any, value).payload),
            estimated_size_bytes=estimated,
            attributes={
                "audit_kind": str(kind),
                "audit_schema_version": str(getattr(value, "schema_version", "fastsim-control-audit/1")),
                "audit_sequence": audit_sequence,
                "record_clock_source": clock_source,
                "audit_source_generation": generation,
                "audit_source_sim_tick": tick,
                "audit_source_sim_time_s": sim_time,
            },
        )
        return PumpEmission(capture, SOURCE_CONTROL, audit_sequence)


class FluidTranslator:
    """Retain one Core fluid batch envelope for worker-side portable encoding."""

    def __call__(self, value: object) -> PumpEmission:
        if isinstance(value, PumpEmission):
            return value
        record_sequence = _positive(getattr(value, "record_sequence", None), "fluid record_sequence")
        audit_sequence = _positive(getattr(value, "sequence", None), "fluid sequence")
        generation = _nonnegative(getattr(value, "generation", None), "fluid generation")
        tick = _nonnegative(getattr(value, "sim_tick", None), "fluid tick")
        sim_time = _optional_nonnegative_float(getattr(value, "sim_time_s", None))
        if sim_time is None:
            raise RuntimeError("fluid simulation time is unavailable")
        estimated = _positive(
            getattr(value, "estimated_size_bytes", None),
            "fluid estimated_size_bytes",
        )
        payload = getattr(value, "payload", None)
        capture = CaptureItem(
            stream_id=FLUID_EMISSION_STREAM_ID,
            record_sequence=record_sequence,
            source_sequence=audit_sequence,
            generation=generation,
            tick=tick,
            sim_time_s=sim_time,
            payload=ImmutableEnvelope(payload),
            estimated_size_bytes=estimated,
            attributes={
                "audit_schema_version": str(getattr(value, "schema_version", "")),
                "estimated_size_bytes": estimated,
            },
        )
        return PumpEmission(capture, SOURCE_FLUID, audit_sequence)


class _SimulationTimeSchedule:
    """Select the first callback on each deadline, without accumulating lateness."""

    def __init__(self, *, enabled: bool, rate_hz: float) -> None:
        if not math.isfinite(rate_hz) or rate_hz <= 0.0:
            raise ValueError("capture rate_hz must be finite and positive")
        self._enabled = enabled
        self._period = 1.0 / rate_hz
        self._generation: int | None = None
        self._previous_time = 0.0
        self._next_index = 1

    def due(self, generation: int, sim_time: float) -> bool:
        if not self._enabled:
            return False
        tolerance = max(1e-12, self._period * 1e-9, 4.0 * math.ulp(sim_time))
        next_index = math.floor((sim_time + tolerance) / self._period) + 1
        if generation != self._generation or sim_time < self._previous_time:
            self._generation = generation
            self._previous_time = sim_time
            self._next_index = next_index
            return True
        if sim_time == self._previous_time:
            return False
        self._previous_time = sim_time
        if sim_time + tolerance < self._next_index * self._period:
            return False
        # A forward jump yields one current sample. Missed history is unavailable;
        # the next deadline stays on the original grid instead of drifting.
        self._next_index = max(self._next_index + 1, next_index)
        return True


@dataclass(frozen=True, slots=True)
class _EmptyRenderStateFrame:
    articulations: tuple[object, ...] = ()
    rigids: tuple[object, ...] = ()
    particle_fluids: tuple[object, ...] = ()


@dataclass(frozen=True, slots=True)
class _RenderStateCadence:
    run_id: str
    generation: int
    sim_tick: int
    sim_time_s: float
    capture_sequence: int
    reason: str = "not_due"
    schema: str = RENDER_STATE_CADENCE_SCHEMA_ID


class RenderStateTranslator:
    """Select independently due payload portions from the shared Core capture source."""

    def __init__(
        self,
        *,
        geometry_ids: tuple[str, ...] | None = None,
        world_frame_id: str | None = None,
        render_state_enabled: bool,
        render_state_rate_hz: float,
        geometry_enabled: bool,
        geometry_rate_hz: float,
    ) -> None:
        if geometry_enabled and (geometry_ids is None or world_frame_id is None):
            raise ValueError("enabled geometry capture requires an admitted geometry selection and world frame")
        self._geometry_ids = geometry_ids
        self._world_frame_id = world_frame_id
        self._render_schedule = _SimulationTimeSchedule(enabled=render_state_enabled, rate_hz=render_state_rate_hz)
        self._geometry_schedule = _SimulationTimeSchedule(enabled=geometry_enabled, rate_hz=geometry_rate_hz)
        self._stream_sequences: dict[str, int] = {}
        self._written_deformable_topologies: dict[str, object] = {}

    def __call__(self, value: object) -> PumpEmission:
        if isinstance(value, PumpEmission):
            return value
        record_sequence = _positive(
            getattr(value, "record_sequence", None),
            "render-state record_sequence",
        )
        source_sequence = _positive(getattr(value, "sequence", None), "render-state sequence")
        generation = _positive(getattr(value, "generation", None), "render-state generation")
        tick = _nonnegative(getattr(value, "sim_tick", None), "render-state tick")
        sim_time = _optional_nonnegative_float(getattr(value, "sim_time_s", None))
        if sim_time is None:
            raise RuntimeError("render-state simulation time is unavailable")
        schema_version = getattr(value, "schema_version", None)
        if schema_version != "fastsim-recorded-render-state/1":
            raise RuntimeError("render-state envelope has an incompatible schema_version")
        render_estimated = _positive(
            getattr(value, "estimated_size_bytes", None),
            "render-state estimated_size_bytes",
        )
        render_due = self._render_schedule.due(generation, sim_time)
        geometry_due = self._geometry_schedule.due(generation, sim_time)
        estimated = render_estimated if render_due else 256
        geometry_transforms = None
        if geometry_due:
            states = getattr(value, "geometry_states", None)
            if states is None:
                raise RuntimeError("due geometry capture is absent from the committed render-state frame")
            selected = {state.geometry_id: state for state in states}
            assert self._geometry_ids is not None and self._world_frame_id is not None
            if not set(self._geometry_ids).issubset(selected):
                raise RuntimeError("committed render-state geometry does not close the recording selection")
            geometry_transforms = FSRGeometryTransformSnapshot(
                run_id=str(getattr(value, "run_id", "")), generation=generation,
                sim_tick=tick, sim_time_s=sim_time, sequence=source_sequence,
                world_frame_id=self._world_frame_id, transform_revision=source_sequence,
                transforms=tuple(FSRGeometryTransform(
                    geometry_id, selected[geometry_id].position_m, selected[geometry_id].orientation_xyzw,
                ) for geometry_id in self._geometry_ids),
            )
            estimated += len(geometry_transforms.transforms) * 96
        stream_id = RENDER_STATE_STREAM_ID
        if render_due and getattr(value, "deformable_topologies", ()):
            fresh = []
            for topology in value.deformable_topologies:
                previous = self._written_deformable_topologies.get(topology.entity_id)
                if previous is not None and previous != topology:
                    raise RuntimeError("deformable topology changed during recording")
                if previous is None:
                    fresh.append(topology)
                    self._written_deformable_topologies[topology.entity_id] = topology
            value = replace(value, deformable_topologies=tuple(fresh))
        if render_due or geometry_due:
            payload = ImmutableEnvelope(
                RenderStateCapture(value if render_due else _EmptyRenderStateFrame(), geometry_transforms)
            )
        else:
            # Core has already assigned a global record sequence. Preserve it as
            # accounting, without a duplicate sample, a required-stream gap, or a
            # hole that would prevent terminal finalization.
            stream_id = RENDER_STATE_CADENCE_STREAM_ID
            payload = ImmutableEnvelope(
                _RenderStateCadence(str(getattr(value, "run_id", "")), generation, tick, sim_time, source_sequence)
            )
        stream_sequence = self._stream_sequences.get(stream_id, 0) + 1
        self._stream_sequences[stream_id] = stream_sequence
        attributes = {
            "audit_schema_version": schema_version,
            "estimated_size_bytes": estimated,
        }
        if stream_sequence != source_sequence:
            attributes["capture_sequence"] = source_sequence
        capture = CaptureItem(
            stream_id=stream_id,
            record_sequence=record_sequence,
            source_sequence=stream_sequence,
            generation=generation,
            tick=tick,
            sim_time_s=sim_time,
            payload=payload,
            estimated_size_bytes=estimated,
            attributes=attributes,
        )
        return PumpEmission(capture, SOURCE_RENDER_STATE, source_sequence)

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


@dataclass(frozen=True, slots=True)
class SelectedObservationChannelEnvelope:
    run_id: str
    generation: int
    sim_tick: int
    sim_time_s: float
    observation_sequence: int | None
    channel_sequence: int
    capture_sequence: int
    captured_monotonic_ns: int
    schema_version: str
    channel: str | None
    values: tuple[tuple[str, object], ...]
    barrier: bool
    previous_generation: int | None = None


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


class ObservationChannelTranslator:
    """Route one Core-stamped channel item without encoding or local downsampling."""

    def __init__(self, plan: ObservationCapturePlan) -> None:
        if not isinstance(plan, ObservationCapturePlan) or not plan.enabled:
            raise ValueError("ObservationChannelTranslator requires a non-empty capture plan")
        self._routes = plan.routes
        self._stream_sequences: dict[str, int] = {}
        self._written_deformable_topologies: dict[str, object] = {}
        self._generation: int | None = None
        self._last_tick: int | None = None
        self._generation_requires_manifest_calibration = True
        self._camera_calibrations: dict[str, dict[str, _CameraCalibrationFact]] = {}
        self._pending_camera_digests: dict[str, tuple[int, str]] = {}

    def __call__(self, value: object) -> PumpEmission:
        if isinstance(value, PumpEmission):
            return value
        if getattr(value, "sample", None) is None:
            return self._barrier(value)
        record_sequence = _positive(getattr(value, "record_sequence", None), "channel record_sequence")
        channel_sequence = _positive(getattr(value, "channel_sequence", None), "channel sequence")
        capture_sequence = _positive(getattr(value, "capture_sequence", None), "channel capture sequence")
        schema_version = str(getattr(value, "schema_version", ""))
        if schema_version != OBSERVATION_CHANNEL_ENVELOPE_SCHEMA:
            raise RuntimeError(
                f"channel envelope schema {schema_version!r} is not {OBSERVATION_CHANNEL_ENVELOPE_SCHEMA!r}"
            )
        generation = _positive(getattr(value, "generation", None), "channel generation")
        self._accept_generation(generation)
        tick = _nonnegative(getattr(value, "sim_tick", None), "channel tick")
        self._accept_tick(tick)
        sim_time = _optional_nonnegative_float(getattr(value, "sim_time_s", None))
        if sim_time is None:
            raise RuntimeError("channel simulation time is unavailable")
        sample = cast(Any, value).sample
        channel = _sample_channel(sample)
        try:
            route = self._routes[channel]
        except KeyError as error:
            raise RuntimeError(f"observation channel feed exposed unselected channel {channel!r}") from error
        _validate_channel_sample(value, sample, route)
        stream_sequence = self._next_stream_sequence(route.stream_id)
        estimated = _channel_estimated_size(sample, route)
        attributes: dict[str, object] = {
            "captured_monotonic_ns": _positive(
                getattr(value, "captured_monotonic_ns", None),
                "channel captured_monotonic_ns",
            ),
            "channel": channel,
            "channel_sequence": channel_sequence,
            "capture_sequence": capture_sequence,
            "observation_sequence": _positive(
                getattr(value, "sequence", None),
                "channel observation sequence",
            ),
            "source_schema_version": schema_version,
        }
        if route.camera_name is not None:
            calibration_digest = _sample_calibration_digest(sample)
            attributes["calibration_digest"] = calibration_digest
            attributes["camera"] = route.camera_name
            attributes["camera_role"] = str(route.camera_role)
            if getattr(sample, "value", None) is None:
                if route.required:
                    raise RuntimeError(f"required camera channel {channel!r} has no value")
                gap = GapRecord(
                    stream_id=route.stream_id,
                    reason="sample_unavailable",
                    first_record_sequence=record_sequence,
                    last_record_sequence=record_sequence,
                    first_source_sequence=stream_sequence,
                    last_source_sequence=stream_sequence,
                    generation=generation,
                    first_tick=tick,
                    last_tick=tick,
                    item_count=1,
                    byte_count=estimated,
                )
                return PumpEmission(gap, SOURCE_OBSERVATIONS, capture_sequence)
            if route.camera_role == "intrinsics":
                profile = self._declare_camera_calibration(
                    route,
                    sample,
                    calibration_digest,
                    generation=generation,
                    tick=tick,
                )
                attributes["calibration"] = dict(profile)
                attributes["calibration_declaration"] = True
            elif route.camera_role == "rgb":
                self._reference_camera_calibration(route, calibration_digest, tick=tick)
            else:
                self._reference_camera_calibration(route, calibration_digest, tick=tick)
            payload: bytes | ImmutableEnvelope = ImmutableEnvelope(value)
        else:
            envelope = SelectedObservationChannelEnvelope(
                run_id=str(getattr(value, "run_id", "")),
                generation=generation,
                sim_tick=tick,
                sim_time_s=sim_time,
                observation_sequence=_positive(
                    getattr(value, "sequence", None),
                    "channel observation sequence",
                ),
                channel_sequence=channel_sequence,
                capture_sequence=capture_sequence,
                captured_monotonic_ns=_positive(
                    getattr(value, "captured_monotonic_ns", None),
                    "channel captured_monotonic_ns",
                ),
                schema_version=schema_version,
                channel=channel,
                values=((channel, sample),),
                barrier=False,
            )
            payload = ImmutableEnvelope(envelope)
        capture = CaptureItem(
            stream_id=route.stream_id,
            record_sequence=record_sequence,
            source_sequence=stream_sequence,
            generation=generation,
            tick=tick,
            sim_time_s=sim_time,
            payload=payload,
            estimated_size_bytes=estimated,
            attributes=attributes,
        )
        return PumpEmission(capture, SOURCE_OBSERVATIONS, capture_sequence)

    def _barrier(self, value: object) -> PumpEmission:
        previous = _positive(getattr(value, "previous_generation", None), "channel barrier previous_generation")
        generation = _positive(getattr(value, "generation", None), "channel barrier generation")
        if generation != previous + 1:
            raise RuntimeError("channel barrier generations are not consecutive")
        if self._generation is not None and previous != self._generation:
            raise RuntimeError("channel barrier previous_generation differs from the active generation")
        self.validate_terminal()
        self._generation = generation
        self._last_tick = None
        self._generation_requires_manifest_calibration = False
        self._camera_calibrations.clear()
        self._pending_camera_digests.clear()
        record_sequence = _positive(
            getattr(value, "record_sequence", None),
            "channel barrier record_sequence",
        )
        channel_sequence = _positive(
            getattr(value, "channel_sequence", None),
            "channel barrier sequence",
        )
        capture_sequence = _positive(
            getattr(value, "capture_sequence", None),
            "channel barrier capture sequence",
        )
        schema_version = str(getattr(value, "schema_version", ""))
        if schema_version != OBSERVATION_CHANNEL_BARRIER_SCHEMA:
            raise RuntimeError(
                f"channel barrier schema {schema_version!r} is not {OBSERVATION_CHANNEL_BARRIER_SCHEMA!r}"
            )
        stream_sequence = self._next_stream_sequence(OBSERVATION_NUMERIC_STREAM_ID)
        envelope = SelectedObservationChannelEnvelope(
            run_id=str(getattr(value, "run_id", "")),
            generation=generation,
            sim_tick=0,
            sim_time_s=0.0,
            observation_sequence=None,
            channel_sequence=channel_sequence,
            capture_sequence=capture_sequence,
            captured_monotonic_ns=_positive(
                getattr(value, "captured_monotonic_ns", None),
                "channel barrier captured_monotonic_ns",
            ),
            schema_version=schema_version,
            channel=None,
            values=(),
            barrier=True,
            previous_generation=previous,
        )
        capture = CaptureItem(
            stream_id=OBSERVATION_NUMERIC_STREAM_ID,
            record_sequence=record_sequence,
            source_sequence=stream_sequence,
            generation=generation,
            tick=0,
            sim_time_s=0.0,
            payload=ImmutableEnvelope(envelope),
            estimated_size_bytes=4096,
            attributes={
                "barrier": True,
                "channel_sequence": channel_sequence,
                "capture_sequence": capture_sequence,
                "previous_generation": previous,
            },
        )
        return PumpEmission(capture, SOURCE_OBSERVATIONS, capture_sequence)

    def _next_stream_sequence(self, stream_id: str) -> int:
        sequence = self._stream_sequences.get(stream_id, 0) + 1
        self._stream_sequences[stream_id] = sequence
        return sequence

    def validate_terminal(self) -> None:
        unresolved = {
            camera: {"tick": tick, "calibration_digest": digest}
            for camera, (tick, digest) in sorted(self._pending_camera_digests.items())
        }
        if unresolved:
            raise RuntimeError(f"camera calibration references were never declared by intrinsics: {unresolved!r}")


    def _accept_generation(self, generation: int) -> None:
        if self._generation is None:
            self._generation = generation
            return
        if generation != self._generation:
            raise RuntimeError("camera observation generation changed without a generation barrier")

    def _accept_tick(self, tick: int) -> None:
        if self._last_tick is not None and tick < self._last_tick:
            raise RuntimeError("camera observation tick moved backwards within one generation")
        expired = {
            camera: digest
            for camera, (pending_tick, digest) in self._pending_camera_digests.items()
            if pending_tick < tick
        }
        if expired:
            raise RuntimeError(
                f"camera calibration references crossed a committed tick before intrinsics declared them: {expired!r}"
            )
        self._last_tick = tick

    def _declare_camera_calibration(
        self,
        route: ObservationChannelRoute,
        sample: object,
        digest: str,
        *,
        generation: int,
        tick: int,
    ) -> CalibrationProfile:
        camera = _camera_name(route)
        profile = _sample_calibration_profile(sample, route)
        intrinsics = _intrinsics_values(sample)
        declared_intrinsics = dict(profile).get("intrinsics")
        if declared_intrinsics is not None and declared_intrinsics != intrinsics:
            raise RuntimeError("camera intrinsics payload differs from calibration provenance")
        pending = self._pending_camera_digests.get(camera)
        if pending is not None and pending != (tick, digest):
            raise RuntimeError(
                f"camera {camera!r} intrinsics calibration_digest {digest!r} differs from "
                f"the same-tick pending digest {pending[1]!r}"
            )
        declared = self._camera_calibrations.setdefault(camera, {})
        fact = _CameraCalibrationFact(profile=profile, intrinsics=intrinsics)
        previous = declared.get(digest)
        if previous is not None:
            if previous != fact:
                raise RuntimeError(
                    f"camera {camera!r} calibration_digest {digest!r} identifies different calibration facts"
                )
            return profile
        if not declared:
            if tick != 0:
                raise RuntimeError(f"camera {camera!r} initial intrinsics must be declared at generation tick 0")
            if self._generation_requires_manifest_calibration and (
                digest != route.initial_calibration_digest or profile != route.initial_calibration_profile
            ):
                raise RuntimeError(
                    f"camera {camera!r} generation {generation} initial intrinsics differ from the Manifest descriptor"
                )
        declared[digest] = fact
        self._pending_camera_digests.pop(camera, None)
        return profile

    def _reference_camera_calibration(self, route: ObservationChannelRoute, digest: str, *, tick: int) -> None:
        camera = _camera_name(route)
        if digest in self._camera_calibrations.get(camera, {}):
            return
        pending = self._pending_camera_digests.get(camera)
        if pending is None:
            self._pending_camera_digests[camera] = (tick, digest)
            return
        if pending != (tick, digest):
            raise RuntimeError(
                f"camera {camera!r} has conflicting unresolved calibration references "
                f"{pending!r} and {(tick, digest)!r}"
            )


class MediaTranslator:
    """Route backend-encoded JPEG frames directly into the matching FSR streams."""

    def __init__(self, plan: ObservationCapturePlan, descriptors: tuple[object, ...]) -> None:
        if not isinstance(plan, ObservationCapturePlan) or not plan.encoded_media_channels:
            raise ValueError("MediaTranslator requires an encoded media capture plan")
        self._routes = {channel: plan.routes[channel] for channel in sorted(plan.encoded_media_channels)}
        self._descriptors: dict[str, object] = {}
        for descriptor in descriptors:
            channel = getattr(descriptor, "source_channel", None)
            if type(channel) is not str or channel not in self._routes or channel in self._descriptors:
                raise RuntimeError("media grant descriptors differ from the encoded capture plan")
            route = self._routes[channel]
            if route.camera_role != "rgb":
                raise RuntimeError("encoded media demand must route only camera RGB channels")
            if (
                getattr(descriptor, "encoding", None) != "jpeg"
                or getattr(descriptor, "media_type", None) != "image/jpeg"
                or getattr(descriptor, "calibration_digest", None) != route.initial_calibration_digest
            ):
                raise RuntimeError("media descriptor differs from the locked camera stream contract")
            self._descriptors[channel] = descriptor
        if frozenset(self._descriptors) != plan.encoded_media_channels:
            raise RuntimeError("media grant does not cover the exact encoded capture plan")
        self._stream_sequences: dict[str, int] = {}
        self._written_deformable_topologies: dict[str, object] = {}

    def __call__(self, value: object) -> PumpEmission:
        channel_descriptor = getattr(value, "descriptor", None)
        channel = getattr(channel_descriptor, "source_channel", None)
        if type(channel) is not str or channel not in self._routes:
            raise RuntimeError("media feed exposed an unselected source channel")
        if channel_descriptor != self._descriptors[channel]:
            raise RuntimeError("media frame descriptor changed after prepare")
        payload = getattr(value, "payload", None)
        if type(payload) is not bytes or not payload.startswith(b"\xff\xd8\xff") or not payload.endswith(b"\xff\xd9"):
            raise RuntimeError("media feed exposed an invalid immutable JPEG payload")
        record_sequence = _positive(getattr(value, "record_sequence", None), "media record_sequence")
        media_sequence = _positive(getattr(value, "media_sequence", None), "media sequence")
        generation = _positive(getattr(value, "generation", None), "media generation")
        tick = _nonnegative(getattr(value, "sim_tick", None), "media tick")
        sim_time = _optional_nonnegative_float(getattr(value, "sim_time_s", None))
        if sim_time is None:
            raise RuntimeError("media simulation time is unavailable")
        route = self._routes[channel]
        stream_sequence = self._stream_sequences.get(route.stream_id, 0) + 1
        self._stream_sequences[route.stream_id] = stream_sequence
        capture = CaptureItem(
            stream_id=route.stream_id,
            record_sequence=record_sequence,
            source_sequence=stream_sequence,
            generation=generation,
            tick=tick,
            sim_time_s=sim_time,
            payload=payload,
            estimated_size_bytes=len(payload) + 2048,
            attributes={
                "camera": str(route.camera_name),
                "camera_role": "rgb",
                "calibration_digest": str(route.initial_calibration_digest),
                "captured_monotonic_ns": _positive(
                    getattr(value, "captured_monotonic_ns", None),
                    "media captured_monotonic_ns",
                ),
                "channel": channel,
                "media_sequence": media_sequence,
                "source_schema_version": str(getattr(value, "schema", "")),
            },
        )
        return PumpEmission(capture, SOURCE_MEDIA, media_sequence)


@dataclass(frozen=True, slots=True)
class _CameraCalibrationFact:
    profile: CalibrationProfile
    intrinsics: tuple[float, ...]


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
        run_id = str(getattr(value, "run_id", ""))
        cut_record_sequence = _nonnegative(details.get("last_record_sequence"), "cut last_record_sequence")
        lifecycle_sequence = _nonnegative(
            details.get("last_lifecycle_sequence"), "cut last_lifecycle_sequence"
        )
        control_audit_sequence = _nonnegative(
            details.get("last_control_audit_sequence"), "cut last_control_audit_sequence"
        )
        plugin_event_sequence = _nonnegative(
            details.get("last_plugin_event_sequence"), "cut last_plugin_event_sequence"
        )
        observation_sequence = _nonnegative(
            details.get("last_observation_sequence"), "cut last_observation_sequence"
        )
        media_sequence = _nonnegative(details.get("last_media_sequence", 0), "cut last_media_sequence")
        fluid_audit_sequence = _nonnegative(
            details.get("last_fluid_audit_sequence", 0),
            "cut last_fluid_audit_sequence",
        )
        render_state_sequence = _nonnegative(
            details.get("last_render_state_sequence", 0),
            "cut last_render_state_sequence",
        )
        try:
            terminal = TerminalSemanticCut(
                run_id=run_id,
                record_sequence=cut_record_sequence,
                lifecycle_sequence=lifecycle_sequence,
                control_audit_sequence=control_audit_sequence,
                plugin_event_sequence=plugin_event_sequence,
                observation_sequence=observation_sequence,
                media_sequence=media_sequence,
                fluid_audit_sequence=fluid_audit_sequence,
                render_state_sequence=render_state_sequence,
            )
        except TypeError:
            if render_state_sequence != 0:
                raise RuntimeError("FastSim Core lacks the required render-state terminal fence") from None
            try:
                terminal = TerminalSemanticCut(
                    run_id=run_id,
                    record_sequence=cut_record_sequence,
                    lifecycle_sequence=lifecycle_sequence,
                    control_audit_sequence=control_audit_sequence,
                    plugin_event_sequence=plugin_event_sequence,
                    observation_sequence=observation_sequence,
                    media_sequence=media_sequence,
                    fluid_audit_sequence=fluid_audit_sequence,
                )
            except TypeError:
                if fluid_audit_sequence != 0:
                    raise RuntimeError("FastSim Core lacks the required fluid terminal fence") from None
                terminal = TerminalSemanticCut(
                    run_id=run_id,
                    record_sequence=cut_record_sequence,
                    lifecycle_sequence=lifecycle_sequence,
                    control_audit_sequence=control_audit_sequence,
                    plugin_event_sequence=plugin_event_sequence,
                    observation_sequence=observation_sequence,
                )
    capture = CaptureItem(
        LIFECYCLE_STREAM_ID,
        record_sequence,
        source_sequence,
        generation,
        tick,
        sim_time,
        ImmutableEnvelope(value),
        _portable_envelope_size(value),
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
        _portable_envelope_size(value),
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


def _portable_envelope_size(value: object) -> int:
    """Use the producer's one-time size fact without serializing on a pump thread."""

    estimated = getattr(value, "estimated_size_bytes", None)
    if estimated is None:
        # FastSim Core releases before the size fact used the public 1 MiB item
        # ceiling. Keep that safe fallback so Record remains backward compatible.
        return 1_048_576
    return _positive(estimated, "portable envelope estimated_size_bytes")


def _cut_source_target(cut: TerminalSemanticCut, source: str) -> int:
    targets: Mapping[str, int] = {
        SOURCE_LIFECYCLE: cut.lifecycle_sequence,
        SOURCE_CONTROL: cut.control_audit_sequence,
        SOURCE_EVENTS: cut.plugin_event_sequence,
        SOURCE_OBSERVATIONS: cut.observation_sequence,
        SOURCE_MEDIA: getattr(cut, "media_sequence", 0),
        SOURCE_FLUID: getattr(cut, "fluid_audit_sequence", 0),
        SOURCE_RENDER_STATE: getattr(cut, "render_state_sequence", 0),
    }
    return targets[source]


def _subscription_attribute(subscription: object, name: str, *, coerce_bool: bool = False) -> object:
    try:
        value = getattr(subscription, name, None)
        return bool(value) if coerce_bool else portable_diagnostic(value)
    except BaseException as error:
        return {"unavailable": exception_mapping(error)}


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


def _sample_channel(sample: object) -> str:
    key = getattr(sample, "key", None)
    channel = getattr(key, "value", key)
    if type(channel) is not str or not channel:
        raise RuntimeError("observation channel sample has no exact channel key")
    return channel


def _validate_channel_sample(
    envelope: object,
    sample: object,
    route: ObservationChannelRoute,
) -> None:
    expected = {
        "dtype": route.dtype,
        "frame": route.frame,
        "schema": route.schema,
        "shape": route.shape,
        "unit": route.unit,
    }
    for field, required in expected.items():
        observed = getattr(sample, field, None)
        if field == "shape" and isinstance(observed, tuple | list):
            observed = tuple(observed)
        if observed != required:
            raise RuntimeError(
                f"observation channel {route.channel!r} sample {field} {observed!r} differs from {required!r}"
            )
    entity = getattr(getattr(sample, "entity_id", None), "value", getattr(sample, "entity_id", None))
    if entity != route.entity_id:
        raise RuntimeError(
            f"observation channel {route.channel!r} sample entity_id {entity!r} differs from {route.entity_id!r}"
        )
    envelope_values = (
        getattr(envelope, "run_id", None),
        getattr(envelope, "generation", None),
        getattr(envelope, "sim_tick", None),
        getattr(envelope, "sim_time_s", None),
        getattr(envelope, "sequence", None),
        getattr(envelope, "captured_monotonic_ns", None),
    )
    sample_values = (
        getattr(sample, "run_id", None),
        getattr(sample, "generation", None),
        getattr(sample, "sim_tick", None),
        getattr(sample, "sim_time_s", None),
        getattr(sample, "sequence", None),
        getattr(sample, "captured_monotonic_ns", None),
    )
    if envelope_values != sample_values:
        raise RuntimeError(f"observation channel {route.channel!r} sample has a cross-envelope stamp")


def _channel_estimated_size(sample: object, route: ObservationChannelRoute) -> int:
    if route.camera_role == "rgb":
        value = getattr(sample, "value", None)
        size = getattr(value, "nbytes", None)
        if type(size) is not int:
            try:
                size = memoryview(cast(Any, value)).nbytes
            except TypeError:
                size = _shape_byte_count(route.shape, route.dtype)
        expected = _shape_byte_count(route.shape, route.dtype)
        if value is not None and size != expected:
            raise RuntimeError(f"camera channel {route.channel!r} buffer contains {size} bytes; expected {expected}")
        if size > 67_108_864:
            raise RuntimeError(f"camera channel {route.channel!r} exceeds the 64 MiB item cap")
        return size
    if route.camera_name is not None:
        return _shape_byte_count(route.shape, route.dtype)
    return min(67_108_864, max(4096, 4096 + _observation_value_bound(sample)))


def _shape_byte_count(shape: tuple[int, ...], dtype: str) -> int:
    item_size = {"uint8": 1, "float64": 8}.get(dtype)
    if item_size is None:
        raise RuntimeError(f"observation dtype {dtype!r} has no bounded Record item size")
    result = item_size
    for dimension in shape:
        result *= dimension
    return result


def _sample_calibration_digest(sample: object) -> str:
    provenance = getattr(sample, "provenance", None)
    if not isinstance(provenance, Mapping):
        raise RuntimeError("camera observation sample has no calibration provenance")
    digest = provenance.get("calibration_digest")
    if type(digest) is not str or len(digest) != 64 or any(character not in "0123456789abcdef" for character in digest):
        raise RuntimeError("camera observation sample calibration_digest is invalid")
    return digest


def _sample_calibration_profile(sample: object, route: ObservationChannelRoute) -> CalibrationProfile:
    provenance = getattr(sample, "provenance", None)
    if not isinstance(provenance, Mapping):
        raise RuntimeError("camera observation sample has no calibration provenance")
    try:
        profile = calibration_profile(provenance)
    except ObservationChannelConfigurationError as error:
        raise RuntimeError(str(error)) from error
    width = provenance.get("width_px")
    height = provenance.get("height_px")
    initial = dict(route.initial_calibration_profile or ())
    if width != initial.get("width_px") or height != initial.get("height_px"):
        raise RuntimeError("camera runtime calibration dimensions differ from the locked stream shape")
    near = provenance.get("near_plane_m")
    far = provenance.get("far_plane_m")
    fov = provenance.get("horizontal_fov_degrees")
    if not _finite_number(near) or not _finite_number(far) or not 0.0 < float(cast(Any, near)) < float(cast(Any, far)):
        raise RuntimeError("camera runtime calibration near/far planes are invalid")
    if not _finite_number(fov) or not 0.0 < float(cast(Any, fov)) < 180.0:
        raise RuntimeError("camera runtime calibration horizontal_fov_degrees is invalid")
    # calibration_profile validates the supported projection/distortion pair and full K.
    return profile


def _intrinsics_values(sample: object) -> tuple[float, ...]:
    value = getattr(sample, "value", None)
    to_list = getattr(value, "tolist", None)
    if callable(to_list):
        value = to_list()
    pending = [value]
    result: list[float] = []
    while pending:
        item = pending.pop()
        if isinstance(item, tuple | list):
            pending.extend(reversed(item))
            continue
        if not _finite_number(item):
            raise RuntimeError("camera intrinsics must contain finite numbers")
        result.append(float(cast(Any, item)))
    if len(result) != 9:
        raise RuntimeError("camera intrinsics must contain exactly 9 values")
    return tuple(result)


def _finite_number(value: object) -> bool:
    return isinstance(value, int | float) and not isinstance(value, bool) and math.isfinite(float(value))


def _camera_name(route: ObservationChannelRoute) -> str:
    if route.camera_name is None:
        raise RuntimeError("camera route has no camera name")
    return route.camera_name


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


def _sha256(value: object) -> bool:
    return type(value) is str and len(value) == 64 and all(character in "0123456789abcdef" for character in value)


__all__ = (
    "SOURCE_CONTROL",
    "SOURCE_EVENTS",
    "SOURCE_FLUID",
    "SOURCE_LIFECYCLE",
    "SOURCE_MEDIA",
    "SOURCE_OBSERVATIONS",
    "SOURCE_RENDER_STATE",
    "CapturePump",
    "ControlTranslator",
    "EventTranslator",
    "FailureLatch",
    "FluidTranslator",
    "MediaTranslator",
    "ObservationChannelTranslator",
    "ObservationTranslator",
    "PumpEmission",
    "RenderStateTranslator",
    "ReplayProvenanceTracker",
    "Subscription",
    "TerminalCutTracker",
    "TerminalSemanticCut",
    "translate_event",
    "translate_lifecycle",
)
