from __future__ import annotations

import asyncio
import io
import math
from collections import deque
from dataclasses import replace
from pathlib import Path

import pytest
from fastsim.api.geometry import (
    GeometryMotionClass,
    GeometryPurpose,
    GeometryQuery,
    GeometryTransform,
    GeometryTransformSnapshot,
)
from fastsim.api.scene import Pose
from fastsim.plugins import PluginStopReason
from fastsim.runtime import GeometryRenderState, RecordedRenderStateEnvelope, RigidRenderState
from fastsim_recording_format import FSRReader, FSRTypedReader, decode_render_state_payload

from fastsim_plugin_record.model import ImmutableEnvelope
from fastsim_plugin_record.pumps import (
    SOURCE_CONTROL,
    SOURCE_EVENTS,
    SOURCE_LIFECYCLE,
    SOURCE_RENDER_STATE,
    RenderStateTranslator,
    TerminalSemanticCut,
)
from fastsim_plugin_record.streams import (
    CONTROL_SUBMITTED_STREAM_ID,
    LIFECYCLE_STREAM_ID,
    PLUGIN_EVENT_STREAM_ID,
    RENDER_STATE_CADENCE_STREAM_ID,
    RENDER_STATE_STREAM_ID,
    render_state_stream,
)
from test_geometry import _GeometryService as _AssetGeometryService
from test_plugin_vertical import capture, harness


def _frame(sequence: int, sim_time: float, *, generation: int = 1) -> RecordedRenderStateEnvelope:
    return RecordedRenderStateEnvelope(
        sequence=sequence,
        record_sequence=sequence + 3,
        run_id="run-1",
        generation=generation,
        sim_tick=round(sim_time * 120),
        sim_time_s=sim_time,
        articulations=(),
        rigids=(
            RigidRenderState(
                entity_id="objects.box",
                position_m=(sim_time, 0.0, 0.0),
                orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
                linear_velocity_m_s=(1.0, 0.0, 0.0),
                angular_velocity_rad_s=(0.0, 0.0, 0.0),
            ),
        ),
        particle_fluids=(),
        estimated_size_bytes=2048,
        geometry_states=(GeometryRenderState("geometry.box", (sim_time, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),),
    )


def _snapshot(frame: RecordedRenderStateEnvelope) -> GeometryTransformSnapshot:
    return GeometryTransformSnapshot(
        run_id=frame.run_id,
        generation=frame.generation,
        sim_tick=frame.sim_tick,
        sim_time_s=frame.sim_time_s,
        sequence=frame.sequence,
        captured_monotonic_ns=frame.sequence,
        world_revision=1,
        catalog_revision=1,
        geometry_revision=1,
        catalog_content_sha256="a" * 64,
        transform_revision=1,
        attachment_revision=1,
        world_frame_id="world",
        transforms=(
            GeometryTransform(
                "geometry.box",
                Pose("world", (frame.sim_time_s, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
            ),
        ),
        attachments=(),
    )


class _GeometryService:
    service_id = "fastsim.scene.geometry@2"

    def __init__(self, snapshots: tuple[GeometryTransformSnapshot, ...] = ()) -> None:
        self.snapshots = deque(snapshots)
        self.current: GeometryTransformSnapshot | None = None
        self.calls: list[GeometryTransformSnapshot] = []
        self.query = GeometryQuery(
            purposes=(GeometryPurpose.VISUAL,),
            motion_classes=(GeometryMotionClass.DYNAMIC, GeometryMotionClass.KINEMATIC),
        )
        self._assets = _AssetGeometryService()

    def catalog(self, query: GeometryQuery):
        return self._assets.catalog(query)

    def transforms(self, query: object) -> GeometryTransformSnapshot:
        if isinstance(query, GeometryQuery) and not query.motion_classes:
            return _snapshot(_frame(1, 0.0))
        assert query == self.query
        result = self.current if self.current is not None else self.snapshots.popleft()
        self.calls.append(result)
        return result


def _translator(render_hz: float | None, geometry_hz: float | None, service: _GeometryService) -> RenderStateTranslator:
    return RenderStateTranslator(
        geometry_ids=("geometry.box",) if geometry_hz is not None else None,
        world_frame_id="world" if geometry_hz is not None else None,
        render_state_enabled=render_hz is not None,
        render_state_rate_hz=render_hz or 30.0,
        geometry_enabled=geometry_hz is not None,
        geometry_rate_hz=geometry_hz or 30.0,
    )


_ALL = tuple(range(31))
_FIVE = tuple(range(0, 31, 6))
_SEVEN = (0, 5, 9, 13, 18, 22, 26, 30)
_RATE_CASES = [
    (30.0, 5.0, _ALL, _FIVE),
    (5.0, 30.0, _FIVE, _ALL),
    (30.0, 7.0, _ALL, _SEVEN),
    (7.0, 30.0, _SEVEN, _ALL),
    (30.0, None, _ALL, ()),
    (None, 30.0, (), _ALL),
    (None, None, (), ()),
]


@pytest.mark.parametrize(("render_hz", "geometry_hz", "render_indices", "geometry_indices"), _RATE_CASES)
def test_shared_callbacks_select_only_independently_due_payloads(
    render_hz, geometry_hz, render_indices, geometry_indices,
) -> None:
    service = _GeometryService()
    translator = _translator(render_hz, geometry_hz, service)
    render_samples = []
    geometry_samples = []
    stream_sequences: dict[str, list[int]] = {}
    for index in range(31):
        frame = _frame(index + 1, index / 30.0)
        service.current = _snapshot(frame)
        emission = translator(frame)
        assert emission.source == SOURCE_RENDER_STATE
        assert emission.source_sequence == frame.sequence
        item = emission.capture
        assert item.record_sequence == frame.record_sequence
        assert item.attributes.get("capture_sequence", item.source_sequence) == frame.sequence
        stream_sequences.setdefault(item.stream_id, []).append(item.source_sequence)
        assert isinstance(item.payload, ImmutableEnvelope)
        if item.stream_id == RENDER_STATE_CADENCE_STREAM_ID:
            assert index not in render_indices and index not in geometry_indices
            assert item.payload.value.reason == "not_due"
            continue
        decoded = decode_render_state_payload(render_state_stream().encoder(item.payload.value))
        if decoded.rigids:
            render_samples.append(index)
            assert decoded.rigids[0].position_m[0] == frame.sim_time_s
        if decoded.geometry_transforms is not None:
            geometry_samples.append(index)
            assert decoded.geometry_transforms.sim_time_s == frame.sim_time_s
    assert render_samples == list(render_indices)
    assert geometry_samples == list(geometry_indices)
    assert service.calls == []
    assert all(values == list(range(1, len(values) + 1)) for values in stream_sequences.values())


def test_ordinary_render_sampling_preserves_legacy_audit_attributes() -> None:
    translator = _translator(30.0, None, _GeometryService())
    for index in range(31):
        item = translator(_frame(index + 1, index / 30.0)).capture
        assert set(item.attributes) == {"audit_schema_version", "estimated_size_bytes"}


def test_nonintegral_transport_ticks_do_not_shift_or_accumulate_deadline_drift() -> None:
    service = _GeometryService()
    translator = _translator(17.0, 7.0, service)
    samples = []
    for sequence in range(1, 18):
        frame = _frame(sequence, math.ceil(sequence * 120 / 17) / 120)
        service.current = _snapshot(frame)
        emission = translator(frame)
        assert emission.capture.stream_id == RENDER_STATE_STREAM_ID
        assert emission.capture.payload.value.frame is frame
        if emission.capture.payload.value.geometry_transforms is not None:
            samples.append(sequence)
    assert samples == [1, 3, 5, 8, 10, 13, 15, 17]


_CLOCK_CASE = (
    (1, 0.0), (1, 0.0), (1, 0.1), (1, 0.19999999999999998), (1, 0.2),
    (1, 0.21), (1, 1.05), (1, 1.05), (1, 1.19), (1, 1.2),
    (2, 1.2), (2, 1.2), (2, 1.4),
)
_CLOCK_SAMPLES = (0, 3, 6, 9, 10, 12)


@pytest.mark.parametrize(
    ("clock", "expected"),
    [
        (_CLOCK_CASE, _CLOCK_SAMPLES),
        (((1, 1.0), (1, 1.1), (1, 0.05), (1, 0.1), (1, 0.2)), (0, 2, 4)),
    ],
)
def test_pause_float_boundary_jump_generation_and_backward_clock(clock, expected) -> None:
    service = _GeometryService()
    translator = _translator(5.0, 5.0, service)
    samples = []
    for index, (generation, sim_time) in enumerate(clock):
        frame = _frame(index + 1, sim_time, generation=generation)
        service.current = _snapshot(frame)
        emission = translator(frame)
        if emission.capture.stream_id == RENDER_STATE_STREAM_ID:
            samples.append(index)
            assert emission.capture.generation == generation
            assert emission.capture.sim_time_s == sim_time
    assert samples == list(expected)
    assert service.calls == []


def test_geometry_snapshot_uses_the_committed_frame_instead_of_a_later_service_clock() -> None:
    service = _GeometryService()
    service.current = replace(_snapshot(_frame(8, 0.4, generation=2)), sequence=17)
    emission = _translator(None, 5.0, service)(_frame(1, 0.2))
    value = emission.capture.payload.value
    decoded = decode_render_state_payload(render_state_stream().encoder(value))
    assert emission.capture.generation == 1
    assert emission.capture.sim_time_s == 0.2
    assert decoded.geometry_transforms.generation == 1
    assert decoded.geometry_transforms.sim_time_s == 0.2
    assert decoded.geometry_transforms.sequence == 1
    assert decoded.geometry_transforms.transforms[0].position_m == (0.2, 0.0, 0.0)
    assert service.calls == []


@pytest.mark.parametrize("states", [None, ()])
def test_due_geometry_cannot_silently_fall_back_to_a_fresh_scene_read(states):
    service = _GeometryService()
    frame = replace(_frame(1, .2), geometry_states=states)
    with pytest.raises(RuntimeError, match="geometry"):
        _translator(None, 5., service)(frame)
    assert service.calls == []


def _record(frames, render_hz, geometry_hz, geometry_indices):
    service = _GeometryService(tuple(_snapshot(frames[index]) for index in geometry_indices))
    target = harness(
        with_render_state=render_hz is not None,
        render_state_rate_hz=render_hz or 30.0,
        with_geometry=geometry_hz is not None,
        geometry_rate_hz=geometry_hz or 30.0,
        geometry_service=service if geometry_hz is not None else None,
    )
    asyncio.run(target.plugin.prepare(target.context))
    assert target.render_state is not None
    expected_subscription = {"capacity": 64, "rate_hz": max(render_hz or 0, geometry_hz or 0)}
    if geometry_hz is not None:
        expected_subscription.update(geometry_ids=("geometry.box",), geometry_rate_hz=geometry_hz)
    assert target.render_state.subscribe_kwargs == expected_subscription
    asyncio.run(target.plugin.start())
    try:
        target.control.subscription.emit(capture(CONTROL_SUBMITTED_STREAM_ID, 2, 1, SOURCE_CONTROL))
        target.events.subscription.emit(capture(PLUGIN_EVENT_STREAM_ID, 3, 1, SOURCE_EVENTS))
        for frame in frames:
            target.render_state.subscription.emit(frame)
        cut = TerminalSemanticCut(
            "run-1", len(frames) + 4, 2, 1, 1, 0, render_state_sequence=len(frames),
        )
        target.lifecycle.subscription.emit(
            capture(LIFECYCLE_STREAM_ID, cut.record_sequence, 2, SOURCE_LIFECYCLE, cut=cut,
                    generation=frames[-1].generation)
        )
        target.lifecycle.handle.activate()
        asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))
        assert target.output.transaction.commits == 1, target.lifecycle.handle.results[0].summary
        assert target.plugin._tracker.wait_ready(0.1)
        assert target.plugin._tracker.source_complete(SOURCE_RENDER_STATE)
        assert all(not pump.is_alive for pump in target.plugin._pumps)
        assert service.calls == []
        data = target.output.transaction.lease.buffer.getvalue()
    finally:
        asyncio.run(target.plugin.close())
    reader = FSRReader(io.BytesIO(data))
    assert reader.footer.last_record_sequence == len(frames) + 4
    assert reader.footer.gap_count == 0
    assert reader.footer.completion["status"] == "complete"
    assert reader.footer.primary_integrity == "complete"
    return reader, data


@pytest.mark.parametrize(("render_hz", "geometry_hz", "render_indices", "geometry_indices"), _RATE_CASES[:-1])
def test_plugin_real_fsr_write_readback_counts_and_timestamps(
    tmp_path: Path, render_hz, geometry_hz, render_indices, geometry_indices,
) -> None:
    frames = tuple(_frame(index + 1, index / 30.0) for index in range(31))
    reader, data = _record(frames, render_hz, geometry_hz, geometry_indices)
    (tmp_path / "record.fsr").write_bytes(data)
    typed = FSRTypedReader.from_validated_reader(reader)
    records = [typed.read(ref) for ref in reader.iter_records(RENDER_STATE_STREAM_ID)]
    render = [item for item in records if item.decoded.rigids]
    geometry = [item for item in records if item.decoded.geometry_transforms is not None]
    assert [item.ref.sim_time_s for item in render] == [frames[index].sim_time_s for index in render_indices]
    assert [item.decoded.geometry_transforms.sim_time_s for item in geometry] == [
        frames[index].sim_time_s for index in geometry_indices
    ]
    assert len(records) == len(set(render_indices) | set(geometry_indices))
    assert not list(reader.iter_records(RENDER_STATE_CADENCE_STREAM_ID))
    assert all(
        item.decoded.geometry_transforms is None for item in render
        if item.ref.sim_time_s not in [frames[index].sim_time_s for index in geometry_indices]
    )


def test_skipped_callbacks_keep_real_fsr_terminal_sequences_without_duplicate_samples(tmp_path: Path) -> None:
    frames = tuple(
        _frame(index + 1, time, generation=generation) for index, (generation, time) in enumerate(_CLOCK_CASE)
    )
    reader, data = _record(frames, 5.0, 5.0, _CLOCK_SAMPLES)
    (tmp_path / "clock-events.fsr").write_bytes(data)
    typed = FSRTypedReader.from_validated_reader(reader)
    records = [typed.read(ref) for ref in reader.iter_records(RENDER_STATE_STREAM_ID)]
    assert [(item.ref.generation, item.ref.sim_time_s) for item in records] == [_CLOCK_CASE[i] for i in _CLOCK_SAMPLES]
    cadence = [typed.read(ref) for ref in reader.iter_records(RENDER_STATE_CADENCE_STREAM_ID)]
    skipped = [index for index in range(len(frames)) if index not in _CLOCK_SAMPLES]
    assert [item.ref.record_sequence for item in cadence] == [frames[index].record_sequence for index in skipped]
    assert [item.decoded["capture_sequence"] for item in cadence] == [frames[index].sequence for index in skipped]
    assert all(item.decoded["reason"] == "not_due" for item in cadence)


def test_both_disabled_acquires_no_shared_capture_or_geometry_service() -> None:
    target = harness()
    try:
        asyncio.run(target.plugin.prepare(target.context))
        assert target.render_state is None
        assert all(pump.diagnostics()["source"] != SOURCE_RENDER_STATE for pump in target.plugin._pumps)
        assert SOURCE_RENDER_STATE not in target.plugin._tracker.diagnostics()["latest_source_sequences"]
    finally:
        asyncio.run(target.plugin.close())


def test_real_fsr_reset_preserves_generation_and_restarted_simulation_clock() -> None:
    clock = ((1, 0.0), (1, 0.1), (1, 0.2), (2, 0.0), (2, 0.0), (2, 0.2))
    selected = (0, 2, 3, 5)
    frames = tuple(_frame(index + 1, time, generation=generation) for index, (generation, time) in enumerate(clock))
    reader, _ = _record(frames, 5.0, 5.0, selected)
    typed = FSRTypedReader.from_validated_reader(reader)
    records = [typed.read(ref) for ref in reader.iter_records(RENDER_STATE_STREAM_ID)]
    assert [(item.ref.generation, item.ref.sim_time_s) for item in records] == [clock[index] for index in selected]
    assert [(item.decoded.geometry_transforms.generation, item.decoded.geometry_transforms.sim_time_s)
            for item in records] == [clock[index] for index in selected]
