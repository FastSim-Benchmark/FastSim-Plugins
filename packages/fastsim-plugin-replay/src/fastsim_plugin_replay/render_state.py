"""Strict prepare-time loading of opaque render-state trajectories."""

from __future__ import annotations

import importlib
import math
from dataclasses import replace
from collections.abc import Mapping

from fastsim_recording_format import FSRRenderStateFrame, RecordRef

from ._contract import (
    RENDER_STATE_AUDIT_SCHEMA_ID,
    RENDER_STATE_KIND,
    RENDER_STATE_MEDIA_TYPE,
    RENDER_STATE_PAYLOAD_CODEC,
    RENDER_STATE_SCHEMA_ID,
    RENDER_STATE_STREAM_ID,
)
from .config import RenderExecutionConfig
from .control_intervals import contains_tick, load_control_intervals
from .errors import ReplayCompatibilityError, ReplayInputError
from .model import RecordedRenderStateFrame
from .offline import ReplayReader


def load_render_state_schedule(
    reader: ReplayReader,
    limits: RenderExecutionConfig,
    *,
    selection_summary: dict[str, object] | None = None,
) -> tuple[RecordedRenderStateFrame, ...]:
    """Load a bounded, complete state schedule for Replay ``mode: render``."""

    stream = next((item for item in reader.streams if item.stream_id == RENDER_STATE_STREAM_ID), None)
    if stream is None:
        raise ReplayCompatibilityError(
            "Replay mode 'render' requires a recording with render.state; "
            "use mode: resimulate explicitly for legacy command-only recordings"
        )
    contract = (
        stream.record_schema_id,
        stream.media_type,
        stream.payload_codec,
        stream.attributes.get("kind"),
        stream.required,
    )
    expected = (
        RENDER_STATE_SCHEMA_ID,
        RENDER_STATE_MEDIA_TYPE,
        RENDER_STATE_PAYLOAD_CODEC,
        RENDER_STATE_KIND,
        True,
    )
    v2 = ("fastsim-render-state-frame/2", RENDER_STATE_MEDIA_TYPE,
          "fastsim-render-state-zlib-f32-v2", RENDER_STATE_KIND, True)
    v3 = ("fastsim-render-state-frame/3", RENDER_STATE_MEDIA_TYPE,
          "fastsim-render-state-zlib-f32-v3", RENDER_STATE_KIND, True)
    if contract not in (expected, v2, v3):
        raise ReplayInputError("render.state stream definition differs from the frozen Replay v1 contract")

    run_id = reader.manifest.get("run_id")
    if type(run_id) is not str or not run_id:
        raise ReplayInputError("render-state recording manifest has no valid run_id")

    topology_table = {}
    if stream.record_schema_id in {"fastsim-render-state-frame/2", "fastsim-render-state-frame/3"}:
        # Static native topology is emitted with the first render frame. Read
        # that frame even when filtering excludes it, without decoding idle history.
        first_record = next(iter(reader.iter_records(RENDER_STATE_STREAM_ID)), None)
        if first_record is not None:
            for topology in first_record.decoded.deformable_topologies:
                if topology["entity_id"] in topology_table:
                    raise ReplayInputError("duplicate deformable topology")
                topology_table[topology["entity_id"]] = topology
    frames: list[RecordedRenderStateFrame] = []
    intervals = load_control_intervals(reader) if limits.control_only else None
    source_count = dropped_count = geometry_count = 0

    def select(ref: RecordRef) -> bool:
        nonlocal source_count, dropped_count
        source_count += 1
        if source_count > limits.max_frames:
            raise ReplayInputError(f"render.state exceeds configured render.max_frames={limits.max_frames}")
        if intervals is not None and not contains_tick(intervals, ref.generation, ref.tick):
            dropped_count += 1
            return False
        return True

    total_bytes = 0
    previous_generation: int | None = None
    previous_tick = -1
    previous_sim_time_s = -1.0
    for record in reader.iter_records(RENDER_STATE_STREAM_ID, _ref_filter=select):
        ref = record.ref
        state = record.decoded
        if type(state) is not FSRRenderStateFrame:
            raise ReplayInputError("render.state payload did not decode to the frozen f32 state contract")
        if ref.source_sequence != source_count:
            raise ReplayInputError("render.state source sequence is not contiguous from one")
        if ref.sim_time_s is None or not math.isfinite(ref.sim_time_s) or ref.sim_time_s < 0.0:
            raise ReplayInputError("render.state record has no valid simulation time")
        if previous_generation is not None:
            if ref.generation < previous_generation:
                raise ReplayInputError("render.state generation moved backwards")
            if ref.generation == previous_generation and (
                ref.tick <= previous_tick or ref.sim_time_s <= previous_sim_time_s
            ):
                raise ReplayInputError("render.state tick and simulation time must increase within a generation")
        attributes = record.metadata.get("attributes")
        required_attributes = {"audit_schema_version", "estimated_size_bytes"}
        if not isinstance(attributes, Mapping) or not (
            required_attributes <= attributes.keys() <= required_attributes | {"capture_sequence", "replay_source"}
        ):
            raise ReplayInputError("render.state record has no exact audit attributes")
        if attributes.get("audit_schema_version") != RENDER_STATE_AUDIT_SCHEMA_ID:
            raise ReplayInputError("render.state record has an incompatible audit schema")
        estimated_size_bytes = attributes.get("estimated_size_bytes")
        if type(estimated_size_bytes) is not int or estimated_size_bytes < 1:
            raise ReplayInputError("render.state record has an invalid estimated_size_bytes")
        capture_sequence = attributes.get("capture_sequence", ref.source_sequence)
        if type(capture_sequence) is not int or capture_sequence < 1:
            raise ReplayInputError("render.state record has an invalid capture_sequence")
        total_bytes += estimated_size_bytes
        if total_bytes > limits.max_bytes:
            raise ReplayInputError(f"render.state exceeds configured render.max_bytes={limits.max_bytes}")
        previous_generation = ref.generation
        previous_tick = ref.tick
        previous_sim_time_s = ref.sim_time_s
        # The existing FSR codec also carries geometry-only snapshots for Viewer.
        # They consume source sequence and validation budget, but cannot be applied
        # as an empty Core render frame. Original global provenance stays on each
        # selected frame while executable schedule positions remain contiguous.
        if not (state.articulations or state.rigids or state.particle_fluids or state.deformables):
            geometry_count += 1
            continue
        if ref.source_sequence != 1 and state.deformable_topologies:
            raise ReplayInputError("deformable topology must only appear in the first render frame")
        for item in state.deformables:
            topology = topology_table.get(item.entity_id)
            if topology is None or len(topology["rest_positions_m"]) != item.node_count:
                raise ReplayInputError("deformable frame does not close recorded native topology")
        state = replace(state, deformable_topologies=tuple(topology_table.values()))
        frames.append(
            RecordedRenderStateFrame(
                sequence=len(frames) + 1,
                record_sequence=ref.record_sequence,
                run_id=run_id,
                generation=ref.generation,
                sim_tick=ref.tick,
                sim_time_s=ref.sim_time_s,
                state=state,
                estimated_size_bytes=estimated_size_bytes,
                schema_version=RENDER_STATE_AUDIT_SCHEMA_ID,
            )
        )
    if not frames:
        raise ReplayInputError("render.state stream is present but contains no executable render frames")
    if selection_summary is not None:
        selection_summary.update(
            control_only=limits.control_only,
            source_render_state_frames=source_count,
            control_filtered_frames=dropped_count,
            geometry_only_frames=geometry_count,
            kept_render_state_frames=len(frames),
        )
    return tuple(frames)


def to_core_render_state_envelope(frame: RecordedRenderStateFrame) -> object:
    """Rehydrate the exact public Core value accepted by ``render.state.apply``."""

    try:
        runtime = importlib.import_module("fastsim.runtime")
        articulation_type = runtime.ArticulationRenderState
        rigid_type = runtime.RigidRenderState
        particle_fluid_type = runtime.ParticleFluidRenderState
        envelope_type = runtime.RecordedRenderStateEnvelope

        state = frame.state
        return envelope_type(
            sequence=frame.sequence,
            record_sequence=frame.record_sequence,
            run_id=frame.run_id,
            generation=frame.generation,
            sim_tick=frame.sim_tick,
            sim_time_s=frame.sim_time_s,
            articulations=tuple(
                articulation_type(
                    entity_id=item.entity_id,
                    joint_names=item.joint_names,
                    joint_positions=item.joint_positions,
                    joint_velocities=item.joint_velocities,
                    joint_position_units=item.joint_position_units,
                    joint_velocity_units=item.joint_velocity_units,
                    root_position_m=item.root_position_m,
                    root_orientation_xyzw=item.root_orientation_xyzw,
                    root_linear_velocity_m_s=item.root_linear_velocity_m_s,
                    root_angular_velocity_rad_s=item.root_angular_velocity_rad_s,
                )
                for item in state.articulations
            ),
            rigids=tuple(
                rigid_type(
                    entity_id=item.entity_id,
                    position_m=item.position_m,
                    orientation_xyzw=item.orientation_xyzw,
                    linear_velocity_m_s=item.linear_velocity_m_s,
                    angular_velocity_rad_s=item.angular_velocity_rad_s,
                )
                for item in state.rigids
            ),
            particle_fluids=tuple(
                particle_fluid_type(
                    entity_id=item.entity_id,
                    particle_count=item.particle_count,
                    positions_f32le=item.positions_f32le,
                    colors_rgba_f32le=item.colors_rgba_f32le,
                )
                for item in state.particle_fluids
            ),
            deformables=tuple(runtime.DeformableRenderState(
                entity_id=item.entity_id, node_count=item.node_count,
                positions_f32le=item.positions_f32le) for item in state.deformables),
            deformable_topologies=tuple(runtime.DeformableRenderTopology(
                entity_id=item["entity_id"], topology=item["topology"],
                rest_positions_m=tuple(tuple(p) for p in item["rest_positions_m"]),
                surface_triangles=tuple(tuple(p) for p in item["surface_triangles"]),
                tetrahedra=tuple(tuple(p) for p in item["tetrahedra"])) for item in state.deformable_topologies),
            estimated_size_bytes=frame.estimated_size_bytes,
        )
    except (ImportError, AttributeError, TypeError, ValueError) as error:
        raise ReplayCompatibilityError(
            "target FastSim Core cannot construct the frozen render-state apply envelope"
        ) from error


__all__ = ("load_render_state_schedule", "to_core_render_state_envelope")
