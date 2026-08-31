from __future__ import annotations

from pathlib import Path

from fastsim.runtime import FluidAuditEnvelope, FluidEmissionBatch
from fastsim_plugin_record.streams import fluid_emission_stream
from fastsim_plugin_replay.fluid import load_fluid_schedule
from fastsim_plugin_replay.offline import ReplayReader
from fastsim_recording_format import FSRWriter


def test_record_stream_reconstructs_exact_core_replay_envelope(tmp_path: Path) -> None:
    stream = fluid_emission_stream()
    batch = FluidEmissionBatch(
        emitter_id="tap",
        fluid_id="fluids.water",
        first_particle_index=24,
        particle_count=3,
        sequence_offset=9,
        outlet_position_m=(1.0, 2.0, 3.0),
        outlet_direction=(0.0, 0.0, -1.0),
        inherited_velocity_m_s=(0.1, 0.2, 0.3),
        rate_particles_s=120.0,
        speed_m_s=1.5,
        spread_radius_m=0.02,
        spray_half_angle_rad=0.3,
        seed=42,
        gravity_m_s2=(0.0, 0.0, -9.81),
        minimum_separation_m=0.004,
    )
    path = tmp_path / "fluid-boundary.fsr"
    with path.open("w+b") as port:
        writer = FSRWriter(port)
        writer.write_manifest({"run_id": "source-run"})
        writer.define_schema(stream.schema_id, stream.schema_document)
        writer.define_stream(
            stream.stream_id,
            stream.schema_id,
            required=stream.required,
            media_type=stream.media_type,
            payload_codec=stream.payload_codec,
            attributes=stream.attributes,
        )
        writer.write_record(
            stream.stream_id,
            record_sequence=1,
            source_sequence=1,
            generation=2,
            tick=7,
            sim_time_s=7.0 / 60.0,
            attributes={
                "audit_schema_version": "fastsim-fluid-audit/1",
                "estimated_size_bytes": 4096,
            },
            payload=stream.encoder(batch),
        )
        writer.finalize(
            completion={"status": "succeeded"},
            last_record_sequence=1,
            command_replayable=True,
        )

    with ReplayReader.open(path) as reader:
        schedule = load_fluid_schedule(reader)

    assert schedule is not None and len(schedule) == 1
    envelope = schedule[0]
    assert type(envelope) is FluidAuditEnvelope
    assert type(envelope.payload) is FluidEmissionBatch
    assert envelope == FluidAuditEnvelope(
        sequence=1,
        record_sequence=1,
        run_id="source-run",
        generation=2,
        sim_tick=7,
        sim_time_s=7.0 / 60.0,
        payload=batch,
        estimated_size_bytes=4096,
    )
