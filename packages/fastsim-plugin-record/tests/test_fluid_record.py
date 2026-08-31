from __future__ import annotations

import asyncio
import io

from fastsim.api.recording import TerminalSemanticCut
from fastsim.plugins import PluginStopReason
from fastsim.runtime import FluidAuditEnvelope, FluidEmissionBatch
from fastsim_recording_format import FSRReader, FSRTypedReader

from fastsim_plugin_record.model import LaneName
from fastsim_plugin_record.pumps import (
    SOURCE_CONTROL,
    SOURCE_EVENTS,
    SOURCE_LIFECYCLE,
    PumpEmission,
)
from fastsim_plugin_record.streams import (
    CONTROL_SUBMITTED_STREAM_ID,
    LIFECYCLE_STREAM_ID,
    PLUGIN_EVENT_STREAM_ID,
)
from test_plugin_vertical import Harness, capture, harness


def _fluid_envelope() -> FluidAuditEnvelope:
    return FluidAuditEnvelope(
        sequence=1,
        record_sequence=2,
        run_id="run-1",
        generation=1,
        sim_tick=7,
        sim_time_s=7.0 / 60.0,
        payload=FluidEmissionBatch(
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
        ),
        estimated_size_bytes=4096,
    )


def _emit_terminal(target: Harness) -> TerminalSemanticCut:
    target.control.subscription.emit(capture(CONTROL_SUBMITTED_STREAM_ID, 3, 1, SOURCE_CONTROL))
    target.events.subscription.emit(capture(PLUGIN_EVENT_STREAM_ID, 4, 1, SOURCE_EVENTS))
    cut = TerminalSemanticCut("run-1", 5, 2, 1, 1, 0, 0, 1)
    target.lifecycle.subscription.emit(
        PumpEmission(
            capture(LIFECYCLE_STREAM_ID, 5, 2, SOURCE_LIFECYCLE).capture,
            SOURCE_LIFECYCLE,
            2,
            cut,
        )
    )
    return cut


def test_fluid_audit_is_worker_encoded_reopened_and_terminally_fenced() -> None:
    target = harness(with_fluid=True)
    assert target.fluid is not None
    asyncio.run(target.plugin.prepare(target.context))
    assert target.fluid.subscribe_kwargs == {"capacity": 64}
    asyncio.run(target.plugin.start())
    target.fluid.subscription.emit(_fluid_envelope())
    cut = _emit_terminal(target)
    target.lifecycle.handle.activate()
    asyncio.run(target.plugin.stop(PluginStopReason.COMPLETED))

    content = target.output.transaction.lease.buffer.getvalue()
    reader = FSRReader(io.BytesIO(content))
    stream = reader.streams["fluid.emissions"]
    assert stream.record_schema_id == "fastsim-fluid-emission-batch/1"
    assert stream.required is True
    assert stream.media_type == "application/vnd.fastsim.fluid-emission-batch+json"
    assert stream.payload_codec == "fastsim-portable-json-v1"
    assert stream.attributes == {"kind": "fluid.emissions"}
    records = reader.records("fluid.emissions")
    assert len(records) == 1
    ref = records[0]
    assert (ref.record_sequence, ref.source_sequence, ref.generation, ref.tick) == (2, 1, 1, 7)
    decoded = FSRTypedReader.from_validated_reader(reader).read(ref).decoded
    assert decoded["schema_version"] == "fastsim-fluid-emission-batch/1"
    assert decoded["emitter_id"] == "tap"
    assert decoded["first_particle_index"] == 24
    assert decoded["particle_count"] == 3
    metadata, _ = reader.read_record(ref)
    assert metadata["attributes"] == {
        "audit_schema_version": "fastsim-fluid-audit/1",
        "estimated_size_bytes": 4096,
    }
    assert reader.footer.last_record_sequence == cut.record_sequence
    diagnostics = target.plugin.diagnostics
    assert diagnostics["tracker"]["latest_source_sequences"]["fluid"] == 1
    assert diagnostics["tracker"]["terminal_cut"]["fluid_audit_sequence"] == 1
    assert {pump["source"] for pump in diagnostics["pumps"]} == {
        "control",
        "events",
        "fluid",
        "lifecycle",
    }
    assert set(target.plugin._lanes) == {LaneName.CRITICAL}
    asyncio.run(target.plugin.close())
