from __future__ import annotations

import json
from dataclasses import dataclass
from types import MappingProxyType, SimpleNamespace

import pytest
from fastsim.application.recording_services import PluginEventEnvelope, RunLifecycleEnvelope
from fastsim.plan import freeze
from fastsim.runtime import CommittedTickEnvelope

from fastsim_plugin_record.pumps import translate_event, translate_lifecycle
from fastsim_plugin_record.streams import (
    control_applied_stream,
    control_authored_stream,
    fluid_emission_stream,
    lifecycle_stream,
    plugin_event_stream,
    render_state_stream,
)


def test_core_event_size_facts_bound_exact_worker_payload_without_becoming_fsr_fields() -> None:
    committed = CommittedTickEnvelope(
        run_id="run-1",
        generation=1,
        sim_tick=2,
        sim_time_s=1.0 / 30.0,
        observation_sequence=3,
        captured_monotonic_ns=4,
    )
    lifecycle = RunLifecycleEnvelope(
        record_sequence=1,
        lifecycle_sequence=1,
        run_id="run-1",
        plan_digest="a" * 64,
        event_kind="prepared",
        runtime_state="ready",
        published_monotonic_ns=1,
        committed=committed,
        details=freeze({"phase": "prepare"}),
    )
    event = PluginEventEnvelope(
        record_sequence=2,
        journal_sequence=1,
        run_id="run-1",
        plan_digest="a" * 64,
        publisher_instance="mission",
        local_topic="prepared",
        qualified_topic="plugin/mission/prepared",
        published_monotonic_ns=2,
        committed=committed,
        payload=MappingProxyType({"ready": True}),
    )

    lifecycle_payload = lifecycle_stream().encoder(lifecycle)
    event_payload = plugin_event_stream().encoder(event)
    lifecycle_capture = translate_lifecycle(lifecycle).capture
    event_capture = translate_event(event).capture

    assert lifecycle_capture.estimated_size_bytes == lifecycle.estimated_size_bytes == len(lifecycle_payload)
    assert event_capture.estimated_size_bytes == event.estimated_size_bytes == len(event_payload)
    assert lifecycle_capture.estimated_size_bytes < 4096
    assert event_capture.estimated_size_bytes < 4096
    assert b"estimated_size_bytes" not in lifecycle_payload
    assert b"estimated_size_bytes" not in event_payload


def test_pre_size_fact_core_envelopes_keep_the_safe_legacy_ceiling() -> None:
    @dataclass(frozen=True, slots=True)
    class LegacyLifecycleEnvelope:
        record_sequence: int
        lifecycle_sequence: int
        run_id: str
        plan_digest: str
        event_kind: str
        runtime_state: str
        published_monotonic_ns: int
        committed: object | None
        details: object
        schema: str

    legacy = LegacyLifecycleEnvelope(
        1,
        1,
        "run-1",
        "a" * 64,
        "prepared",
        "ready",
        1,
        None,
        freeze({}),
        "fastsim-run-lifecycle-envelope/1",
    )
    assert translate_lifecycle(legacy).capture.estimated_size_bytes == 1_048_576


def test_checkpoint_lineage_details_are_preserved_in_lifecycle_payload() -> None:
    committed = CommittedTickEnvelope("run-1", 1, 20, 0.2, 3, 4)
    restored = RunLifecycleEnvelope(
        record_sequence=9,
        lifecycle_sequence=7,
        run_id="run-1",
        plan_digest="a" * 64,
        event_kind="checkpoint_restored",
        runtime_state="paused",
        published_monotonic_ns=5,
        committed=committed,
        details=freeze(
            {
                "checkpoint_id": "before-place",
                "checkpoint_capture_record_sequence": 4,
                "external_root": False,
            }
        ),
    )

    payload = json.loads(lifecycle_stream().encoder(restored))

    assert payload["event_kind"] == "checkpoint_restored"
    assert payload["details"] == {
        "checkpoint_capture_record_sequence": 4,
        "checkpoint_id": "before-place",
        "external_root": False,
    }


def test_authored_control_stream_contract_is_frozen_for_replay() -> None:
    stream = control_authored_stream()
    assert stream.stream_id == "control.authored"
    assert stream.schema_id == "fastsim-control/1"
    assert stream.media_type == "application/vnd.fastsim.control+json"
    assert stream.payload_codec == "fastsim-control-json-v1"
    assert stream.attributes == {"kind": "control.authored"}
    assert stream.required is True


def test_applied_control_is_a_distinct_stream_and_codec() -> None:
    authored = control_authored_stream()
    applied = control_applied_stream()
    assert applied.stream_id == "control.applied"
    assert applied.schema_id == "fastsim-applied-control-frame/1"
    assert applied.stream_id != authored.stream_id
    assert applied.schema_id != authored.schema_id
    assert applied.payload_codec != authored.payload_codec
    assert applied.attributes == {"kind": "control.applied"}


def test_fluid_emission_stream_contract_is_frozen_for_replay() -> None:
    stream = fluid_emission_stream()
    assert stream.stream_id == "fluid.emissions"
    assert stream.schema_id == "fastsim-fluid-emission-batch/1"
    assert stream.media_type == "application/vnd.fastsim.fluid-emission-batch+json"
    assert stream.payload_codec == "fastsim-portable-json-v1"
    assert stream.attributes == {"kind": "fluid.emissions"}
    assert stream.lane.value == "critical"
    assert stream.required is True


def test_render_state_stream_is_required_opaque_and_bounded() -> None:
    stream = render_state_stream()
    assert stream.stream_id == "render.state"
    assert stream.schema_id == "fastsim-render-state-frame/1"
    assert stream.media_type == "application/vnd.fastsim.render-state"
    assert stream.payload_codec == "fastsim-render-state-zlib-f32-v1"
    assert stream.attributes == {"kind": "render.state"}
    assert stream.lane.value == "critical"
    assert stream.required is True
    assert stream.max_encoded_size_bytes == 64 << 20
    envelope = SimpleNamespace(
        articulations=(
            SimpleNamespace(
                entity_id="robots.robot",
                joint_names=("joint",),
                joint_positions=(0.25,),
                joint_velocities=(0.5,),
                joint_position_units=("rad",),
                joint_velocity_units=("rad/s",),
                root_position_m=None,
                root_orientation_xyzw=None,
                root_linear_velocity_m_s=None,
                root_angular_velocity_rad_s=None,
            ),
        ),
        rigids=(),
        particle_fluids=(),
    )
    assert len(stream.encoder(envelope)) < 512
    with pytest.raises(Exception, match="Core-shaped frame"):
        stream.encoder(b"state")
