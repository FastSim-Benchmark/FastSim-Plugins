from __future__ import annotations

from fastsim_plugin_record.streams import control_applied_stream, control_authored_stream, fluid_emission_stream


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
