from __future__ import annotations

from types import SimpleNamespace

import pytest

from fastsim_plugin_record.streams import (
    control_applied_stream,
    control_authored_stream,
    fluid_emission_stream,
    render_state_stream,
)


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
