from __future__ import annotations

from dataclasses import FrozenInstanceError

import pytest

from fastsim_control_source_spi import (
    CONTROL_INTENT_BATCH_SCHEMA_VERSION,
    ControlIntent,
    ControlIntentBatch,
    ControlSourceContractError,
    IntentFrame,
    ObservationChannel,
    ObservationView,
)


def _channel(value: object = (0.0, 0.1)) -> ObservationChannel:
    return ObservationChannel(
        key="robot.joint_position",
        entity_id="robots.droid",
        schema="joint.position@1",
        schema_version="1",
        shape=(2,),
        dtype="float32",
        unit="rad",
        frame="none",
        provider="unirobosim.joint_state",
        provider_version="1",
        freshness="fresh",
        age_ticks=0,
        value=value,
        provenance={"backend": "isaaclab"},
    )


def test_observation_view_is_deeply_immutable_and_requires_fresh_channels() -> None:
    source = [0.0, 0.1]
    channel = _channel(source)
    source[0] = 9.0
    view = ObservationView(
        run_id="run-1",
        generation=1,
        sim_tick=10,
        sim_time_s=0.1,
        sequence=11,
        captured_monotonic_ns=100,
        observation_id="obs-sha256:abc",
        channels={channel.key: channel},
    )
    assert view.require("robot.joint_position").value == (0.0, 0.1)
    with pytest.raises(TypeError):
        view.channels["other"] = channel  # type: ignore[index]
    with pytest.raises(FrozenInstanceError):
        view.generation = 2  # type: ignore[misc]


def test_observation_view_rejects_mutable_opaque_values_and_cross_keys() -> None:
    with pytest.raises(ControlSourceContractError, match="immutable canonical"):
        _channel(object())
    channel = _channel()
    with pytest.raises(ControlSourceContractError, match="differs"):
        ObservationView("run-1", 1, 0, 0.0, 1, 1, "obs-sha256:a", {"wrong": channel})


def test_control_intent_batch_validates_basis_timing_and_portability() -> None:
    frame_values = [0.1, -0.2]
    intent = ControlIntent(
        intent_id="arm",
        binding_role="robot",
        resource_group="arm",
        controller_id="joint.passthrough@1",
        command_space_id="joint.position@1",
        frames=(IntentFrame(0.0, frame_values, ("rad", "rad")), IntentFrame(0.1, (0.2, -0.1))),
        semantics={"source": "model"},
    )
    frame_values[0] = 9.0
    batch = ControlIntentBatch(
        batch_id="request-1",
        run_id="run-1",
        generation=1,
        observation_id="obs-sha256:a",
        produced_at_monotonic_ns=100,
        intents=(intent,),
        details={"latency_ms": 1.0},
    )
    assert batch.schema_version == CONTROL_INTENT_BATCH_SCHEMA_VERSION
    assert batch.intents[0].frames[0].values == (0.1, -0.2)
    with pytest.raises(ControlSourceContractError, match="strictly increasing"):
        ControlIntent(
            "bad",
            "robot",
            "arm",
            "joint.passthrough@1",
            "joint.position@1",
            (IntentFrame(0.1, (0.0,)), IntentFrame(0.1, (0.1,))),
        )
    with pytest.raises(ControlSourceContractError, match="non-portable"):
        ControlIntentBatch("bad", "run-1", 1, "obs-sha256:a", 1, (intent,), {"bad": object()})
