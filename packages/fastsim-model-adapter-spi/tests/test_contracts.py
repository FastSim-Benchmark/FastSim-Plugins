from __future__ import annotations

import pytest

from fastsim_model_adapter_spi import (
    ModelAdapterContractError,
    ModelAdapterDescriptor,
    negotiate_model_components,
)


def _descriptor() -> ModelAdapterDescriptor:
    return ModelAdapterDescriptor(
        component_id="model-adapter://fastsim/reference-joint",
        component_version="0.1.0",
        required_observation_channels=("robot.joint_position",),
        request_codecs=("reference-json@1", "msgpack@1"),
        response_codecs=("reference-json@1",),
        output_capabilities=("joint.position@1",),
        config_schema={"type": "object"},
    )


def test_descriptor_and_codec_negotiation_are_deterministic() -> None:
    descriptor = _descriptor()
    assert negotiate_model_components(descriptor, ("msgpack@1", "reference-json@1"), ("reference-json@1",)) == (
        "reference-json@1",
        "reference-json@1",
    )
    with pytest.raises(ModelAdapterContractError, match="no compatible"):
        negotiate_model_components(descriptor, ("other@1",), ("reference-json@1",))


def test_descriptor_rejects_ambiguous_channels_and_wrong_namespace() -> None:
    with pytest.raises(ModelAdapterContractError, match="overlap"):
        ModelAdapterDescriptor(
            "model-adapter://fastsim/bad",
            "0.1.0",
            ("joint",),
            ("json@1",),
            ("json@1",),
            ("joint.position@1",),
            optional_observation_channels=("joint",),
        )
    with pytest.raises(ModelAdapterContractError, match="model-adapter"):
        ModelAdapterDescriptor("wrong://x", "0.1.0", (), ("json@1",), ("json@1",), ("joint@1",))
