from __future__ import annotations

from dataclasses import FrozenInstanceError

import pytest

from fastsim_teleop_mapping_spi import MappingOutputCapability, TeleopMappingDescriptor


def _descriptor() -> TeleopMappingDescriptor:
    return TeleopMappingDescriptor(
        component_id="teleop-mapping://tests/joints",
        component_version="1.0.0",
        distribution="tests-teleop-mapping",
        distribution_version="1.0.0",
        entry_point_name="tests.joints",
        entry_point_value="tests_teleop_mapping:factory",
        required_axes=("axis.x",),
        required_buttons=(),
        required_poses=(),
        observation_channels=("robot.joint_position",),
        outputs=(MappingOutputCapability("robot", "arm", "joint.passthrough@1", "joint.position@1"),),
        config_schema={"type": "object"},
    )


def test_mapping_descriptor_is_immutable_and_digest_is_stable() -> None:
    first = _descriptor()
    second = _descriptor()
    assert first.computed_capability_digest == second.computed_capability_digest
    with pytest.raises(TypeError):
        first.config_schema["type"] = "array"  # type: ignore[index]
    with pytest.raises(FrozenInstanceError):
        first.component_version = "2.0.0"  # type: ignore[misc]


def test_mapping_outputs_must_be_versioned_and_canonical() -> None:
    with pytest.raises(ValueError, match="versioned"):
        MappingOutputCapability("robot", "arm", "joint.passthrough", "joint.position@1")
    with pytest.raises(ValueError, match="canonically sorted"):
        TeleopMappingDescriptor(
            component_id="teleop-mapping://tests/joints",
            component_version="1.0.0",
            distribution="tests-teleop-mapping",
            distribution_version="1.0.0",
            entry_point_name="tests.joints",
            entry_point_value="tests_teleop_mapping:factory",
            required_axes=("axis.z", "axis.a"),
            required_buttons=(),
            required_poses=(),
            observation_channels=(),
            outputs=(MappingOutputCapability("robot", "arm", "joint.passthrough@1", "joint.position@1"),),
            config_schema={},
        )
