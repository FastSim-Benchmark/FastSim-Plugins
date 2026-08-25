from __future__ import annotations

import math
from dataclasses import FrozenInstanceError

import pytest

from fastsim_teleop_driver_spi import (
    DeviceFrame,
    DevicePose,
    DriverCapabilities,
    TeleopDeviceDriverDescriptor,
)


def _pose() -> DevicePose:
    return DevicePose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), "device")


def test_device_frame_is_deeply_immutable_and_versioned() -> None:
    frame = DeviceFrame(
        "virtual.1",
        1,
        1,
        10,
        True,
        1.0,
        {"axis.x": 0.25},
        {"button.deadman": False},
        {"pose.hand": _pose()},
    )
    with pytest.raises(TypeError):
        frame.axes["axis.x"] = 1.0  # type: ignore[index]
    with pytest.raises(FrozenInstanceError):
        frame.sequence = 2  # type: ignore[misc]
    assert tuple(frame.axes) == ("axis.x",)


@pytest.mark.parametrize(
    "kwargs",
    (
        {"sequence": 0},
        {"captured_monotonic_ns": 0},
        {"connection_quality": math.nan},
        {"axes": {"axis.x": math.inf}},
    ),
)
def test_device_frame_rejects_invalid_envelope_and_values(kwargs: dict[str, object]) -> None:
    values: dict[str, object] = {
        "device_id": "virtual.1",
        "connection_epoch": 1,
        "sequence": 1,
        "captured_monotonic_ns": 1,
        "connected": True,
        "connection_quality": 1.0,
        "axes": {"axis.x": 0.0},
        "buttons": {"button.deadman": False},
        "poses": {"pose.hand": _pose()},
    }
    values.update(kwargs)
    with pytest.raises((TypeError, ValueError)):
        DeviceFrame(**values)  # type: ignore[arg-type]


def test_disconnected_frame_cannot_smuggle_live_signals() -> None:
    with pytest.raises(ValueError, match="disconnected"):
        DeviceFrame("virtual.1", 1, 1, 1, False, 0.0, {"axis.x": 0.0})


def test_pose_requires_a_unit_quaternion() -> None:
    with pytest.raises(ValueError, match="unit length"):
        DevicePose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 2.0), "device")


def test_descriptor_computes_and_checks_canonical_capability_digest() -> None:
    descriptor = TeleopDeviceDriverDescriptor(
        component_id="teleop-driver://tests/virtual",
        component_version="1.0.0",
        distribution="tests-teleop-driver",
        distribution_version="1.0.0",
        entry_point_name="tests.virtual",
        entry_point_value="tests_teleop_driver:factory",
        capabilities=DriverCapabilities(axes=("axis.x",), buttons=("button.deadman",)),
        config_schema={"type": "object"},
    )
    assert descriptor.computed_capability_digest.startswith("sha256:")
    assert len(descriptor.computed_capability_digest) == 71
    with pytest.raises(ValueError, match="capability digest"):
        TeleopDeviceDriverDescriptor(
            component_id=descriptor.component_id,
            component_version=descriptor.component_version,
            distribution=descriptor.distribution,
            distribution_version=descriptor.distribution_version,
            entry_point_name=descriptor.entry_point_name,
            entry_point_value=descriptor.entry_point_value,
            capabilities=descriptor.capabilities,
            config_schema=descriptor.config_schema,
            capability_digest="sha256:" + "0" * 64,
        )
