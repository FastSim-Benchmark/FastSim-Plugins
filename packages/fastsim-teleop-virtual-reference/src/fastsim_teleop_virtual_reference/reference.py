"""Deterministic reference Driver and Mapping; never imports FastSim Core."""

from __future__ import annotations

import asyncio
import math
import time
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from numbers import Real
from typing import cast

from fastsim_control_source_spi import ControlIntent, ControlIntentBatch, IntentFrame, ObservationView
from fastsim_teleop_driver_spi import (
    DeviceFrame,
    DevicePose,
    DriverCapabilities,
    DriverHealth,
    TeleopDeviceDriver,
    TeleopDeviceDriverDescriptor,
    TeleopDeviceDriverFactory,
)
from fastsim_teleop_mapping_spi import (
    MappingOutputCapability,
    TeleopMapping,
    TeleopMappingDescriptor,
    TeleopMappingFactory,
)

_DRIVER_DESCRIPTOR = TeleopDeviceDriverDescriptor(
    component_id="teleop-driver://fastsim/virtual",
    component_version="0.1.8",
    distribution="fastsim-teleop-virtual-reference",
    distribution_version="0.1.8",
    entry_point_name="fastsim.virtual",
    entry_point_value="fastsim_teleop_virtual_reference:driver_factory",
    capabilities=DriverCapabilities(
        axes=("axis.joint1",),
        buttons=("button.deadman",),
        poses=("pose.hand",),
        exclusive=False,
    ),
    config_schema={
        "type": "object",
        "properties": {
            "device_id": {"type": "string"},
            "frames": {
                "type": "array",
                "minItems": 1,
                "maxItems": 4096,
                "items": {
                    "type": "object",
                    "properties": {
                        "axes": {"type": "object", "additionalProperties": {"type": "number"}},
                        "buttons": {"type": "object", "additionalProperties": {"type": "boolean"}},
                        "connected": {"type": "boolean"},
                        "connection_epoch": {"type": "integer", "minimum": 1},
                        "connection_quality": {"type": "number", "minimum": 0.0, "maximum": 1.0},
                        "delay_s": {"type": "number", "minimum": 0.0},
                        "poses": {
                            "type": "object",
                            "additionalProperties": {
                                "type": "object",
                                "properties": {
                                    "frame": {"type": "string"},
                                    "orientation_xyzw": {
                                        "type": "array",
                                        "items": {"type": "number"},
                                        "minItems": 4,
                                        "maxItems": 4,
                                    },
                                    "position_xyz_m": {
                                        "type": "array",
                                        "items": {"type": "number"},
                                        "minItems": 3,
                                        "maxItems": 3,
                                    },
                                },
                                "required": ["frame", "orientation_xyzw", "position_xyz_m"],
                                "additionalProperties": False,
                            },
                        },
                        "sequence": {"type": "integer", "minimum": 1},
                    },
                    "required": [
                        "axes",
                        "buttons",
                        "connected",
                        "connection_epoch",
                        "connection_quality",
                        "delay_s",
                        "poses",
                        "sequence",
                    ],
                    "additionalProperties": False,
                },
            },
            "queue_capacity": {"type": "integer", "minimum": 1, "maximum": 4096},
        },
        "required": ["device_id", "frames", "queue_capacity"],
        "additionalProperties": False,
    },
)

_OUTPUT = MappingOutputCapability(
    binding_role="robot",
    resource_group="arm",
    controller_id="joint.passthrough@1",
    command_space_id="joint.position@1",
)

_MAPPING_DESCRIPTOR = TeleopMappingDescriptor(
    component_id="teleop-mapping://fastsim/joint-axes-pose",
    component_version="0.1.8",
    distribution="fastsim-teleop-virtual-reference",
    distribution_version="0.1.8",
    entry_point_name="fastsim.joint_axes_pose",
    entry_point_value="fastsim_teleop_virtual_reference:mapping_factory",
    required_axes=("axis.joint1",),
    required_buttons=(),
    required_poses=("pose.hand",),
    observation_channels=("robot.joint_position",),
    outputs=(_OUTPUT,),
    config_schema={
        "type": "object",
        "properties": {
            "axis_scale": {"type": "number"},
            "hold_s": {"type": "number", "exclusiveMinimum": 0},
            "joint_indices": {
                "type": "array",
                "items": {"type": "integer", "minimum": 0},
                "minItems": 7,
                "maxItems": 7,
                "uniqueItems": True,
            },
            "pose_scale": {"type": "number"},
        },
        "required": ["axis_scale", "hold_s", "joint_indices", "pose_scale"],
        "additionalProperties": False,
    },
)


@dataclass(frozen=True, slots=True)
class _ScheduledFrame:
    delay_s: float
    device_id: str
    connection_epoch: int
    sequence: int
    connected: bool
    connection_quality: float
    axes: Mapping[str, float]
    buttons: Mapping[str, bool]
    poses: Mapping[str, DevicePose]


class DeterministicVirtualDriver:
    """Pull-based bounded script; delays survive watchdog timeout retries."""

    def __init__(self, *, device_id: str, frames: tuple[_ScheduledFrame, ...]) -> None:
        self._device_id = device_id
        self._frames = frames
        self._index = 0
        self._remaining_delay_s = frames[0].delay_s if frames else 0.0
        self._opened = False
        self._closed = False
        self._last: DeviceFrame | None = None

    @property
    def descriptor(self) -> TeleopDeviceDriverDescriptor:
        return _DRIVER_DESCRIPTOR

    @property
    def health(self) -> DriverHealth:
        last = self._last
        return DriverHealth(
            device_id=self._device_id,
            connected=False if last is None else last.connected,
            connection_epoch=1 if last is None else last.connection_epoch,
            last_sequence=None if last is None else last.sequence,
            queue_depth=max(0, len(self._frames) - self._index),
            dropped_frames=0,
        )

    async def open(self) -> None:
        if self._opened:
            raise RuntimeError("virtual driver may be opened exactly once")
        if self._closed:
            raise RuntimeError("virtual driver is closed")
        self._opened = True

    async def read_frame(self, timeout_s: float) -> DeviceFrame:
        if not self._opened or self._closed:
            raise RuntimeError("virtual driver is not open")
        timeout = _positive_seconds(timeout_s, "driver read timeout")
        if self._index >= len(self._frames):
            await asyncio.sleep(timeout)
            raise TimeoutError("virtual driver script is exhausted")
        scheduled = self._frames[self._index]
        started = asyncio.get_running_loop().time()
        try:
            await asyncio.wait_for(asyncio.sleep(self._remaining_delay_s), timeout=timeout)
        except TimeoutError:
            elapsed = asyncio.get_running_loop().time() - started
            self._remaining_delay_s = max(0.0, self._remaining_delay_s - elapsed)
            raise
        frame = DeviceFrame(
            device_id=scheduled.device_id,
            connection_epoch=scheduled.connection_epoch,
            sequence=scheduled.sequence,
            captured_monotonic_ns=time.monotonic_ns(),
            connected=scheduled.connected,
            connection_quality=scheduled.connection_quality,
            axes=scheduled.axes,
            buttons=scheduled.buttons,
            poses=scheduled.poses,
        )
        self._last = frame
        self._index += 1
        self._remaining_delay_s = self._frames[self._index].delay_s if self._index < len(self._frames) else 0.0
        return frame

    async def close(self) -> None:
        self._closed = True


class VirtualDriverFactory:
    @property
    def descriptor(self) -> TeleopDeviceDriverDescriptor:
        return _DRIVER_DESCRIPTOR

    def create(self, config: Mapping[str, object]) -> TeleopDeviceDriver:
        if not isinstance(config, Mapping) or frozenset(config) != {"device_id", "frames", "queue_capacity"}:
            raise ValueError("virtual driver config requires exactly device_id/frames/queue_capacity")
        device_id = config["device_id"]
        capacity = config["queue_capacity"]
        raw_frames = config["frames"]
        if type(device_id) is not str:
            raise TypeError("virtual driver device_id must be a string")
        if type(capacity) is not int or not 1 <= capacity <= 4096:
            raise ValueError("virtual driver queue_capacity must be in [1,4096]")
        if (
            not isinstance(raw_frames, (list, tuple))
            or type(raw_frames) not in {list, tuple}
            or not 1 <= len(raw_frames) <= capacity
        ):
            raise ValueError("virtual driver frames must fit its explicit queue_capacity")
        frames = tuple(_scheduled_frame(device_id, value) for value in raw_frames)
        driver = DeterministicVirtualDriver(device_id=device_id, frames=frames)
        assert isinstance(driver, TeleopDeviceDriver)
        return driver


class JointAxesPoseMapping:
    def __init__(
        self,
        *,
        axis_scale: float,
        pose_scale: float,
        hold_s: float,
        joint_indices: tuple[int, ...],
    ) -> None:
        self._axis_scale = axis_scale
        self._pose_scale = pose_scale
        self._hold_s = hold_s
        self._joint_indices = joint_indices
        self._closed = False

    @property
    def descriptor(self) -> TeleopMappingDescriptor:
        return _MAPPING_DESCRIPTOR

    def reset(self) -> None:
        if self._closed:
            raise RuntimeError("reference mapping is closed")

    def map_frame(self, frame: DeviceFrame, observation: ObservationView) -> ControlIntentBatch | None:
        if self._closed:
            raise RuntimeError("reference mapping is closed")
        if not frame.connected:
            return None
        try:
            axis = frame.axes["axis.joint1"]
            pose = frame.poses["pose.hand"]
        except KeyError as error:
            raise ValueError("reference mapping is missing its declared device signal") from error
        channel = observation.require("robot.joint_position")
        if channel.schema != "robot.joint-position@1":
            raise ValueError("reference mapping requires robot.joint-position@1")
        if len(channel.shape) != 1 or channel.unit != "rad":
            raise ValueError("reference mapping requires a one-dimensional radian joint observation")
        all_joints = _joint_values(channel.value, channel.shape[0])
        if any(index >= len(all_joints) for index in self._joint_indices):
            raise ValueError("reference mapping joint_indices exceed the canonical observation")
        baseline = tuple(all_joints[index] for index in self._joint_indices)
        values = list(baseline)
        values[0] += axis * self._axis_scale
        values[1] += pose.position_xyz_m[0] * self._pose_scale
        target = tuple(values)
        prefix = f"teleop-{frame.connection_epoch}-{frame.sequence}"
        intent = ControlIntent(
            intent_id=f"{prefix}-arm",
            binding_role=_OUTPUT.binding_role,
            resource_group=_OUTPUT.resource_group,
            controller_id=_OUTPUT.controller_id,
            command_space_id=_OUTPUT.command_space_id,
            frames=(
                IntentFrame(0.0, target, ("rad",) * 7),
                IntentFrame(self._hold_s, target, ("rad",) * 7),
            ),
        )
        return ControlIntentBatch(
            batch_id=prefix,
            run_id=observation.run_id,
            generation=observation.generation,
            observation_id=observation.observation_id,
            produced_at_monotonic_ns=time.monotonic_ns(),
            intents=(intent,),
            details={
                "device_id": frame.device_id,
                "device_sequence": frame.sequence,
                "connection_epoch": frame.connection_epoch,
            },
        )

    def close(self) -> None:
        self._closed = True


class JointAxesPoseMappingFactory:
    @property
    def descriptor(self) -> TeleopMappingDescriptor:
        return _MAPPING_DESCRIPTOR

    def create(self, config: Mapping[str, object]) -> TeleopMapping:
        if not isinstance(config, Mapping) or frozenset(config) != {
            "axis_scale",
            "hold_s",
            "joint_indices",
            "pose_scale",
        }:
            raise ValueError("reference mapping config requires axis_scale/pose_scale/hold_s/joint_indices")
        mapping = JointAxesPoseMapping(
            axis_scale=_finite(config["axis_scale"], "axis_scale"),
            pose_scale=_finite(config["pose_scale"], "pose_scale"),
            hold_s=_positive_seconds(config["hold_s"], "hold_s"),
            joint_indices=_joint_indices(config["joint_indices"]),
        )
        assert isinstance(mapping, TeleopMapping)
        return mapping


def driver_factory() -> TeleopDeviceDriverFactory:
    return VirtualDriverFactory()


def mapping_factory() -> TeleopMappingFactory:
    return JointAxesPoseMappingFactory()


def _scheduled_frame(device_id: str, value: object) -> _ScheduledFrame:
    if not isinstance(value, Mapping):
        raise TypeError("virtual scheduled frame must be a mapping")
    fields = {
        "axes",
        "buttons",
        "connected",
        "connection_epoch",
        "connection_quality",
        "delay_s",
        "poses",
        "sequence",
    }
    if frozenset(value) != fields:
        raise ValueError("virtual scheduled frame fields are invalid")
    raw_poses = value["poses"]
    if not isinstance(raw_poses, Mapping):
        raise TypeError("virtual frame poses must be a mapping")
    poses = {str(key): _pose(raw) for key, raw in raw_poses.items()}
    return _ScheduledFrame(
        delay_s=_nonnegative_seconds(value["delay_s"], "delay_s"),
        device_id=device_id,
        connection_epoch=_positive_int(value["connection_epoch"], "connection_epoch"),
        sequence=_positive_int(value["sequence"], "sequence"),
        connected=_boolean(value["connected"], "connected"),
        connection_quality=_connection_quality(value["connection_quality"]),
        axes=_axes(value["axes"]),
        buttons=_buttons(value["buttons"]),
        poses=poses,
    )


def _pose(value: object) -> DevicePose:
    if not isinstance(value, Mapping) or frozenset(value) != {"frame", "orientation_xyzw", "position_xyz_m"}:
        raise ValueError("virtual pose fields are invalid")
    position = value["position_xyz_m"]
    orientation = value["orientation_xyzw"]
    if type(position) not in {list, tuple} or type(orientation) not in {list, tuple}:
        raise TypeError("virtual pose vectors must be sequences")
    return DevicePose(
        cast(tuple[float, float, float], _float_tuple(position, 3, "pose position")),
        cast(tuple[float, float, float, float], _float_tuple(orientation, 4, "pose orientation")),
        _string(value["frame"], "pose frame"),
    )


def _axes(value: object) -> Mapping[str, float]:
    raw = _string_mapping(value, "axes")
    return {key: _finite(item, f"axis {key}") for key, item in raw.items()}


def _buttons(value: object) -> Mapping[str, bool]:
    raw = _string_mapping(value, "buttons")
    return {key: _boolean(item, f"button {key}") for key, item in raw.items()}


def _string_mapping(value: object, label: str) -> dict[str, object]:
    if not isinstance(value, Mapping):
        raise TypeError(f"virtual frame {label} must be a mapping")
    result: dict[str, object] = {}
    for key, item in value.items():
        if type(key) is not str:
            raise TypeError(f"virtual frame {label} must use string keys")
        result[key] = item
    return result


def _joint_values(value: object, expected_length: int) -> tuple[float, ...]:
    if isinstance(value, (str, bytes, Mapping)):
        raise TypeError("joint observation must be a finite seven-value vector")
    if not isinstance(value, Iterable):
        raise TypeError("joint observation must be a finite seven-value vector")
    try:
        items = tuple(value)
    except TypeError as error:
        raise TypeError("joint observation must be a finite seven-value vector") from error
    if len(items) != expected_length:
        raise ValueError("joint observation length differs from its canonical shape")
    return tuple(_finite(item, "joint observation") for item in items)


def _joint_indices(value: object) -> tuple[int, ...]:
    if not isinstance(value, (list, tuple)) or type(value) not in {list, tuple} or len(value) != 7:
        raise TypeError("joint_indices must contain exactly seven indexes")
    result: list[int] = []
    for item in value:
        if type(item) is not int or item < 0:
            raise ValueError("joint_indices must contain non-negative exact integers")
        result.append(item)
    if len(set(result)) != len(result):
        raise ValueError("joint_indices must be unique")
    return tuple(result)


def _float_tuple(value: object, length: int, label: str) -> tuple[float, ...]:
    if not isinstance(value, (list, tuple)) or type(value) not in {list, tuple} or len(value) != length:
        raise TypeError(f"{label} must contain exactly {length} values")
    return tuple(_finite(item, label) for item in value)


def _string(value: object, label: str) -> str:
    if type(value) is not str:
        raise TypeError(f"{label} must be a string")
    return value


def _boolean(value: object, label: str) -> bool:
    if type(value) is not bool:
        raise TypeError(f"{label} must be boolean")
    return value


def _positive_int(value: object, label: str) -> int:
    if type(value) is not int or value <= 0:
        raise ValueError(f"{label} must be a positive integer")
    return value


def _finite(value: object, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError(f"{label} must be finite numeric")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{label} must be finite numeric")
    return result


def _positive_seconds(value: object, label: str) -> float:
    result = _finite(value, label)
    if result <= 0.0:
        raise ValueError(f"{label} must be positive")
    return result


def _connection_quality(value: object) -> float:
    result = _finite(value, "connection_quality")
    if not 0.0 <= result <= 1.0:
        raise ValueError("connection_quality must be in [0,1]")
    return result


def _nonnegative_seconds(value: object, label: str) -> float:
    result = _finite(value, label)
    if result < 0.0:
        raise ValueError(f"{label} must be non-negative")
    return result


__all__ = (
    "DeterministicVirtualDriver",
    "JointAxesPoseMapping",
    "VirtualDriverFactory",
    "JointAxesPoseMappingFactory",
    "driver_factory",
    "mapping_factory",
)
