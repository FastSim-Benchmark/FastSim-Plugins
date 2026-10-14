"""Absolute glove joint positions from calibrated encoder deltas in degrees."""

from __future__ import annotations

import math
import re
import time
from collections.abc import Mapping
from dataclasses import dataclass

from fastsim_control_source_spi import ControlIntent, ControlIntentBatch, IntentFrame, ObservationView
from fastsim_teleop_driver_spi import DeviceFrame
from fastsim_teleop_mapping_spi import (
    MappingOutputCapability,
    TeleopMapping,
    TeleopMappingDescriptor,
)

_JOINT_PATTERN = r"^[A-Za-z_][A-Za-z0-9_]*$"
_JOINT_NAME = re.compile(_JOINT_PATTERN)
GLOVE_AXES = tuple(
    sorted(
        f"axis.{group}{index}"
        for group, count in (("thumb", 5), ("index", 5), ("middle", 5), ("ring", 5), ("pinky", 4), ("wrist", 4))
        for index in range(1, count + 1)
    )
)
_CHANNEL_SCHEMA: dict[str, object] = {
    "type": "object",
    "properties": {
        "joint_name": {"type": "string"},
        "sign": {"type": "number", "enum": [-1, 1]},
        "model_zero_rad": {"type": "number"},
    },
    "required": ["joint_name", "sign", "model_zero_rad"],
    "additionalProperties": False,
}
MAPPING_CONFIG_SCHEMA: dict[str, object] = {
    "type": "object",
    "properties": {
        "binding_role": {"type": "string", "enum": ["robot"]},
        "resource_group": {"type": "string", "enum": ["glove"]},
        "joint_names": {
            "type": "array",
            "items": {"type": "string"},
            "minItems": 29,
            "maxItems": 29,
            "uniqueItems": True,
        },
        "channels": {
            "type": "object",
            "properties": {axis: _CHANNEL_SCHEMA for axis in GLOVE_AXES},
            "required": list(GLOVE_AXES),
            "additionalProperties": False,
        },
        "unobserved": {
            "type": "object",
            "properties": {
                "joint_name": {"type": "string"},
                "position_rad": {"type": "number"},
            },
            "required": ["joint_name", "position_rad"],
            "additionalProperties": False,
        },
        "limits_rad": {
            "type": "object",
            "additionalProperties": {
                "type": "array",
                "items": {"type": "number"},
                "minItems": 2,
                "maxItems": 2,
            },
        },
        "hold_s": {"type": "number", "exclusiveMinimum": 0, "maximum": 1},
    },
    "required": ["binding_role", "resource_group", "joint_names", "channels", "unobserved", "limits_rad", "hold_s"],
    "additionalProperties": False,
}
_OUTPUT = MappingOutputCapability(
    binding_role="robot",
    resource_group="glove",
    controller_id="joint.passthrough@1",
    command_space_id="joint.position@1",
)
_DESCRIPTOR = TeleopMappingDescriptor(
    component_id="teleop-mapping://fastsim/capture-glove-joints",
    component_version="0.1.0",
    distribution="fastsim-teleop-capture-glove",
    distribution_version="0.1.0",
    entry_point_name="fastsim.capture_glove_joints",
    entry_point_value="fastsim_teleop_capture_glove:mapping_factory",
    required_axes=GLOVE_AXES,
    required_buttons=(),
    required_poses=(),
    observation_channels=(),
    outputs=(_OUTPUT,),
    config_schema=MAPPING_CONFIG_SCHEMA,
)


@dataclass(frozen=True, slots=True)
class _ChannelBinding:
    axis: str
    joint_index: int
    sign: float
    model_zero_rad: float


class CaptureGloveMapping:
    """Emit all 29 absolute joints without using or accumulating robot state."""

    def __init__(
        self,
        *,
        joint_names: tuple[str, ...],
        channels: tuple[_ChannelBinding, ...],
        unobserved_index: int,
        unobserved_position_rad: float,
        limits_rad: tuple[tuple[float, float], ...],
        hold_s: float,
    ) -> None:
        self._joint_names = joint_names
        self._channels = channels
        self._unobserved_index = unobserved_index
        self._unobserved_position_rad = unobserved_position_rad
        self._limits_rad = limits_rad
        self._hold_s = hold_s
        self._closed = False

    @property
    def descriptor(self) -> TeleopMappingDescriptor:
        return _DESCRIPTOR

    def reset(self) -> None:
        if self._closed:
            raise RuntimeError("capture glove mapping is closed")

    def map_frame(self, frame: DeviceFrame, observation: ObservationView) -> ControlIntentBatch | None:
        if self._closed:
            raise RuntimeError("capture glove mapping is closed")
        if not isinstance(frame, DeviceFrame) or not isinstance(observation, ObservationView):
            raise TypeError("capture glove mapping requires DeviceFrame and ObservationView")
        if not frame.connected:
            return None
        if frozenset(frame.axes) != frozenset(GLOVE_AXES):
            raise ValueError("capture glove mapping requires exactly its 28 declared device axes")
        target = [0.0] * len(self._joint_names)
        target[self._unobserved_index] = self._unobserved_position_rad
        for binding in self._channels:
            delta_deg = _finite(frame.axes[binding.axis], binding.axis)
            if not -180.0 <= delta_deg < 180.0:
                raise ValueError(f"{binding.axis} shortest encoder delta must be in [-180,180) degrees")
            target[binding.joint_index] = binding.model_zero_rad + binding.sign * math.radians(delta_deg)
        for index, (position, (lower, upper)) in enumerate(zip(target, self._limits_rad, strict=True)):
            if not lower <= position <= upper:
                raise ValueError(
                    f"joint {self._joint_names[index]!r} position {position} rad is outside [{lower},{upper}]"
                )
        values = tuple(target)
        prefix = f"capture-glove-{frame.connection_epoch}-{frame.sequence}"
        intent = ControlIntent(
            intent_id=f"{prefix}-glove",
            binding_role=_OUTPUT.binding_role,
            resource_group=_OUTPUT.resource_group,
            controller_id=_OUTPUT.controller_id,
            command_space_id=_OUTPUT.command_space_id,
            frames=(
                IntentFrame(0.0, values, ("rad",) * len(values)),
                IntentFrame(self._hold_s, values, ("rad",) * len(values)),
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


class CaptureGloveMappingFactory:
    @property
    def descriptor(self) -> TeleopMappingDescriptor:
        return _DESCRIPTOR

    def create(self, config: Mapping[str, object]) -> TeleopMapping:
        fields = {"binding_role", "resource_group", "joint_names", "channels", "unobserved", "limits_rad", "hold_s"}
        raw = _fields(config, fields, "capture glove mapping config")
        if raw["binding_role"] != "robot" or raw["resource_group"] != "glove":
            raise ValueError("capture glove mapping requires binding_role=robot and resource_group=glove")
        joint_names = tuple(_joint_name(value) for value in _sequence(raw["joint_names"], 29, "joint_names"))
        if len(set(joint_names)) != 29:
            raise ValueError("joint_names must contain 29 unique joint names")
        joint_indices = {name: index for index, name in enumerate(joint_names)}
        raw_limits = _fields(raw["limits_rad"], set(joint_names), "limits_rad")
        limits: list[tuple[float, float]] = []
        for name in joint_names:
            bounds = _sequence(raw_limits[name], 2, f"limits_rad for {name}")
            lower, upper = (_finite(value, f"limits_rad for {name}") for value in bounds)
            if lower > upper:
                raise ValueError(f"limits_rad for {name} must have lower <= upper")
            limits.append((lower, upper))
        raw_channels = _fields(raw["channels"], set(GLOVE_AXES), "channels")
        channels: list[_ChannelBinding] = []
        channel_joints: set[str] = set()
        for axis in GLOVE_AXES:
            channel = _fields(raw_channels[axis], {"joint_name", "sign", "model_zero_rad"}, f"channel {axis}")
            name = _joint_name(channel["joint_name"])
            if name not in joint_indices or name in channel_joints:
                raise ValueError("channels must reference 28 unique members of joint_names")
            channel_joints.add(name)
            sign = _finite(channel["sign"], f"sign for {axis}")
            if sign not in {-1.0, 1.0}:
                raise ValueError(f"sign for {axis} must be +1 or -1")
            channels.append(
                _ChannelBinding(axis, joint_indices[name], sign, _finite(channel["model_zero_rad"], "model_zero_rad"))
            )
        raw_unobserved = _fields(raw["unobserved"], {"joint_name", "position_rad"}, "unobserved")
        unobserved_name = _joint_name(raw_unobserved["joint_name"])
        if set(joint_names) - channel_joints != {unobserved_name}:
            raise ValueError("unobserved must identify exactly the joint without a device channel")
        unobserved_index = joint_indices[unobserved_name]
        unobserved_position = _finite(raw_unobserved["position_rad"], "unobserved position_rad")
        lower, upper = limits[unobserved_index]
        if not lower <= unobserved_position <= upper:
            raise ValueError("unobserved position_rad is outside its configured limits_rad")
        hold_s = _finite(raw["hold_s"], "hold_s")
        if not 0.0 < hold_s <= 1.0:
            raise ValueError("hold_s must be in (0,1] seconds")
        return CaptureGloveMapping(
            joint_names=joint_names,
            channels=tuple(channels),
            unobserved_index=unobserved_index,
            unobserved_position_rad=unobserved_position,
            limits_rad=tuple(limits),
            hold_s=hold_s,
        )


def _fields(value: object, expected: set[str], label: str) -> Mapping[str, object]:
    if not isinstance(value, Mapping) or frozenset(value) != expected:
        raise ValueError(f"{label} requires exactly {', '.join(sorted(expected))}")
    return value


def _sequence(value: object, length: int, label: str) -> list[object] | tuple[object, ...]:
    if type(value) not in {list, tuple} or len(value) != length:  # type: ignore[arg-type]
        raise ValueError(f"{label} must contain exactly {length} items")
    return value  # type: ignore[return-value]


def _joint_name(value: object) -> str:
    if type(value) is not str or _JOINT_NAME.fullmatch(value) is None:
        raise ValueError("joint_name must be a valid joint identifier")
    return value


def _finite(value: object, label: str) -> float:
    if type(value) not in {int, float}:
        raise ValueError(f"{label} must be a finite number")
    try:
        result = float(value)  # type: ignore[arg-type]
    except OverflowError as error:
        raise ValueError(f"{label} must be a finite number") from error
    if not math.isfinite(result):
        raise ValueError(f"{label} must be a finite number")
    return result


def mapping_factory() -> CaptureGloveMappingFactory:
    return CaptureGloveMappingFactory()


__all__ = (
    "GLOVE_AXES",
    "MAPPING_CONFIG_SCHEMA",
    "CaptureGloveMapping",
    "CaptureGloveMappingFactory",
    "mapping_factory",
)
