"""Immutable public contracts for installable Teleop device drivers."""

from __future__ import annotations

import hashlib
import json
import math
import re
from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Protocol, runtime_checkable

TELEOP_DRIVER_SPI_VERSION = "fastsim-teleop-driver/1"
DEVICE_FRAME_SCHEMA_VERSION = "fastsim.device-frame/1"

_SIGNAL = re.compile(r"[a-z][a-z0-9_.-]{0,127}")
_COMPONENT = re.compile(r"teleop-driver://[a-z0-9_.-]+/[a-z0-9_.-]+")
_VERSION = re.compile(r"(?:0|[1-9][0-9]*)(?:\.(?:0|[1-9][0-9]*)){2}(?:[-+][0-9A-Za-z.-]+)?")


@dataclass(frozen=True, slots=True)
class DevicePose:
    """One device-space pose; it carries no robot or simulator authority."""

    position_xyz_m: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float]
    frame: str

    def __post_init__(self) -> None:
        object.__setattr__(self, "position_xyz_m", _finite_tuple(self.position_xyz_m, 3, "pose position"))
        orientation = _finite_tuple(self.orientation_xyzw, 4, "pose orientation")
        norm = math.sqrt(sum(value * value for value in orientation))
        if abs(norm - 1.0) > 1e-6:
            raise ValueError("pose orientation quaternion must be unit length")
        object.__setattr__(self, "orientation_xyzw", orientation)
        _signal(self.frame, "pose frame")


@dataclass(frozen=True, slots=True)
class DeviceFrame:
    """Versioned, immutable output from a Driver's bounded frame stream."""

    device_id: str
    connection_epoch: int
    sequence: int
    captured_monotonic_ns: int
    connected: bool
    connection_quality: float
    axes: Mapping[str, float] = field(default_factory=dict)
    buttons: Mapping[str, bool] = field(default_factory=dict)
    poses: Mapping[str, DevicePose] = field(default_factory=dict)
    schema_version: str = DEVICE_FRAME_SCHEMA_VERSION

    def __post_init__(self) -> None:
        _signal(self.device_id, "device ID")
        _positive_int(self.connection_epoch, "connection epoch")
        _positive_int(self.sequence, "device sequence")
        _positive_int(self.captured_monotonic_ns, "device capture timestamp")
        if type(self.connected) is not bool:
            raise TypeError("device connected flag must be boolean")
        quality = _finite(self.connection_quality, "connection quality")
        if not 0.0 <= quality <= 1.0:
            raise ValueError("connection quality must be in [0,1]")
        object.__setattr__(self, "connection_quality", quality)
        axes = _freeze_axes(self.axes)
        buttons = _freeze_buttons(self.buttons)
        poses = _freeze_poses(self.poses)
        if not self.connected and (axes or buttons or poses):
            raise ValueError("a disconnected DeviceFrame cannot carry live signals")
        object.__setattr__(self, "axes", axes)
        object.__setattr__(self, "buttons", buttons)
        object.__setattr__(self, "poses", poses)
        if self.schema_version != DEVICE_FRAME_SCHEMA_VERSION:
            raise ValueError("unsupported DeviceFrame schema version")


@dataclass(frozen=True, slots=True)
class DriverCapabilities:
    axes: tuple[str, ...] = ()
    buttons: tuple[str, ...] = ()
    poses: tuple[str, ...] = ()
    haptics: bool = False
    exclusive: bool = True

    def __post_init__(self) -> None:
        object.__setattr__(self, "axes", _signals(self.axes, "driver axes"))
        object.__setattr__(self, "buttons", _signals(self.buttons, "driver buttons"))
        object.__setattr__(self, "poses", _signals(self.poses, "driver poses"))
        if type(self.haptics) is not bool or type(self.exclusive) is not bool:
            raise TypeError("driver haptics/exclusive capabilities must be boolean")


@dataclass(frozen=True, slots=True)
class TeleopDeviceDriverDescriptor:
    component_id: str
    component_version: str
    distribution: str
    distribution_version: str
    entry_point_name: str
    entry_point_value: str
    capabilities: DriverCapabilities
    config_schema: Mapping[str, object]
    capability_digest: str | None = None
    api_version: str = TELEOP_DRIVER_SPI_VERSION

    def __post_init__(self) -> None:
        if type(self.component_id) is not str or _COMPONENT.fullmatch(self.component_id) is None:
            raise ValueError("driver component ID must be teleop-driver://namespace/name")
        _version(self.component_version, "driver component version")
        _signal(self.distribution, "driver distribution")
        _version(self.distribution_version, "driver distribution version")
        _signal(self.entry_point_name, "driver entry point name")
        _entry_point_value(self.entry_point_value, "driver entry point value")
        if not isinstance(self.capabilities, DriverCapabilities):
            raise TypeError("driver descriptor requires DriverCapabilities")
        frozen = _freeze_json_mapping(self.config_schema, "driver config schema")
        object.__setattr__(self, "config_schema", frozen)
        if self.api_version != TELEOP_DRIVER_SPI_VERSION:
            raise ValueError("unsupported Teleop Driver SPI version")
        computed = self.computed_capability_digest
        if self.capability_digest is not None and self.capability_digest != computed:
            raise ValueError("driver capability digest differs from its canonical descriptor")

    @property
    def computed_capability_digest(self) -> str:
        payload = {
            "api_version": self.api_version,
            "capabilities": {
                "axes": self.capabilities.axes,
                "buttons": self.capabilities.buttons,
                "exclusive": self.capabilities.exclusive,
                "haptics": self.capabilities.haptics,
                "poses": self.capabilities.poses,
            },
            "component_id": self.component_id,
            "component_version": self.component_version,
            "config_schema": _plain_json(self.config_schema),
        }
        return _capability_digest(payload)


@dataclass(frozen=True, slots=True)
class DriverHealth:
    device_id: str
    connected: bool
    connection_epoch: int
    last_sequence: int | None
    queue_depth: int
    dropped_frames: int
    error_code: str | None = None

    def __post_init__(self) -> None:
        _signal(self.device_id, "device ID")
        if type(self.connected) is not bool:
            raise TypeError("driver health connected flag must be boolean")
        _positive_int(self.connection_epoch, "connection epoch")
        if self.last_sequence is not None:
            _positive_int(self.last_sequence, "last device sequence")
        _nonnegative_int(self.queue_depth, "driver queue depth")
        _nonnegative_int(self.dropped_frames, "driver dropped frames")
        if self.error_code is not None:
            _signal(self.error_code, "driver error code")


@runtime_checkable
class TeleopDeviceDriver(Protocol):
    @property
    def descriptor(self) -> TeleopDeviceDriverDescriptor: ...

    @property
    def health(self) -> DriverHealth: ...

    async def open(self) -> None: ...

    async def read_frame(self, timeout_s: float) -> DeviceFrame: ...

    async def close(self) -> None: ...


@runtime_checkable
class TeleopDeviceDriverFactory(Protocol):
    @property
    def descriptor(self) -> TeleopDeviceDriverDescriptor: ...

    def create(self, config: Mapping[str, object]) -> TeleopDeviceDriver: ...


def _signal(value: object, label: str) -> str:
    if type(value) is not str or _SIGNAL.fullmatch(value) is None:
        raise ValueError(f"{label} must be a stable signal identifier")
    return value


def _version(value: object, label: str) -> str:
    if type(value) is not str or _VERSION.fullmatch(value) is None:
        raise ValueError(f"{label} must be a semantic version")
    return value


def _entry_point_value(value: object, label: str) -> str:
    if type(value) is not str or value.count(":") != 1:
        raise ValueError(f"{label} must be an exact module:attribute reference")
    module, attribute = value.split(":", 1)
    if not module or not attribute or any(not part.isidentifier() for part in (*module.split("."), attribute)):
        raise ValueError(f"{label} must be an exact module:attribute reference")
    return value


def _positive_int(value: object, label: str) -> int:
    if type(value) is not int or value <= 0:
        raise ValueError(f"{label} must be a positive integer")
    return value


def _nonnegative_int(value: object, label: str) -> int:
    if type(value) is not int or value < 0:
        raise ValueError(f"{label} must be a non-negative integer")
    return value


def _finite(value: object, label: str) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool) or type(value) not in {int, float}:
        raise ValueError(f"{label} must be a finite exact number")
    if not math.isfinite(value):
        raise ValueError(f"{label} must be a finite exact number")
    return float(value)


def _finite_tuple(value: object, length: int, label: str) -> tuple[float, ...]:
    if type(value) is not tuple or len(value) != length:
        raise TypeError(f"{label} must be a {length}-tuple")
    return tuple(_finite(item, label) for item in value)


def _signals(values: object, label: str) -> tuple[str, ...]:
    if type(values) is not tuple:
        raise TypeError(f"{label} must be a tuple")
    normalized = tuple(_signal(value, label) for value in values)
    if len(set(normalized)) != len(normalized) or normalized != tuple(sorted(normalized)):
        raise ValueError(f"{label} must be unique and canonically sorted")
    return normalized


def _freeze_axes(values: Mapping[str, float]) -> Mapping[str, float]:
    if not isinstance(values, Mapping):
        raise TypeError("device axes must be a mapping")
    keys = tuple(values)
    if any(type(key) is not str for key in keys):
        raise TypeError("device axis names must be strings")
    result: dict[str, float] = {}
    for key in sorted(keys):
        _signal(key, "axis")
        result[key] = _finite(values[key], f"axis {key}")
    return MappingProxyType(result)


def _freeze_buttons(values: Mapping[str, bool]) -> Mapping[str, bool]:
    if not isinstance(values, Mapping):
        raise TypeError("device buttons must be a mapping")
    keys = tuple(values)
    if any(type(key) is not str for key in keys):
        raise TypeError("device button names must be strings")
    result: dict[str, bool] = {}
    for key in sorted(keys):
        _signal(key, "button")
        if type(values[key]) is not bool:
            raise TypeError(f"button {key!r} must be boolean")
        result[key] = values[key]
    return MappingProxyType(result)


def _freeze_poses(values: Mapping[str, DevicePose]) -> Mapping[str, DevicePose]:
    if not isinstance(values, Mapping):
        raise TypeError("device poses must be a mapping")
    keys = tuple(values)
    if any(type(key) is not str for key in keys):
        raise TypeError("device pose names must be strings")
    result: dict[str, DevicePose] = {}
    for key in sorted(keys):
        _signal(key, "pose")
        pose = values[key]
        if not isinstance(pose, DevicePose):
            raise TypeError(f"pose {key!r} must be DevicePose")
        result[key] = pose
    return MappingProxyType(result)


def _freeze_json_mapping(value: Mapping[str, object], label: str) -> Mapping[str, object]:
    if not isinstance(value, Mapping):
        raise TypeError(f"{label} must be a mapping")
    frozen = _freeze_json(value)
    if not isinstance(frozen, Mapping):
        raise TypeError(f"{label} must be a mapping")
    return frozen


def _freeze_json(value: object) -> object:
    if value is None or type(value) in {str, bool, int}:
        return value
    if type(value) is float:
        if not math.isfinite(value):
            raise ValueError("portable descriptor values must be finite")
        return value
    if isinstance(value, Mapping):
        result: dict[str, object] = {}
        for key in sorted(value):
            if type(key) is not str:
                raise TypeError("portable descriptor mapping keys must be strings")
            result[key] = _freeze_json(value[key])
        return MappingProxyType(result)
    if isinstance(value, (list, tuple)) and type(value) in {list, tuple}:
        return tuple(_freeze_json(item) for item in value)
    raise TypeError(f"unsupported portable descriptor value {type(value).__name__}")


def _plain_json(value: object) -> object:
    if isinstance(value, Mapping):
        return {key: _plain_json(item) for key, item in value.items()}
    if type(value) is tuple:
        return [_plain_json(item) for item in value]
    return value


def _capability_digest(payload: Mapping[str, object]) -> str:
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False)
    return f"sha256:{hashlib.sha256(encoded.encode('utf-8')).hexdigest()}"


__all__ = (
    "DEVICE_FRAME_SCHEMA_VERSION",
    "TELEOP_DRIVER_SPI_VERSION",
    "DeviceFrame",
    "DevicePose",
    "DriverCapabilities",
    "DriverHealth",
    "TeleopDeviceDriver",
    "TeleopDeviceDriverDescriptor",
    "TeleopDeviceDriverFactory",
)
