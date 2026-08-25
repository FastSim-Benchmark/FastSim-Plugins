"""Immutable public contracts for installable Teleop mappings."""

from __future__ import annotations

import hashlib
import json
import math
import re
from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType
from typing import Protocol, runtime_checkable

from fastsim_control_source_spi import ControlIntentBatch, ObservationView
from fastsim_teleop_driver_spi import DeviceFrame

TELEOP_MAPPING_SPI_VERSION = "fastsim-teleop-mapping/1"

_SIGNAL = re.compile(r"[a-z][a-z0-9_.-]{0,127}")
_COMPONENT = re.compile(r"teleop-mapping://[a-z0-9_.-]+/[a-z0-9_.-]+")
_VERSION = re.compile(r"(?:0|[1-9][0-9]*)(?:\.(?:0|[1-9][0-9]*)){2}(?:[-+][0-9A-Za-z.-]+)?")
_VERSIONED_ID = re.compile(r"[a-z][a-z0-9_.-]{0,127}@[1-9][0-9]*")


@dataclass(frozen=True, slots=True, order=True)
class MappingOutputCapability:
    binding_role: str
    resource_group: str
    controller_id: str
    command_space_id: str

    def __post_init__(self) -> None:
        _signal(self.binding_role, "mapping binding role")
        _signal(self.resource_group, "mapping resource group")
        _versioned_id(self.controller_id, "mapping controller")
        _versioned_id(self.command_space_id, "mapping command space")


@dataclass(frozen=True, slots=True)
class TeleopMappingDescriptor:
    component_id: str
    component_version: str
    distribution: str
    distribution_version: str
    entry_point_name: str
    entry_point_value: str
    required_axes: tuple[str, ...]
    required_buttons: tuple[str, ...]
    required_poses: tuple[str, ...]
    observation_channels: tuple[str, ...]
    outputs: tuple[MappingOutputCapability, ...]
    config_schema: Mapping[str, object]
    capability_digest: str | None = None
    api_version: str = TELEOP_MAPPING_SPI_VERSION

    def __post_init__(self) -> None:
        if type(self.component_id) is not str or _COMPONENT.fullmatch(self.component_id) is None:
            raise ValueError("mapping component ID must be teleop-mapping://namespace/name")
        _version(self.component_version, "mapping component version")
        _signal(self.distribution, "mapping distribution")
        _version(self.distribution_version, "mapping distribution version")
        _signal(self.entry_point_name, "mapping entry point name")
        _entry_point_value(self.entry_point_value, "mapping entry point value")
        object.__setattr__(self, "required_axes", _signals(self.required_axes, "mapping axes"))
        object.__setattr__(self, "required_buttons", _signals(self.required_buttons, "mapping buttons"))
        object.__setattr__(self, "required_poses", _signals(self.required_poses, "mapping poses"))
        object.__setattr__(
            self,
            "observation_channels",
            _signals(self.observation_channels, "mapping observation channels"),
        )
        if type(self.outputs) is not tuple or not self.outputs:
            raise TypeError("mapping descriptor outputs must be a non-empty tuple")
        if any(not isinstance(item, MappingOutputCapability) for item in self.outputs):
            raise TypeError("mapping descriptor output is invalid")
        if len(set(self.outputs)) != len(self.outputs) or self.outputs != tuple(sorted(self.outputs)):
            raise ValueError("mapping outputs must be unique and canonically sorted")
        object.__setattr__(self, "config_schema", _freeze_json_mapping(self.config_schema))
        if self.api_version != TELEOP_MAPPING_SPI_VERSION:
            raise ValueError("unsupported Teleop Mapping SPI version")
        computed = self.computed_capability_digest
        if self.capability_digest is not None and self.capability_digest != computed:
            raise ValueError("mapping capability digest differs from its canonical descriptor")

    @property
    def computed_capability_digest(self) -> str:
        payload = {
            "api_version": self.api_version,
            "component_id": self.component_id,
            "component_version": self.component_version,
            "config_schema": _plain_json(self.config_schema),
            "observation_channels": self.observation_channels,
            "outputs": [
                {
                    "binding_role": item.binding_role,
                    "command_space_id": item.command_space_id,
                    "controller_id": item.controller_id,
                    "resource_group": item.resource_group,
                }
                for item in self.outputs
            ],
            "required_axes": self.required_axes,
            "required_buttons": self.required_buttons,
            "required_poses": self.required_poses,
        }
        return _capability_digest(payload)


@runtime_checkable
class TeleopMapping(Protocol):
    @property
    def descriptor(self) -> TeleopMappingDescriptor: ...

    def reset(self) -> None: ...

    def map_frame(self, frame: DeviceFrame, observation: ObservationView) -> ControlIntentBatch | None: ...

    def close(self) -> None: ...


@runtime_checkable
class TeleopMappingFactory(Protocol):
    @property
    def descriptor(self) -> TeleopMappingDescriptor: ...

    def create(self, config: Mapping[str, object]) -> TeleopMapping: ...


def _signal(value: object, label: str) -> str:
    if type(value) is not str or _SIGNAL.fullmatch(value) is None:
        raise ValueError(f"{label} must be a stable signal identifier")
    return value


def _versioned_id(value: object, label: str) -> str:
    if type(value) is not str or _VERSIONED_ID.fullmatch(value) is None:
        raise ValueError(f"{label} must be a versioned identifier")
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


def _signals(values: object, label: str) -> tuple[str, ...]:
    if type(values) is not tuple:
        raise TypeError(f"{label} must be a tuple")
    normalized = tuple(_signal(value, label) for value in values)
    if len(set(normalized)) != len(normalized) or normalized != tuple(sorted(normalized)):
        raise ValueError(f"{label} must be unique and canonically sorted")
    return normalized


def _freeze_json_mapping(value: Mapping[str, object]) -> Mapping[str, object]:
    if not isinstance(value, Mapping):
        raise TypeError("mapping config schema must be a mapping")
    result: dict[str, object] = {}
    keys = tuple(value)
    if any(type(key) is not str for key in keys):
        raise TypeError("portable descriptor mapping keys must be strings")
    for key in sorted(keys):
        result[key] = _freeze_json(value[key])
    return MappingProxyType(result)


def _freeze_json(value: object) -> object:
    if value is None or type(value) in {str, bool, int}:
        return value
    if type(value) is float:
        if not math.isfinite(value):
            raise ValueError("portable descriptor values must be finite")
        return value
    if isinstance(value, Mapping):
        return _freeze_json_mapping(value)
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
    "TELEOP_MAPPING_SPI_VERSION",
    "MappingOutputCapability",
    "TeleopMapping",
    "TeleopMappingDescriptor",
    "TeleopMappingFactory",
)
