"""Semantic model adapter descriptors and protocols."""

from __future__ import annotations

import hashlib
import json
import math
import re
from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Protocol, runtime_checkable

from fastsim_control_source_spi import ControlIntentBatch, ObservationView, PortableValue
from fastsim_model_transport_spi import InferenceRequest, InferenceResponse

MODEL_ADAPTER_API_VERSION = "fastsim-model-adapter/1"
_IDENTIFIER = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:/@-]{0,255}$")
_CAPABILITY_DIGEST = re.compile(r"^sha256:[0-9a-f]{64}$")


class ModelAdapterContractError(ValueError):
    """A semantic model adapter descriptor or result is invalid."""


@dataclass(frozen=True, slots=True)
class ModelAdapterDescriptor:
    component_id: str
    component_version: str
    required_observation_channels: tuple[str, ...]
    request_codecs: tuple[str, ...]
    response_codecs: tuple[str, ...]
    output_capabilities: tuple[str, ...]
    optional_observation_channels: tuple[str, ...] = ()
    accepts_scenario: bool = False
    config_schema: Mapping[str, PortableValue] = field(default_factory=dict)
    distribution: str | None = None
    distribution_version: str | None = None
    entry_point_name: str | None = None
    entry_point_value: str | None = None
    capability_digest: str | None = None
    api_version: str = MODEL_ADAPTER_API_VERSION

    def __post_init__(self) -> None:
        object.__setattr__(self, "api_version", _exact(self.api_version, MODEL_ADAPTER_API_VERSION))
        component_id = _identifier(self.component_id, "component_id")
        if not component_id.startswith("model-adapter://"):
            raise ModelAdapterContractError("model adapter component ID must use model-adapter://")
        object.__setattr__(self, "component_id", component_id)
        object.__setattr__(self, "component_version", _identifier(self.component_version, "component_version"))
        for name in (
            "required_observation_channels",
            "optional_observation_channels",
            "request_codecs",
            "response_codecs",
            "output_capabilities",
        ):
            values = tuple(_identifier(item, name) for item in getattr(self, name))
            if name in {"request_codecs", "response_codecs", "output_capabilities"} and not values:
                raise ModelAdapterContractError(f"{name} cannot be empty")
            if len(set(values)) != len(values):
                raise ModelAdapterContractError(f"{name} contains duplicate values")
            object.__setattr__(self, name, values)
        overlap = set(self.required_observation_channels).intersection(self.optional_observation_channels)
        if overlap:
            raise ModelAdapterContractError("required and optional observation channels overlap")
        if type(self.accepts_scenario) is not bool:
            raise ModelAdapterContractError("accepts_scenario must be bool")
        object.__setattr__(self, "config_schema", _freeze_mapping(self.config_schema, "config_schema"))
        for name in ("distribution", "distribution_version", "entry_point_name", "entry_point_value"):
            value = getattr(self, name)
            object.__setattr__(self, name, None if value is None else _identifier(value, name))
        if self.capability_digest is not None and (
            type(self.capability_digest) is not str or _CAPABILITY_DIGEST.fullmatch(self.capability_digest) is None
        ):
            raise ModelAdapterContractError("capability_digest must use sha256:<lowercase-hex>")


@runtime_checkable
class ModelSemanticAdapter(Protocol):
    @property
    def descriptor(self) -> ModelAdapterDescriptor: ...

    def build_request(
        self,
        observation: ObservationView,
        *,
        request_id: str,
        trace_id: str,
        created_monotonic_ns: int,
        deadline_monotonic_ns: int,
    ) -> InferenceRequest: ...

    def decode_response(
        self,
        response: InferenceResponse,
        *,
        observation: ObservationView,
    ) -> ControlIntentBatch: ...

    def reset(self, *, run_id: str, generation: int) -> None: ...

    def close(self) -> None: ...


@runtime_checkable
class ModelSemanticAdapterFactory(Protocol):
    @property
    def descriptor(self) -> ModelAdapterDescriptor: ...

    def create(self, config: Mapping[str, object]) -> ModelSemanticAdapter: ...


def negotiate_model_components(
    adapter: ModelAdapterDescriptor,
    transport_request_codecs: tuple[str, ...],
    transport_response_codecs: tuple[str, ...],
) -> tuple[str, str]:
    """Choose the first adapter-preferred codec pair supported by a transport."""

    if not isinstance(adapter, ModelAdapterDescriptor):
        raise TypeError("model capability negotiation requires ModelAdapterDescriptor")
    request = next((codec for codec in adapter.request_codecs if codec in transport_request_codecs), None)
    response = next((codec for codec in adapter.response_codecs if codec in transport_response_codecs), None)
    if request is None or response is None:
        raise ModelAdapterContractError("model adapter and transport have no compatible codecs")
    return request, response


def model_adapter_capability_digest(descriptor: ModelAdapterDescriptor) -> str:
    """Compute the lock digest over adapter behavior, excluding provenance."""

    if not isinstance(descriptor, ModelAdapterDescriptor):
        raise TypeError("capability digest requires ModelAdapterDescriptor")
    value = {
        "api_version": descriptor.api_version,
        "component_id": descriptor.component_id,
        "component_version": descriptor.component_version,
        "required_observation_channels": descriptor.required_observation_channels,
        "optional_observation_channels": descriptor.optional_observation_channels,
        "request_codecs": descriptor.request_codecs,
        "response_codecs": descriptor.response_codecs,
        "output_capabilities": descriptor.output_capabilities,
        "accepts_scenario": descriptor.accepts_scenario,
        "config_schema": _plain(descriptor.config_schema),
    }
    encoded = json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True, allow_nan=False).encode()
    return f"sha256:{hashlib.sha256(encoded).hexdigest()}"


def _freeze_mapping(value: Mapping[str, object], label: str) -> Mapping[str, PortableValue]:
    if not isinstance(value, Mapping):
        raise TypeError(f"{label} must be a mapping")
    frozen: dict[str, PortableValue] = {}
    for key, item in value.items():
        if type(key) is not str:
            raise ModelAdapterContractError(f"{label} keys must be exact strings")
        frozen[key] = _freeze_portable(item, label)
    return MappingProxyType(frozen)


def _freeze_portable(value: object, label: str) -> PortableValue:
    if value is None or type(value) in {bool, int, str}:
        return value  # type: ignore[return-value]
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ModelAdapterContractError(f"{label} contains non-finite numeric data")
        return float(value)
    if isinstance(value, Mapping):
        return _freeze_mapping(value, label)
    if isinstance(value, (tuple, list)):
        return tuple(_freeze_portable(item, label) for item in value)
    raise ModelAdapterContractError(f"{label} contains a non-portable value")


def _plain(value: PortableValue) -> object:
    if isinstance(value, Mapping):
        return {key: _plain(item) for key, item in value.items()}
    if isinstance(value, tuple):
        return [_plain(item) for item in value]
    return value


def _identifier(value: object, label: str) -> str:
    if type(value) is not str or _IDENTIFIER.fullmatch(value) is None:
        raise ModelAdapterContractError(f"{label} must be a stable non-empty identifier")
    return value


def _exact(value: object, expected: str) -> str:
    if type(value) is not str or value != expected:
        raise ModelAdapterContractError(f"adapter API version must be exactly {expected!r}")
    return value


__all__ = (
    "MODEL_ADAPTER_API_VERSION",
    "ModelAdapterContractError",
    "ModelAdapterDescriptor",
    "ModelSemanticAdapter",
    "ModelSemanticAdapterFactory",
    "model_adapter_capability_digest",
    "negotiate_model_components",
)
