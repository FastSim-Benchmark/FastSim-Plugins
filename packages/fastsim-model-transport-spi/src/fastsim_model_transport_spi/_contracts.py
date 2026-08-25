"""Versioned, semantic-neutral model transport contracts."""

from __future__ import annotations

import hashlib
import json
import math
import re
from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Protocol, TypeAlias, runtime_checkable

from fastsim_control_source_spi import PortableValue

MODEL_TRANSPORT_API_VERSION = "fastsim-model-transport/1"
INFERENCE_REQUEST_SCHEMA_VERSION = "fastsim.model-inference-request/1"
INFERENCE_RESPONSE_SCHEMA_VERSION = "fastsim.model-inference-response/1"

_IDENTIFIER = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:/@-]{0,255}$")
_CAPABILITY_DIGEST = re.compile(r"^sha256:[0-9a-f]{64}$")
InferencePayload: TypeAlias = bytes | Mapping[str, PortableValue]


class ModelTransportContractError(ValueError):
    """A model transport descriptor or wire envelope is invalid."""


@dataclass(frozen=True, slots=True)
class InferenceRequest:
    request_id: str
    trace_id: str
    run_id: str
    generation: int
    observation_id: str
    created_monotonic_ns: int
    deadline_monotonic_ns: int
    payload_codec: str
    payload: InferencePayload
    metadata: Mapping[str, PortableValue] = field(default_factory=dict)
    schema_version: str = INFERENCE_REQUEST_SCHEMA_VERSION

    def __post_init__(self) -> None:
        object.__setattr__(self, "schema_version", _exact(self.schema_version, INFERENCE_REQUEST_SCHEMA_VERSION))
        for name in ("request_id", "trace_id", "run_id", "observation_id", "payload_codec"):
            object.__setattr__(self, name, _identifier(getattr(self, name), name))
        generation = _positive_int(self.generation, "generation")
        created = _positive_int(self.created_monotonic_ns, "created_monotonic_ns")
        deadline = _positive_int(self.deadline_monotonic_ns, "deadline_monotonic_ns")
        if deadline <= created:
            raise ModelTransportContractError("inference deadline must be later than request creation")
        object.__setattr__(self, "generation", generation)
        object.__setattr__(self, "created_monotonic_ns", created)
        object.__setattr__(self, "deadline_monotonic_ns", deadline)
        object.__setattr__(self, "payload", _freeze_payload(self.payload, "payload"))
        object.__setattr__(self, "metadata", _freeze_mapping(self.metadata, "metadata"))


@dataclass(frozen=True, slots=True)
class InferenceResponse:
    """Transport response whose produced timestamp belongs to the peer clock.

    ``produced_monotonic_ns`` is useful for peer-local diagnostics only. A Host
    must capture its own receive timestamp for deadlines and Control provenance;
    monotonic clock origins are not comparable across processes or machines.
    """

    response_id: str
    request_id: str
    trace_id: str
    run_id: str
    generation: int
    observation_id: str
    produced_monotonic_ns: int
    payload_codec: str
    payload: InferencePayload | None
    status: str = "ok"
    error_code: str | None = None
    error_message: str | None = None
    metadata: Mapping[str, PortableValue] = field(default_factory=dict)
    schema_version: str = INFERENCE_RESPONSE_SCHEMA_VERSION

    def __post_init__(self) -> None:
        object.__setattr__(self, "schema_version", _exact(self.schema_version, INFERENCE_RESPONSE_SCHEMA_VERSION))
        for name in ("response_id", "request_id", "trace_id", "run_id", "observation_id", "payload_codec"):
            object.__setattr__(self, name, _identifier(getattr(self, name), name))
        object.__setattr__(self, "generation", _positive_int(self.generation, "generation"))
        object.__setattr__(
            self,
            "produced_monotonic_ns",
            _positive_int(self.produced_monotonic_ns, "produced_monotonic_ns"),
        )
        if self.status not in {"ok", "error", "cancelled"} or type(self.status) is not str:
            raise ModelTransportContractError("inference response status is invalid")
        error_code = _optional_text(self.error_code, "error_code", 128)
        error_message = _optional_text(self.error_message, "error_message", 2048)
        if self.status == "ok":
            if self.payload is None or error_code is not None or error_message is not None:
                raise ModelTransportContractError("successful inference requires payload and no error")
        elif error_code is None or self.payload is not None:
            raise ModelTransportContractError("failed/cancelled inference requires an error code and no payload")
        object.__setattr__(self, "payload", None if self.payload is None else _freeze_payload(self.payload, "payload"))
        object.__setattr__(self, "error_code", error_code)
        object.__setattr__(self, "error_message", error_message)
        object.__setattr__(self, "metadata", _freeze_mapping(self.metadata, "metadata"))

    def require_success(self) -> InferenceResponse:
        if self.status != "ok":
            raise ModelTransportContractError(f"inference response failed with {self.error_code}")
        return self


@dataclass(frozen=True, slots=True)
class ModelTransportDescriptor:
    component_id: str
    component_version: str
    request_codecs: tuple[str, ...]
    response_codecs: tuple[str, ...]
    capabilities: tuple[str, ...] = ()
    supports_cancel: bool = True
    supports_streaming: bool = False
    supports_batching: bool = False
    max_inflight: int = 1
    config_schema: Mapping[str, PortableValue] = field(default_factory=dict)
    distribution: str | None = None
    distribution_version: str | None = None
    entry_point_name: str | None = None
    entry_point_value: str | None = None
    capability_digest: str | None = None
    api_version: str = MODEL_TRANSPORT_API_VERSION

    def __post_init__(self) -> None:
        object.__setattr__(self, "api_version", _exact(self.api_version, MODEL_TRANSPORT_API_VERSION))
        component_id = _identifier(self.component_id, "component_id")
        if not component_id.startswith("model-transport://"):
            raise ModelTransportContractError("model transport component ID must use model-transport://")
        object.__setattr__(self, "component_id", component_id)
        object.__setattr__(self, "component_version", _identifier(self.component_version, "component_version"))
        for name in ("request_codecs", "response_codecs", "capabilities"):
            values = tuple(_identifier(item, name) for item in getattr(self, name))
            if name != "capabilities" and not values:
                raise ModelTransportContractError(f"{name} cannot be empty")
            if len(set(values)) != len(values):
                raise ModelTransportContractError(f"{name} contains duplicate values")
            object.__setattr__(self, name, values)
        for name in ("supports_cancel", "supports_streaming", "supports_batching"):
            if type(getattr(self, name)) is not bool:
                raise ModelTransportContractError(f"{name} must be bool")
        object.__setattr__(self, "max_inflight", _positive_int(self.max_inflight, "max_inflight"))
        object.__setattr__(self, "config_schema", _freeze_mapping(self.config_schema, "config_schema"))
        for name in ("distribution", "distribution_version", "entry_point_name", "entry_point_value"):
            value = getattr(self, name)
            object.__setattr__(self, name, None if value is None else _identifier(value, name))
        if self.capability_digest is not None and (
            type(self.capability_digest) is not str or _CAPABILITY_DIGEST.fullmatch(self.capability_digest) is None
        ):
            raise ModelTransportContractError("capability_digest must use sha256:<lowercase-hex>")


@runtime_checkable
class ModelTransport(Protocol):
    @property
    def descriptor(self) -> ModelTransportDescriptor: ...

    async def open(self) -> None: ...

    async def infer(self, request: InferenceRequest) -> InferenceResponse: ...

    async def cancel(self, request_id: str, timeout_s: float | None = None) -> bool: ...

    async def close(self) -> None: ...


@runtime_checkable
class ModelTransportFactory(Protocol):
    @property
    def descriptor(self) -> ModelTransportDescriptor: ...

    def create(self, config: Mapping[str, object]) -> ModelTransport: ...


def validate_response_basis(request: InferenceRequest, response: InferenceResponse) -> None:
    """Reject a response that could be replayed across requests, resets, or Runs."""

    if not isinstance(request, InferenceRequest) or not isinstance(response, InferenceResponse):
        raise TypeError("response-basis validation requires canonical inference envelopes")
    actual = (
        response.request_id,
        response.trace_id,
        response.run_id,
        response.generation,
        response.observation_id,
    )
    expected = (
        request.request_id,
        request.trace_id,
        request.run_id,
        request.generation,
        request.observation_id,
    )
    if actual != expected:
        raise ModelTransportContractError("inference response basis differs from its request")


def model_transport_capability_digest(descriptor: ModelTransportDescriptor) -> str:
    """Compute the lock digest over transport behavior, excluding provenance."""

    if not isinstance(descriptor, ModelTransportDescriptor):
        raise TypeError("capability digest requires ModelTransportDescriptor")
    value = {
        "api_version": descriptor.api_version,
        "component_id": descriptor.component_id,
        "component_version": descriptor.component_version,
        "request_codecs": descriptor.request_codecs,
        "response_codecs": descriptor.response_codecs,
        "capabilities": descriptor.capabilities,
        "supports_cancel": descriptor.supports_cancel,
        "supports_streaming": descriptor.supports_streaming,
        "supports_batching": descriptor.supports_batching,
        "max_inflight": descriptor.max_inflight,
        "config_schema": _plain(descriptor.config_schema),
    }
    encoded = json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True, allow_nan=False).encode()
    return f"sha256:{hashlib.sha256(encoded).hexdigest()}"


def _freeze_payload(value: InferencePayload, label: str) -> InferencePayload:
    if type(value) is bytes:
        return value
    if isinstance(value, Mapping):
        return _freeze_mapping(value, label)
    raise ModelTransportContractError(f"{label} must be bytes or a portable mapping")


def _freeze_mapping(value: Mapping[str, object], label: str) -> Mapping[str, PortableValue]:
    if not isinstance(value, Mapping):
        raise TypeError(f"{label} must be a mapping")
    frozen: dict[str, PortableValue] = {}
    for key, item in value.items():
        if type(key) is not str:
            raise ModelTransportContractError(f"{label} keys must be exact strings")
        frozen[key] = _freeze_portable(item, label)
    return MappingProxyType(frozen)


def _freeze_portable(value: object, label: str) -> PortableValue:
    if value is None or type(value) in {bool, int, str}:
        return value  # type: ignore[return-value]
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ModelTransportContractError(f"{label} contains non-finite numeric data")
        return float(value)
    if isinstance(value, Mapping):
        return _freeze_mapping(value, label)
    if isinstance(value, (tuple, list)):
        return tuple(_freeze_portable(item, label) for item in value)
    raise ModelTransportContractError(f"{label} contains a non-portable value")


def _plain(value: PortableValue) -> object:
    if isinstance(value, Mapping):
        return {key: _plain(item) for key, item in value.items()}
    if isinstance(value, tuple):
        return [_plain(item) for item in value]
    return value


def _identifier(value: object, label: str) -> str:
    if type(value) is not str or _IDENTIFIER.fullmatch(value) is None:
        raise ModelTransportContractError(f"{label} must be a stable non-empty identifier")
    return value


def _positive_int(value: object, label: str) -> int:
    if type(value) is not int or value <= 0:
        raise ModelTransportContractError(f"{label} must be a positive integer")
    return value


def _optional_text(value: object, label: str, maximum: int) -> str | None:
    if value is None:
        return None
    if type(value) is not str or not value or len(value) > maximum:
        raise ModelTransportContractError(f"{label} must be a bounded non-empty string or None")
    return value


def _exact(value: object, expected: str) -> str:
    if type(value) is not str or value != expected:
        raise ModelTransportContractError(f"api/schema version must be exactly {expected!r}")
    return value


__all__ = (
    "INFERENCE_REQUEST_SCHEMA_VERSION",
    "INFERENCE_RESPONSE_SCHEMA_VERSION",
    "MODEL_TRANSPORT_API_VERSION",
    "InferencePayload",
    "InferenceRequest",
    "InferenceResponse",
    "ModelTransport",
    "ModelTransportContractError",
    "ModelTransportDescriptor",
    "ModelTransportFactory",
    "model_transport_capability_digest",
    "validate_response_basis",
)
