"""Immutable values crossing Record's authority-to-writer boundary."""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass, field, fields, is_dataclass
from enum import Enum, StrEnum
from types import MappingProxyType
from typing import Any, TypeAlias


class LaneName(StrEnum):
    CRITICAL = "critical"
    NUMERIC = "numeric"
    MEDIA = "media"


class OverloadPolicy(StrEnum):
    FAIL_RUN = "fail_run"
    DEGRADE_RECORDING = "degrade_recording"
    DROP_OLDEST = "drop_oldest"
    DROP_NEWEST = "drop_newest"


class PublishStatus(StrEnum):
    ACCEPTED = "accepted"
    DROPPED = "dropped"
    DEGRADED = "degraded"
    FAILED = "failed"
    CLOSED = "closed"


EncodedPayload: TypeAlias = bytes | memoryview
PayloadEncoder = Callable[[object], EncodedPayload]


@dataclass(frozen=True, slots=True)
class EmbeddedAsset:
    """One immutable non-temporal payload written before Record data frames."""

    asset_id: str
    media_type: str
    payload_codec: str
    attributes: Mapping[str, Any]
    payload: bytes

    def __post_init__(self) -> None:
        if not self.asset_id or not self.media_type or not self.payload_codec:
            raise ValueError("embedded asset identity, media type and codec must be non-empty")
        if type(self.payload) is not bytes:
            raise TypeError("embedded asset payload must be exact immutable bytes")
        object.__setattr__(self, "attributes", _freeze_mapping(self.attributes, field_name="attributes"))


@dataclass(frozen=True, slots=True)
class RenderStateCapture:
    """A render-state frame paired with an optional scene-geometry transform snapshot."""

    frame: object
    geometry_transforms: object | None


def _freeze_mapping(value: Mapping[str, Any], *, field_name: str) -> Mapping[str, Any]:
    frozen: dict[str, Any] = {}
    for key, item in value.items():
        if type(key) is not str:
            raise TypeError(f"{field_name} keys must be exact strings")
        frozen[key] = _freeze_portable(item, field_name=f"{field_name}.{key}")
    return MappingProxyType(frozen)


def _freeze_portable(value: object, *, field_name: str) -> Any:
    if value is None or type(value) in {bool, int, float, str, bytes}:
        return value
    if isinstance(value, tuple):
        return tuple(_freeze_portable(item, field_name=field_name) for item in value)
    if isinstance(value, list):
        return tuple(_freeze_portable(item, field_name=field_name) for item in value)
    if isinstance(value, frozenset):
        return frozenset(_freeze_portable(item, field_name=field_name) for item in value)
    if isinstance(value, Mapping):
        return _freeze_mapping(value, field_name=field_name)
    raise TypeError(f"{field_name} must contain only deeply portable immutable values")


@dataclass(frozen=True, slots=True)
class ImmutableEnvelope:
    """Validated frozen Core envelope retained without serialization or copying."""

    value: object

    def __post_init__(self) -> None:
        value = self.value
        parameters = getattr(type(value), "__dataclass_params__", None)
        if not is_dataclass(value) or parameters is None or not parameters.frozen:
            raise TypeError("ImmutableEnvelope requires a frozen dataclass value")
        for item in fields(value):
            _validate_envelope_value(getattr(value, item.name), field_name=item.name)


def _validate_envelope_value(value: object, *, field_name: str) -> None:
    if value is None or type(value) in {bool, int, float, str, bytes} or isinstance(value, Enum):
        return
    module = type(value).__module__.split(".", 1)[0]
    if module == "numpy" and hasattr(value, "flags") and hasattr(value, "dtype") and hasattr(value, "shape"):
        flags = value.flags
        if bool(flags.writeable) or not bool(flags.c_contiguous):
            raise TypeError(f"envelope field {field_name} numpy array must be read-only and C-contiguous")
        return
    if isinstance(value, tuple | frozenset):
        for item in value:
            _validate_envelope_value(item, field_name=field_name)
        return
    if isinstance(value, Mapping):
        for key, item in value.items():
            if type(key) is not str:
                raise TypeError(f"envelope {field_name} mapping keys must be exact strings")
            _validate_envelope_value(item, field_name=field_name)
        return
    parameters = getattr(type(value), "__dataclass_params__", None)
    if is_dataclass(value) and parameters is not None and parameters.frozen:
        for item in fields(value):
            _validate_envelope_value(getattr(value, item.name), field_name=f"{field_name}.{item.name}")
        return
    raise TypeError(f"envelope field {field_name} is mutable or not a supported immutable value")


def _raw_encoder(value: object) -> bytes:
    if isinstance(value, bytes):
        return value
    if isinstance(value, bytearray):
        return bytes(value)
    if isinstance(value, memoryview):
        return value.tobytes()
    raise TypeError("raw stream payload must be bytes-like")


@dataclass(frozen=True, slots=True)
class StreamSpec:
    stream_id: str
    schema_id: str
    lane: LaneName
    required: bool
    schema_document: Mapping[str, Any] = field(default_factory=lambda: MappingProxyType({}))
    media_type: str = "application/octet-stream"
    payload_codec: str = "raw"
    attributes: Mapping[str, Any] = field(default_factory=lambda: MappingProxyType({}))
    encoder: PayloadEncoder = _raw_encoder
    max_encoded_size_bytes: int | None = None

    def __post_init__(self) -> None:
        if not self.stream_id or not self.schema_id:
            raise ValueError("stream_id and schema_id must be non-empty")
        if self.lane is LaneName.CRITICAL and not self.required:
            raise ValueError("critical streams must be required")
        if self.max_encoded_size_bytes is not None and (
            type(self.max_encoded_size_bytes) is not int
            or not 1 <= self.max_encoded_size_bytes <= 67_108_864
        ):
            raise ValueError("max_encoded_size_bytes must be an exact integer in [1, 67108864]")
        object.__setattr__(
            self,
            "schema_document",
            _freeze_mapping(self.schema_document, field_name="schema_document"),
        )
        object.__setattr__(self, "attributes", _freeze_mapping(self.attributes, field_name="attributes"))


@dataclass(frozen=True, slots=True)
class CaptureItem:
    """One already-stamped immutable source envelope.

    `payload` is intentionally not serialized here. The dedicated writer calls the
    stream encoder after dequeueing this item.
    """

    stream_id: str
    record_sequence: int
    source_sequence: int
    generation: int
    tick: int
    sim_time_s: float
    payload: bytes | ImmutableEnvelope
    estimated_size_bytes: int
    attributes: Mapping[str, Any] = field(default_factory=lambda: MappingProxyType({}))

    def __post_init__(self) -> None:
        if not self.stream_id:
            raise ValueError("stream_id must be non-empty")
        if self.record_sequence < 1 or self.source_sequence < 1:
            raise ValueError("record and source sequences must be positive")
        if self.generation < 0 or self.tick < 0 or self.sim_time_s < 0.0:
            raise ValueError("generation, tick and simulation time must be non-negative")
        if self.estimated_size_bytes < 0:
            raise ValueError("estimated_size_bytes must be non-negative")
        if isinstance(self.payload, bytearray | memoryview):
            object.__setattr__(self, "payload", bytes(self.payload))
        elif not isinstance(self.payload, bytes | ImmutableEnvelope):
            raise TypeError("payload must be bytes-like or an ImmutableEnvelope")
        object.__setattr__(self, "attributes", _freeze_mapping(self.attributes, field_name="attributes"))


@dataclass(frozen=True, slots=True)
class LaneMetrics:
    depth_items: int
    depth_bytes: int
    high_water_items: int
    high_water_bytes: int
    enqueued: int
    dequeued: int
    lost_items: int
    lost_bytes: int
    failed: bool
    degraded: bool


@dataclass(frozen=True, slots=True)
class WorkerFailure:
    code: str
    message: str


__all__ = (
    "CaptureItem",
    "EmbeddedAsset",
    "EncodedPayload",
    "ImmutableEnvelope",
    "LaneMetrics",
    "LaneName",
    "OverloadPolicy",
    "PayloadEncoder",
    "PublishStatus",
    "RenderStateCapture",
    "StreamSpec",
    "WorkerFailure",
)
