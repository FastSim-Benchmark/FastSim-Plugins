"""Dependency-free immutable values returned by the offline facade."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType
from typing import Any, Literal

from fastsim_recording_format import RecordRef, StreamDefinition

StreamKind = Literal[
    "observation",
    "event",
    "lifecycle",
    "media",
    "calibration",
    "control.authored",
    "control.applied",
    "control.submitted",
    "control.rejected",
    "control.events",
    "control.results",
    "control.result",
    "unknown",
]


def freeze_portable(value: object) -> Any:
    """Detach JSON-like metadata from reader-owned mutable containers."""

    if value is None or type(value) in {bool, int, float, str, bytes}:
        return value
    if isinstance(value, Mapping):
        result: dict[str, Any] = {}
        for key, item in value.items():
            if type(key) is not str:
                raise TypeError("portable metadata keys must be exact strings")
            result[key] = freeze_portable(item)
        return MappingProxyType(result)
    if isinstance(value, (list, tuple)):
        return tuple(freeze_portable(item) for item in value)
    raise TypeError("portable metadata contains an unsupported value")


@dataclass(frozen=True, slots=True)
class RGBFrame:
    width: int
    height: int
    pixels_rgb24: bytes
    color_space: str = "srgb"
    layout: str = "HWC"


@dataclass(frozen=True, slots=True)
class NumericFrame:
    shape: tuple[int, ...]
    dtype: str
    values: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class OfflineRecord:
    stream: StreamDefinition
    kind: StreamKind
    ref: RecordRef
    metadata: Mapping[str, Any]
    payload: bytes
    decoded: object


@dataclass(frozen=True, slots=True)
class ReplayCompletionRequest:
    request_id: str
    outcome: Literal["succeeded", "failed", "cancelled"]
    reason_code: str
    summary: Mapping[str, Any]
    schema: str = "fastsim-run-completion-request/1"

    def __post_init__(self) -> None:
        object.__setattr__(self, "summary", freeze_portable(self.summary))


__all__ = (
    "NumericFrame",
    "OfflineRecord",
    "RGBFrame",
    "ReplayCompletionRequest",
    "StreamKind",
    "freeze_portable",
)
