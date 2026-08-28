"""Immutable public snapshots exposed by the Visualizer plugin."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import StrEnum
from types import MappingProxyType
from typing import Any


class VisualizerLifecycle(StrEnum):
    CREATED = "created"
    PREPARED = "prepared"
    STARTED = "started"
    STOPPED = "stopped"
    CLOSED = "closed"


@dataclass(frozen=True, slots=True)
class VisualizerStatus:
    lifecycle: VisualizerLifecycle
    enabled: bool
    native_overlay: bool
    planning_geometry: bool
    active_primitives: int
    metric_samples: int
    events: int
    geometry_items: int
    dropped_geometry_items: int
    last_error: str | None


@dataclass(frozen=True, slots=True)
class VisualizerSnapshot:
    sequence: int
    captured_monotonic_ns: int
    status: VisualizerStatus
    scene: Mapping[str, Any]
    visualization: object | None
    lifecycle: Mapping[str, Any]
    cameras: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        object.__setattr__(self, "scene", MappingProxyType(dict(self.scene)))
        object.__setattr__(self, "lifecycle", MappingProxyType(dict(self.lifecycle)))
        object.__setattr__(self, "cameras", MappingProxyType(dict(self.cameras)))


__all__ = ("VisualizerLifecycle", "VisualizerSnapshot", "VisualizerStatus")
