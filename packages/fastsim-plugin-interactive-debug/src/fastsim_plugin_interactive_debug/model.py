"""Portable public value types for interactive debugging."""

from __future__ import annotations

import re
from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum

_NAME = re.compile(r"^[A-Za-z][A-Za-z0-9_.-]{0,127}$")
_SHA256 = re.compile(r"^[0-9a-f]{64}$")


class DebugLifecycle(StrEnum):
    CREATED = "created"
    PREPARED = "prepared"
    STARTED = "started"
    STOPPED = "stopped"
    FAILED = "failed"
    CLOSED = "closed"


class BreakpointOperator(StrEnum):
    EQ = "eq"
    NE = "ne"
    GT = "gt"
    GE = "ge"
    LT = "lt"
    LE = "le"
    CONTAINS = "contains"
    CHANGED = "changed"
    EXISTS = "exists"


class BreakpointAction(StrEnum):
    NOTIFY = "notify"
    PAUSE = "pause"


@dataclass(frozen=True, slots=True)
class WatchDefinition:
    name: str
    path: str

    def __post_init__(self) -> None:
        _debug_name(self.name, "watch name")
        _pointer(self.path, "watch path")


@dataclass(frozen=True, slots=True)
class BreakpointDefinition:
    name: str
    watch: str
    operator: BreakpointOperator
    expected: object = None
    action: BreakpointAction = BreakpointAction.NOTIFY
    enabled: bool = True

    def __post_init__(self) -> None:
        _debug_name(self.name, "breakpoint name")
        _debug_name(self.watch, "breakpoint watch")
        if type(self.operator) is not BreakpointOperator:
            raise TypeError("breakpoint operator must be an exact BreakpointOperator")
        if type(self.action) is not BreakpointAction:
            raise TypeError("breakpoint action must be an exact BreakpointAction")
        if type(self.enabled) is not bool:
            raise TypeError("breakpoint enabled must be boolean")


@dataclass(frozen=True, slots=True)
class WatchResult:
    name: str
    path: str
    available: bool
    value: object = None
    error: str | None = None


@dataclass(frozen=True, slots=True)
class BreakpointHit:
    name: str
    watch: str
    action: BreakpointAction
    captured_monotonic_ns: int
    generation: int | None
    tick: int | None
    value: object


@dataclass(frozen=True, slots=True)
class DebugHistoryRecord:
    sequence: int
    source: str
    captured_monotonic_ns: int
    generation: int | None
    tick: int | None
    payload: Mapping[str, object]


@dataclass(frozen=True, slots=True)
class EntityInspection:
    entity_id: str
    kind: str
    generation: int
    tick: int
    descriptor: Mapping[str, object]
    state: Mapping[str, object] | None
    articulation: Mapping[str, object] | None


@dataclass(frozen=True, slots=True)
class ScreenshotMetadata:
    run_id: str | None
    entity_id: str
    width: int
    height: int
    generation: int
    tick: int
    sim_time_s: float | None
    media_type: str
    byte_length: int
    sha256: str

    def __post_init__(self) -> None:
        if type(self.sha256) is not str or _SHA256.fullmatch(self.sha256) is None:
            raise TypeError("screenshot sha256 must be a lowercase digest")


@dataclass(frozen=True, slots=True)
class ScreenshotCapture:
    metadata: ScreenshotMetadata
    rgb24: bytes


@dataclass(frozen=True, slots=True)
class DebugStatus:
    lifecycle: DebugLifecycle
    enabled: bool
    run_id: str | None
    plan_digest: str | None
    application_state: str | None
    runtime_state: str | None
    generation: int | None
    tick: int | None
    sim_time_s: float | None
    monitoring: bool
    capabilities: tuple[str, ...]
    limitations: tuple[str, ...]
    watches: tuple[WatchResult, ...]
    breakpoint_hits: tuple[BreakpointHit, ...]
    event_history_size: int
    state_history_size: int
    last_error: str | None


@dataclass(frozen=True, slots=True)
class DebugEvidenceBundle:
    """One coherent, bounded failure-analysis capture."""

    captured_monotonic_ns: int
    status: DebugStatus
    watches: tuple[WatchResult, ...]
    breakpoint_hits: tuple[BreakpointHit, ...]
    events: tuple[DebugHistoryRecord, ...]
    states: tuple[DebugHistoryRecord, ...]
    screenshot: ScreenshotCapture | None = None


def _debug_name(value: object, label: str) -> str:
    if type(value) is not str or _NAME.fullmatch(value) is None:
        raise ValueError(f"{label} must match {_NAME.pattern}")
    return value


def _pointer(value: object, label: str) -> str:
    if type(value) is not str or len(value) > 2048 or (value and not value.startswith("/")):
        raise ValueError(f"{label} must be an RFC 6901 JSON Pointer")
    return value


__all__ = (
    "BreakpointAction",
    "BreakpointDefinition",
    "BreakpointHit",
    "BreakpointOperator",
    "DebugEvidenceBundle",
    "DebugHistoryRecord",
    "DebugLifecycle",
    "DebugStatus",
    "EntityInspection",
    "ScreenshotCapture",
    "ScreenshotMetadata",
    "WatchDefinition",
    "WatchResult",
)
