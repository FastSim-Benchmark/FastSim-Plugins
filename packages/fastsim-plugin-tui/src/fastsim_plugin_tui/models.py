"""Immutable, bounded values shared by the HTTP client and Textual UI."""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field
from time import monotonic
from typing import Literal, TypeAlias

from pydantic import BaseModel, ConfigDict, Field, field_validator

JsonScalar: TypeAlias = None | bool | int | float | str
JsonValue: TypeAlias = JsonScalar | list["JsonValue"] | dict[str, "JsonValue"]
JsonObject: TypeAlias = dict[str, JsonValue]


class JointPathInput(BaseModel):
    """Strict operator input for the public joint-path endpoint."""

    model_config = ConfigDict(extra="forbid", strict=True)

    actor: str = Field(min_length=1, max_length=256, pattern=r"^[A-Za-z0-9][A-Za-z0-9_.:/-]*$")
    group: str = Field(min_length=1, max_length=128, pattern=r"^[A-Za-z0-9][A-Za-z0-9_.:/-]*$")
    path: list[list[float]] = Field(min_length=1, max_length=4096)
    dt: float = Field(gt=0.0, le=10.0)
    preempt: bool = False
    timeout_s: float | None = Field(default=None, gt=0.0, le=3600.0)

    @field_validator("path")
    @classmethod
    def finite_rectangular_path(cls, path: list[list[float]]) -> list[list[float]]:
        width: int | None = None
        count = 0
        for row in path:
            if not 1 <= len(row) <= 256:
                raise ValueError("each joint frame must contain 1 to 256 values")
            if width is None:
                width = len(row)
            elif width != len(row):
                raise ValueError("joint path rows must have equal width")
            if any(not math.isfinite(value) or abs(value) > 1.0e9 for value in row):
                raise ValueError("joint values must be finite and within the transport bound")
            count += len(row)
        if count > 262_144:
            raise ValueError("joint path exceeds 262144 values")
        return path


class ControlFrameInput(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)

    time_from_start_s: float = Field(ge=0.0, le=3600.0)
    axes: list[str] = Field(min_length=1, max_length=256)
    values: list[float] = Field(min_length=1, max_length=256)
    units: list[str] = Field(min_length=1, max_length=256)
    frame: str | None = None

    @field_validator("values")
    @classmethod
    def finite_values(cls, values: list[float]) -> list[float]:
        if any(not math.isfinite(value) or abs(value) > 1.0e9 for value in values):
            raise ValueError("track values must be finite and within the transport bound")
        return values

    @field_validator("axes")
    @classmethod
    def unique_axes(cls, axes: list[str]) -> list[str]:
        if len(set(axes)) != len(axes):
            raise ValueError("track axes must be unique")
        if any(re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.:/-]*", axis) is None for axis in axes):
            raise ValueError("track axes contain an invalid identifier")
        return axes

    @field_validator("units")
    @classmethod
    def portable_units(cls, units: list[str]) -> list[str]:
        if any(re.fullmatch(r"[A-Za-z][A-Za-z0-9*/^_.-]*", unit) is None for unit in units):
            raise ValueError("track units contain an invalid identifier")
        return units


class PhysicalTrackInput(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)

    entity_id: str = Field(min_length=1, max_length=256)
    resource_group: str = Field(min_length=1, max_length=128)
    controller: str = Field(min_length=3, max_length=128, pattern=r"^[a-z][a-z0-9_.-]*@[1-9][0-9]*$")
    command_space: str = Field(min_length=3, max_length=128, pattern=r"^[a-z][a-z0-9_.-]*@[1-9][0-9]*$")
    frames: list[ControlFrameInput] = Field(min_length=1, max_length=4096)
    interpolation: Literal["zero_order_hold", "linear"] = "zero_order_hold"
    semantics: dict[str, object] = Field(default_factory=dict)

    @field_validator("semantics")
    @classmethod
    def portable_semantics(cls, semantics: dict[str, object]) -> dict[str, object]:
        try:
            json.dumps(semantics, ensure_ascii=False, allow_nan=False)
        except (TypeError, ValueError) as exc:
            raise ValueError("track semantics must be portable JSON") from exc
        _validate_json_value(semantics)
        return semantics

    @field_validator("frames")
    @classmethod
    def coherent_frames(cls, frames: list[ControlFrameInput]) -> list[ControlFrameInput]:
        if frames[0].time_from_start_s != 0.0:
            raise ValueError("track timeline must start at 0 seconds")
        baseline = (frames[0].axes, frames[0].units, frames[0].frame)
        previous = -1.0
        for frame in frames:
            if frame.time_from_start_s <= previous:
                raise ValueError("track frame times must be strictly increasing")
            if len(frame.axes) != len(frame.values) or len(frame.units) != len(frame.axes):
                raise ValueError("track axes, values, and units must have identical lengths")
            if (frame.axes, frame.units, frame.frame) != baseline:
                raise ValueError("track axes, units, and frame must remain stable")
            previous = frame.time_from_start_s
        return frames


class PhysicalTracksInput(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)

    tracks: list[PhysicalTrackInput] = Field(min_length=1, max_length=64)
    preempt: bool = False
    timeout_s: float | None = Field(default=None, gt=0.0, le=3600.0)

    @field_validator("tracks")
    @classmethod
    def non_overlapping_tracks(cls, tracks: list[PhysicalTrackInput]) -> list[PhysicalTrackInput]:
        resources = [(track.entity_id, track.resource_group) for track in tracks]
        if len(set(resources)) != len(resources):
            raise ValueError("tracks cannot overlap one actuator resource")
        if sum(len(track.frames) for track in tracks) > 16_384:
            raise ValueError("tracks exceed the 16384-frame request limit")
        return tracks


def _validate_json_value(value: object, *, depth: int = 0, budget: list[int] | None = None) -> None:
    if depth > 12:
        raise ValueError("semantics exceeds the nesting-depth limit")
    remaining = [4096] if budget is None else budget
    remaining[0] -= 1
    if remaining[0] < 0:
        raise ValueError("semantics exceeds the entry-count limit")
    if isinstance(value, dict):
        for key, item in value.items():
            if not isinstance(key, str):
                raise ValueError("semantics object keys must be strings")
            _validate_json_value(item, depth=depth + 1, budget=remaining)
    elif isinstance(value, list):
        for item in value:
            _validate_json_value(item, depth=depth + 1, budget=remaining)
    elif value is not None and not isinstance(value, (bool, int, float, str)):
        raise ValueError("semantics contains a non-JSON value")


@dataclass(frozen=True, slots=True)
class CameraFrame:
    entity_id: str
    width: int
    height: int
    generation: int
    tick: int
    data: bytes
    sim_time_s: float | None = None
    run_id: str | None = None

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("camera dimensions must be positive")
        if len(self.data) != self.width * self.height * 3:
            raise ValueError("camera payload length does not match RGB24 dimensions")


@dataclass(frozen=True, slots=True)
class EncodedCameraFrame:
    entity_id: str
    media_type: Literal["image/jpeg", "image/png"]
    width: int
    height: int
    generation: int
    tick: int
    data: bytes
    sim_time_s: float | None = None
    run_id: str | None = None

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("camera dimensions must be positive")
        if not self.data:
            raise ValueError("encoded camera payload must not be empty")


@dataclass(frozen=True, slots=True)
class ConsoleSnapshot:
    connected: bool = False
    sequence: int = 0
    observed_at: float = field(default_factory=monotonic)
    live: JsonObject = field(default_factory=dict)
    ready: JsonObject = field(default_factory=dict)
    discovery: JsonObject = field(default_factory=dict)
    capabilities: JsonObject = field(default_factory=dict)
    launch: JsonObject = field(default_factory=dict)
    run: JsonObject = field(default_factory=dict)
    state: JsonObject = field(default_factory=dict)
    control_state: JsonObject = field(default_factory=dict)
    plugins: JsonObject = field(default_factory=dict)
    operations: JsonObject = field(default_factory=dict)
    scene_catalog: JsonObject = field(default_factory=dict)
    scene_state: JsonObject = field(default_factory=dict)
    events: tuple[JsonObject, ...] = ()
    errors: tuple[str, ...] = ()
    measured_tick_hz: float | None = None
    connection_state: str = "disconnected"
    scenario: JsonObject = field(default_factory=dict)
    logs: tuple[JsonObject, ...] = ()
    metrics: JsonObject = field(default_factory=dict)
    applied_control: tuple[JsonObject, ...] = ()
    stream_sequences: JsonObject = field(default_factory=dict)

    @property
    def slot_generation(self) -> int | None:
        value = self.run.get("slot_generation", self.launch.get("generation", self.launch.get("slot_generation")))
        return value if type(value) is int and value > 0 else None

    @property
    def lifecycle_state(self) -> str:
        value = self.run.get("lifecycle_state")
        return value if isinstance(value, str) else "unknown"

    @property
    def tick(self) -> int | None:
        for container in (self.state.get("state"), self.state, self.run):
            if isinstance(container, dict):
                value = container.get("tick")
                if type(value) is int:
                    return value
        return None

    @property
    def generation(self) -> int | None:
        for container in (self.state.get("state"), self.state, self.run):
            if isinstance(container, dict):
                value = container.get("generation")
                if type(value) is int:
                    return value
        return None

    @property
    def sim_time_s(self) -> float | None:
        for container in (self.state.get("state"), self.state, self.run):
            if isinstance(container, dict):
                for key in ("sim_time_s", "simulation_time_s"):
                    value = container.get(key)
                    if isinstance(value, (int, float)) and not isinstance(value, bool):
                        result = float(value)
                        return result if math.isfinite(result) else None
        return None

    @property
    def fps(self) -> float | None:
        for container in (self.state.get("state"), self.state, self.run):
            if isinstance(container, dict):
                for key in ("fps", "physics_fps", "render_fps"):
                    value = container.get(key)
                    if isinstance(value, (int, float)) and not isinstance(value, bool):
                        result = float(value)
                        return result if math.isfinite(result) else None
        return None


@dataclass(frozen=True, slots=True)
class RequestStats:
    started: int = 0
    completed: int = 0
    failed: int = 0
    in_flight: int = 0
    max_in_flight: int = 0


__all__ = (
    "CameraFrame",
    "ControlFrameInput",
    "ConsoleSnapshot",
    "EncodedCameraFrame",
    "JointPathInput",
    "JsonObject",
    "JsonValue",
    "PhysicalTrackInput",
    "PhysicalTracksInput",
    "RequestStats",
)
