"""Strict HTTP v1 request DTOs."""

from __future__ import annotations

import math
import os
import re
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, JsonValue, SecretStr, StringConstraints, field_validator, model_validator

EntityId = Annotated[
    str,
    StringConstraints(
        min_length=1,
        max_length=256,
        pattern=r"^[A-Za-z0-9][A-Za-z0-9_.:/-]*$",
    ),
]
SceneEntityId = Annotated[
    str,
    StringConstraints(
        min_length=8,
        max_length=142,
        pattern=(
            r"^(?:environment|(?:robots|articulations|objects|deformables|fluids|sensors|lights)\."
            r"[A-Za-z][A-Za-z0-9_-]{0,127})$"
        ),
    ),
]
SceneCommandId = Annotated[
    str,
    StringConstraints(
        min_length=1,
        max_length=128,
        pattern=r"^[A-Za-z0-9][A-Za-z0-9_.:/-]{0,127}$",
    ),
]
GroupId = Annotated[
    str,
    StringConstraints(
        min_length=1,
        max_length=128,
        pattern=r"^[A-Za-z0-9][A-Za-z0-9_.:/-]*$",
    ),
]
FrameId = EntityId
VersionedId = Annotated[
    str,
    StringConstraints(
        min_length=3,
        max_length=128,
        pattern=r"^[a-z][a-z0-9_.-]*@[1-9][0-9]*$",
    ),
]
UnitId = Annotated[
    str,
    StringConstraints(min_length=1, max_length=64, pattern=r"^[A-Za-z][A-Za-z0-9*/^_.-]*$"),
]
MAX_UPLOAD_CONTENT_BYTES = (4 * 1024 * 1024 - 4096) // 6


class StrictDto(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)


class ApiErrorDetail(StrictDto):
    code: str
    message: str
    retryable: bool
    choices: list[str] | None = None
    details: dict[str, JsonValue] | None = None


class ApiErrorResponse(StrictDto):
    schema_id: Literal["fastsim-http-error/1"] = Field(alias="schema")
    request_id: str
    error: ApiErrorDetail


class EmptyRequest(StrictDto):
    pass


class StepRequest(StrictDto):
    count: int = Field(default=1, ge=1, le=10_000, strict=True)


class VisualizationLifetimeRequest(StrictDto):
    mode: Literal["frame", "steps", "persistent", "manual"] = "persistent"
    step_count: int | None = Field(default=None, ge=1, le=1_000_000)

    @model_validator(mode="after")
    def coherent(self) -> VisualizationLifetimeRequest:
        if (self.mode == "steps") != (self.step_count is not None):
            raise ValueError("step_count is required only when lifetime mode is steps")
        return self


class VisualizationPrimitiveRequest(StrictDto):
    primitive_id: EntityId
    kind: Literal["points", "lines", "poses", "labels", "boxes", "trajectory"]
    layer: EntityId = "debug"
    group: EntityId = "agent"
    frame_id: FrameId = "world"
    color_rgba: list[float] = Field(default=[1.0, 1.0, 1.0, 1.0], min_length=4, max_length=4)
    size: float = Field(default=1.0, gt=0.0, le=1_000_000.0)
    lifetime: VisualizationLifetimeRequest = Field(default_factory=VisualizationLifetimeRequest)
    metadata: dict[str, JsonValue] = Field(default_factory=dict)
    positions_m: list[list[float]] | None = Field(default=None, min_length=1, max_length=100_000)
    segments_m: list[list[list[float]]] | None = Field(default=None, min_length=1, max_length=100_000)
    pose_values: list[list[float]] | None = Field(default=None, min_length=1, max_length=100_000)
    text: list[str] | None = Field(default=None, min_length=1, max_length=100_000)
    box_values: list[list[float]] | None = Field(default=None, min_length=1, max_length=100_000)
    sample_times_s: list[float] | None = Field(default=None, min_length=2, max_length=100_000)

    @field_validator("color_rgba")
    @classmethod
    def color(cls, value: list[float]) -> list[float]:
        _finite_vector(value, "color_rgba")
        if any(item < 0.0 or item > 1.0 for item in value):
            raise ValueError("color_rgba values must be between 0 and 1")
        return value

    @field_validator("size")
    @classmethod
    def finite_size(cls, value: float) -> float:
        if not math.isfinite(value):
            raise ValueError("size must be finite")
        return value

    @model_validator(mode="after")
    def geometry_matches_kind(self) -> VisualizationPrimitiveRequest:
        geometry = {
            "points": self.positions_m,
            "lines": self.segments_m,
            "poses": self.pose_values,
            "labels": self.positions_m,
            "boxes": self.box_values,
            "trajectory": self.positions_m,
        }[self.kind]
        if geometry is None:
            raise ValueError(f"{self.kind} visualization is missing its geometry field")
        supplied = {
            "positions_m": self.positions_m is not None,
            "segments_m": self.segments_m is not None,
            "pose_values": self.pose_values is not None,
            "box_values": self.box_values is not None,
        }
        allowed = {
            "points": {"positions_m"},
            "lines": {"segments_m"},
            "poses": {"pose_values"},
            "labels": {"positions_m"},
            "boxes": {"box_values"},
            "trajectory": {"positions_m"},
        }[self.kind]
        if any(present and field not in allowed for field, present in supplied.items()):
            raise ValueError("visualization request contains geometry fields for another kind")
        if self.kind == "labels" and (self.text is None or len(self.text) != len(self.positions_m or [])):
            raise ValueError("label text must align with positions_m")
        if self.kind != "labels" and self.text is not None:
            raise ValueError("text is only valid for labels")
        if self.kind != "trajectory" and self.sample_times_s is not None:
            raise ValueError("sample_times_s is only valid for trajectory")
        _validate_visualization_geometry(self)
        _validate_json_value(self.metadata)
        return self


class VisualizationPublishRequest(StrictDto):
    primitives: list[VisualizationPrimitiveRequest] = Field(min_length=1, max_length=128)
    event_id: SceneCommandId | None = None
    generation: int | None = Field(default=None, ge=1, le=2**63 - 1)
    deadline_s: float | None = Field(default=None, gt=0.0, le=30.0)


class VisualizationMetricRequest(StrictDto):
    series_id: EntityId
    values: dict[EntityId, float] = Field(min_length=1, max_length=256)
    units: dict[EntityId, str] = Field(min_length=1, max_length=256)
    metadata: dict[str, JsonValue] = Field(default_factory=dict)

    @model_validator(mode="after")
    def coherent(self) -> VisualizationMetricRequest:
        if set(self.values) != set(self.units):
            raise ValueError("metric units must match value names")
        if any(not math.isfinite(value) for value in self.values.values()):
            raise ValueError("metric values must be finite")
        _validate_json_value(self.metadata)
        return self


class VisualizationEventRequest(StrictDto):
    event_id: EntityId
    message: str = Field(min_length=1, max_length=4096)
    category: EntityId = "application"
    severity: Literal["debug", "info", "warning", "error", "critical"] = "info"
    metadata: dict[str, JsonValue] = Field(default_factory=dict)

    @field_validator("metadata")
    @classmethod
    def portable_metadata(cls, value: dict[str, JsonValue]) -> dict[str, JsonValue]:
        _validate_json_value(value)
        return value


class ServerPathLaunchSource(StrictDto):
    """One operator-authorized configuration below a named launch root."""

    kind: Literal["server_path"]
    root: str = Field(min_length=1, max_length=64, pattern=r"^[A-Za-z][A-Za-z0-9_-]*$")
    config: str = Field(min_length=1, max_length=4096)


class UploadLaunchSource(StrictDto):
    """One bounded standalone configuration uploaded as UTF-8 text."""

    kind: Literal["upload"]
    filename: str = Field(min_length=1, max_length=255)
    content: str = Field(max_length=MAX_UPLOAD_CONTENT_BYTES)


LaunchSource = Annotated[ServerPathLaunchSource | UploadLaunchSource, Field(discriminator="kind")]


def normalize_results_prefix(value: str) -> str:
    normalized = value.rstrip("/")
    if len(value) > 1024 or value.startswith("/") or any(c in value for c in "\\:%?#") or any(ord(c) <= 32 or ord(c) == 127 for c in value) or (normalized and any(not part or part.startswith(".") for part in normalized.split("/"))):
        raise ValueError("results prefix must be a relative directory without traversal or URI syntax")
    return normalized


class DataBinding(StrictDto):
    """Select operator-authorized metadata and direct-storage destinations."""

    service_url: str = Field(min_length=1, max_length=2048)
    asset_library: str = Field(min_length=1, max_length=128)
    result_library: str | None = Field(default=None, min_length=1, max_length=128)
    results_prefix: str = ""

    _normalize_prefix = field_validator("results_prefix")(normalize_results_prefix)
    job_id: str = Field(min_length=1, max_length=128, pattern=r"^[A-Za-z0-9_-]+$")
    job_token: str = Field(min_length=16, max_length=4096, exclude=True, repr=False)


class RunInspectRequest(StrictDto):
    """Inspect an admitted source without opening a Run or resolving assets."""

    schema_id: Literal["fastsim-run-inspect/1"] = Field(alias="schema")
    source: LaunchSource


MAX_INPUT_ARTIFACTS = 16


def _input_byte_limit(name: str, default: int) -> int:
    """Operator process settings, fixed when request schemas are constructed."""
    try:
        value = int(os.environ.get(name, str(default)))
        if not 1 <= value <= 2**63 - 1:
            raise ValueError
        return value
    except ValueError:
        raise ValueError(f"{name} must be a positive integer byte limit") from None


# Raise these process-level limits for larger FSRs; capabilities reports the actual
# values. Restart the Server after changing either environment variable.
MAX_INPUT_ARTIFACT_BYTES = _input_byte_limit("FASTSIM_INPUT_MAX_ARTIFACT_BYTES", 2 * 1024**3)
MAX_INPUT_TOTAL_BYTES = _input_byte_limit("FASTSIM_INPUT_MAX_TOTAL_BYTES", 8 * 1024**3)
InputArtifactId = Annotated[str, StringConstraints(pattern=r"^[A-Za-z][A-Za-z0-9_-]{0,63}$")]


class InputArtifact(StrictDto):
    """Transient operator-authorized storage transfer; never executable configuration."""

    url: str = Field(min_length=1, max_length=16384, exclude=True, repr=False)
    headers: dict[str, str] = Field(default_factory=dict, max_length=32, exclude=True, repr=False)
    sha256: str = Field(pattern=r"^[a-f0-9]{64}$")
    size: int = Field(ge=0, le=MAX_INPUT_ARTIFACT_BYTES, strict=True)

    @field_validator("url")
    @classmethod
    def storage_url(cls, value: str) -> str:
        from urllib.parse import urlsplit

        try:
            parsed = urlsplit(value)
            valid = (parsed.scheme in {"http", "https"} and parsed.hostname
                     and parsed.username is None and parsed.password is None
                     and not parsed.fragment and parsed.port != 0
                     and not any(ord(c) <= 32 or ord(c) == 127 for c in value)
                     and "\\" not in value)
        except ValueError:
            valid = False
        if not valid:
            raise ValueError("input transfer requires an HTTP(S) storage URL without userinfo or fragment")
        return value

    @field_validator("headers")
    @classmethod
    def transfer_headers(cls, value: dict[str, str]) -> dict[str, str]:
        for key, item in value.items():
            if (not re.fullmatch(r"[!#$%&'*+.^_`|~0-9A-Za-z-]{1,128}", key)
                    or len(item) > 8192 or any(ord(c) < 32 or ord(c) > 126 for c in item)
                    or key.lower() in {"host", "content-length", "transfer-encoding", "connection"}):
                raise ValueError("input transfer headers are invalid")
        return value


class RunLaunchRequest(StrictDto):
    """Create and advance one Run in the persistent Server slot."""

    schema_id: Literal["fastsim-run-launch/1"] = Field(alias="schema")
    source: LaunchSource
    source_sha256: str | None = Field(default=None, pattern=r"^[a-f0-9]{64}$")
    launch_profile: Literal["visible", "headless", "headless-physics"] | None = None
    target_state: Literal["open", "prepared", "running"] = "running"
    planning_reads: bool | None = Field(default=None, strict=True)
    data_binding: DataBinding | None = None
    input_artifacts: dict[InputArtifactId, InputArtifact] = Field(default_factory=dict, max_length=MAX_INPUT_ARTIFACTS)
    results_prefix: str = ""
    model_services: dict[str, str | dict[str, str]] = Field(default_factory=dict, max_length=64)

    model_credentials: dict[str, SecretStr] = Field(default_factory=dict, max_length=64, exclude=True, repr=False)

    @field_validator("model_credentials", mode="before")
    @classmethod
    def private_model_credentials(cls, value):
        if not isinstance(value, dict) or len(value) > 64:
            raise ValueError("model credentials must be a bounded mapping")
        for name, secret in value.items():
            if (not isinstance(name, str) or not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,127}|\*", name)
                    or not isinstance(secret, str) or not 1 <= len(secret) <= 8192
                    or any(ord(char) < 33 or ord(char) > 126 for char in secret)):
                raise ValueError("invalid model credential")
        return value

    @field_validator("model_services", mode="before")
    @classmethod
    def normalize_model_bindings(cls, value: object) -> dict[str, dict[str, str]]:
        from fastsim.config.model_services import normalize_model_services

        return normalize_model_services(value)

    _normalize_prefix = field_validator("results_prefix")(normalize_results_prefix)

    @model_validator(mode="after")
    def matching_output_prefix(self):
        if sum(item.size for item in self.input_artifacts.values()) > MAX_INPUT_TOTAL_BYTES:
            raise ValueError("input artifacts exceed the total transfer limit")
        if self.data_binding is not None and self.results_prefix and self.results_prefix != self.data_binding.results_prefix:
            raise ValueError("results prefix must match the data binding")
        return self


class JointPathRequest(StrictDto):
    actor: EntityId
    group: GroupId
    path: list[list[float]] = Field(min_length=1, max_length=4096)
    dt: float = Field(gt=0.0, le=10.0)
    preempt: bool = Field(default=False, strict=True)
    timeout_s: float | None = Field(default=None, gt=0.0, le=3600.0)

    @field_validator("dt", "timeout_s")
    @classmethod
    def finite_scalar(cls, value: float | None) -> float | None:
        if value is not None and not math.isfinite(value):
            raise ValueError("numeric values must be finite")
        return value

    @field_validator("path")
    @classmethod
    def bounded_finite_path(cls, path: list[list[float]]) -> list[list[float]]:
        axis_count: int | None = None
        total_values = 0
        for frame in path:
            if not 1 <= len(frame) <= 256:
                raise ValueError("each path frame must contain 1 to 256 axes")
            if axis_count is None:
                axis_count = len(frame)
            elif len(frame) != axis_count:
                raise ValueError("all path frames must have the same axis count")
            total_values += len(frame)
            for value in frame:
                if isinstance(value, bool) or not math.isfinite(value):
                    raise ValueError("joint path values must be finite numbers")
                if abs(value) > 1.0e9:
                    raise ValueError("joint path value exceeds the transport bound")
        if total_values > 262_144:
            raise ValueError("joint path exceeds 262144 numeric values")
        return path


class ControlFrameRequest(StrictDto):
    time_from_start_s: float = Field(ge=0.0, le=3600.0)
    axes: list[GroupId] = Field(min_length=1, max_length=256)
    values: list[float] = Field(min_length=1, max_length=256)
    units: list[UnitId] = Field(min_length=1, max_length=256)
    frame: FrameId | None = None

    @field_validator("time_from_start_s")
    @classmethod
    def finite_time(cls, value: float) -> float:
        if not math.isfinite(value):
            raise ValueError("frame time must be finite")
        return value

    @field_validator("values")
    @classmethod
    def finite_values(cls, values: list[float]) -> list[float]:
        if any(isinstance(value, bool) or not math.isfinite(value) or abs(value) > 1.0e9 for value in values):
            raise ValueError("frame values must be finite and within the transport bound")
        return values


class PhysicalTrackRequest(StrictDto):
    entity_id: EntityId
    resource_group: GroupId
    controller: VersionedId
    command_space: VersionedId
    frames: list[ControlFrameRequest] = Field(min_length=1, max_length=4096)
    interpolation: Literal["zero_order_hold", "linear"] = "zero_order_hold"
    semantics: dict[str, JsonValue] = Field(default_factory=dict)

    @field_validator("frames")
    @classmethod
    def coherent_timeline(cls, frames: list[ControlFrameRequest]) -> list[ControlFrameRequest]:
        if frames[0].time_from_start_s != 0.0:
            raise ValueError("track timeline must start at 0 seconds")
        baseline = (frames[0].axes, frames[0].units, frames[0].frame)
        previous = -1.0
        for frame in frames:
            if frame.time_from_start_s <= previous:
                raise ValueError("track frame times must be strictly increasing")
            if len(frame.axes) != len(frame.values) or len(frame.units) != len(frame.axes):
                raise ValueError("track axes, values, and units must have identical lengths")
            if len(set(frame.axes)) != len(frame.axes):
                raise ValueError("track axes must be unique")
            if (frame.axes, frame.units, frame.frame) != baseline:
                raise ValueError("track axes, units, and frame must remain stable")
            previous = frame.time_from_start_s
        return frames

    @field_validator("semantics")
    @classmethod
    def bounded_semantics(cls, value: dict[str, JsonValue]) -> dict[str, JsonValue]:
        _validate_json_value(value)
        return value


class PhysicalTracksRequest(StrictDto):
    tracks: list[PhysicalTrackRequest] = Field(min_length=1, max_length=64)
    preempt: bool = Field(default=False, strict=True)
    timeout_s: float | None = Field(default=None, gt=0.0, le=3600.0)

    @field_validator("timeout_s")
    @classmethod
    def finite_timeout(cls, value: float | None) -> float | None:
        if value is not None and not math.isfinite(value):
            raise ValueError("timeout must be finite")
        return value

    @field_validator("tracks")
    @classmethod
    def bounded_non_overlapping_tracks(cls, tracks: list[PhysicalTrackRequest]) -> list[PhysicalTrackRequest]:
        resources = [(track.entity_id, track.resource_group) for track in tracks]
        if len(set(resources)) != len(resources):
            raise ValueError("tracks cannot overlap one actuator resource")
        if sum(len(track.frames) for track in tracks) > 16_384:
            raise ValueError("tracks exceed the 16384-frame request limit")
        return tracks


class SceneCommandRequest(StrictDto):
    """Fields shared by direct scene mutations of an existing entity."""

    generation: int | None = Field(
        default=None,
        ge=1,
        le=2**63 - 1,
        strict=True,
        description="Optional simulation-generation fence; omitted binds at Core submission time.",
    )
    command_id: SceneCommandId | None = Field(
        default=None,
        description="Optional caller-stable command identity for Core idempotency.",
    )
    deadline_s: float | None = Field(default=None, gt=0.0, le=3600.0)

    @field_validator("deadline_s")
    @classmethod
    def finite_deadline(cls, value: float | None) -> float | None:
        if value is not None and not math.isfinite(value):
            raise ValueError("deadline_s must be finite")
        return value


class SetEntityPoseRequest(SceneCommandRequest):
    xyz_m: list[float] = Field(min_length=3, max_length=3)
    quat_xyzw: list[float] = Field(default=[0.0, 0.0, 0.0, 1.0], min_length=4, max_length=4)

    @field_validator("xyz_m")
    @classmethod
    def finite_xyz(cls, value: list[float]) -> list[float]:
        return _finite_vector(value, "xyz_m")

    @field_validator("quat_xyzw")
    @classmethod
    def unit_quaternion(cls, value: list[float]) -> list[float]:
        _finite_vector(value, "quat_xyzw")
        norm = math.sqrt(sum(item * item for item in value))
        if not math.isclose(norm, 1.0, rel_tol=1.0e-6, abs_tol=1.0e-6):
            raise ValueError("quat_xyzw must be a unit quaternion")
        return value


class AttachEntityRequest(SceneCommandRequest):
    """Create one fixed relation between rigid-body or articulation-link endpoints."""

    parent_entity_id: SceneEntityId
    parent_link_name: SceneCommandId | None = None
    child_link_name: SceneCommandId | None = None
    attachment_id: SceneCommandId | None = None
    parent_T_child_xyz_m: list[float] | None = Field(default=None, min_length=3, max_length=3)
    parent_T_child_quat_xyzw: list[float] = Field(
        default=[0.0, 0.0, 0.0, 1.0],
        min_length=4,
        max_length=4,
    )

    @field_validator("parent_T_child_xyz_m")
    @classmethod
    def finite_relative_xyz(cls, value: list[float] | None) -> list[float] | None:
        return None if value is None else _finite_vector(value, "parent_T_child_xyz_m")

    @field_validator("parent_T_child_quat_xyzw")
    @classmethod
    def relative_unit_quaternion(cls, value: list[float]) -> list[float]:
        _finite_vector(value, "parent_T_child_quat_xyzw")
        norm = math.sqrt(sum(item * item for item in value))
        if not math.isclose(norm, 1.0, rel_tol=1.0e-6, abs_tol=1.0e-6):
            raise ValueError("parent_T_child_quat_xyzw must be a unit quaternion")
        return value


class DetachEntityRequest(SceneCommandRequest):
    """Remove one runtime attachment while preserving the current child state."""

    pass


class BeginEntityDragRequest(SceneCommandRequest):
    grab_point_world_m: list[float] = Field(min_length=3, max_length=3)
    drag_id: SceneCommandId | None = Field(
        default=None,
        description="Optional drag transaction identity; omitted lets Core derive one.",
    )

    @field_validator("grab_point_world_m")
    @classmethod
    def finite_grab_point(cls, value: list[float]) -> list[float]:
        return _finite_vector(value, "grab_point_world_m")


class UpdateEntityDragRequest(SetEntityPoseRequest):
    pass


class FinishEntityDragRequest(SceneCommandRequest):
    pass


class KinematicsIkRequest(StrictDto):
    """Beginner-first IK request using the Run's selected solver and current state."""

    robot: EntityId
    base_frame: EntityId
    tip_frame: EntityId
    xyz_m: list[float] = Field(min_length=3, max_length=3)
    quat_xyzw: list[float] = Field(min_length=4, max_length=4)
    reference_frame: EntityId | None = None
    request_id: SceneCommandId | None = None
    group: GroupId | None = None
    position_tolerance_m: float = Field(default=1.0e-4, gt=0.0, le=1_000.0)
    orientation_tolerance_rad: float = Field(default=1.0e-3, gt=0.0, le=math.pi)
    max_iterations: int = Field(default=256, ge=1, le=100_000, strict=True)
    timeout_s: float = Field(default=1.0, gt=0.0, le=300.0)
    collision_mode: Literal["none", "self", "world", "self_and_world"] = "none"
    seed: int | None = Field(default=None, ge=0, le=2**63 - 1, strict=True)
    max_solutions: int = Field(default=1, ge=1, le=64, strict=True)

    @field_validator(
        "position_tolerance_m",
        "orientation_tolerance_rad",
        "timeout_s",
    )
    @classmethod
    def finite_positive_scalar(cls, value: float) -> float:
        if isinstance(value, bool) or not math.isfinite(value):
            raise ValueError("kinematics numeric values must be finite")
        return value

    @field_validator("xyz_m")
    @classmethod
    def finite_xyz(cls, value: list[float]) -> list[float]:
        return _finite_vector(value, "xyz_m")

    @field_validator("quat_xyzw")
    @classmethod
    def valid_quaternion(cls, value: list[float]) -> list[float]:
        _finite_vector(value, "quat_xyzw")
        if math.sqrt(sum(item * item for item in value)) < 1.0e-12:
            raise ValueError("quat_xyzw must have non-zero norm")
        return value


def _finite_vector(value: list[float], label: str) -> list[float]:
    if any(isinstance(item, bool) or not math.isfinite(item) for item in value):
        raise ValueError(f"{label} must contain finite numbers")
    return value


def _validate_visualization_geometry(value: VisualizationPrimitiveRequest) -> None:
    if value.positions_m is not None:
        for point in value.positions_m:
            if len(point) != 3:
                raise ValueError("positions_m must contain XYZ triples")
            _finite_vector(point, "positions_m")
    if value.segments_m is not None:
        for segment in value.segments_m:
            if len(segment) != 2 or any(len(point) != 3 for point in segment):
                raise ValueError("segments_m must contain pairs of XYZ triples")
            for point in segment:
                _finite_vector(point, "segments_m")
    if value.pose_values is not None:
        for pose in value.pose_values:
            if len(pose) != 7:
                raise ValueError("pose_values must contain XYZ plus XYZW")
            _finite_vector(pose, "pose_values")
            if not math.isclose(math.sqrt(sum(item * item for item in pose[3:])), 1.0, abs_tol=1.0e-5):
                raise ValueError("pose_values quaternions must be unit XYZW")
    if value.box_values is not None:
        for box in value.box_values:
            if len(box) != 10:
                raise ValueError("box_values must contain center XYZ, size XYZ, and XYZW")
            _finite_vector(box, "box_values")
            if any(item <= 0.0 for item in box[3:6]):
                raise ValueError("box sizes must be positive")
            if not math.isclose(math.sqrt(sum(item * item for item in box[6:])), 1.0, abs_tol=1.0e-5):
                raise ValueError("box_values quaternions must be unit XYZW")
    if value.sample_times_s is not None:
        _finite_vector(value.sample_times_s, "sample_times_s")
        if len(value.sample_times_s) != len(value.positions_m or []):
            raise ValueError("sample_times_s must align with trajectory positions")
        if any(right <= left for left, right in zip(value.sample_times_s, value.sample_times_s[1:], strict=False)):
            raise ValueError("sample_times_s must increase strictly")


def _validate_json_value(value: JsonValue, *, depth: int = 0, budget: list[int] | None = None) -> None:
    if depth > 12:
        raise ValueError("semantics exceeds the nesting-depth limit")
    remaining = [4096] if budget is None else budget
    remaining[0] -= 1
    if remaining[0] < 0:
        raise ValueError("semantics exceeds the entry-count limit")
    if value is None or type(value) in {bool, int}:
        return
    if type(value) is float:
        if not math.isfinite(value):
            raise ValueError("semantics contains a non-finite number")
        return
    if type(value) is str:
        if len(value.encode("utf-8")) > 4096:
            raise ValueError("semantics contains an oversized string")
        return
    if isinstance(value, list):
        for item in value:
            _validate_json_value(item, depth=depth + 1, budget=remaining)
        return
    if isinstance(value, dict):
        for key, item in value.items():
            if not key or len(key.encode("utf-8")) > 256:
                raise ValueError("semantics contains an invalid key")
            _validate_json_value(item, depth=depth + 1, budget=remaining)
        return
    raise ValueError("semantics contains a non-JSON value")


_IDEMPOTENCY_KEY = re.compile(r"^[A-Za-z0-9._:-]{1,128}$")


def validate_idempotency_key(value: str | None) -> str | None:
    if value is None:
        return None
    if not _IDEMPOTENCY_KEY.fullmatch(value):
        raise ValueError("idempotency key must match [A-Za-z0-9._:-]{1,128}")
    return value


__all__ = (
    "ApiErrorResponse",
    "BeginEntityDragRequest",
    "EmptyRequest",
    "ControlFrameRequest",
    "EntityId",
    "FrameId",
    "GroupId",
    "JointPathRequest",
    "KinematicsIkRequest",
    "MAX_UPLOAD_CONTENT_BYTES",
    "PhysicalTrackRequest",
    "PhysicalTracksRequest",
    "RunInspectRequest",
    "RunLaunchRequest",
    "SceneCommandId",
    "SceneCommandRequest",
    "SceneEntityId",
    "ServerPathLaunchSource",
    "SetEntityPoseRequest",
    "StepRequest",
    "VisualizationEventRequest",
    "VisualizationLifetimeRequest",
    "VisualizationMetricRequest",
    "VisualizationPrimitiveRequest",
    "VisualizationPublishRequest",
    "FinishEntityDragRequest",
    "UpdateEntityDragRequest",
    "UploadLaunchSource",
    "validate_idempotency_key",
)
