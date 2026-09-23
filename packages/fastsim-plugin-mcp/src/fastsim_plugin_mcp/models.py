"""Strict, bounded MCP tool inputs.

The FastSim HTTP server performs authoritative validation again.  These models
keep an agent request smaller than the public HTTP limits and reject ambiguous
or surplus fields before any network mutation can occur.
"""

from __future__ import annotations

import math
import re
from pathlib import PurePosixPath
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, JsonValue, StringConstraints, field_validator, model_validator

Identifier = Annotated[
    str,
    StringConstraints(min_length=1, max_length=256, pattern=r"^[A-Za-z0-9][A-Za-z0-9_.:/-]*$"),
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
    StringConstraints(min_length=1, max_length=128, pattern=r"^[A-Za-z0-9][A-Za-z0-9_.:/-]{0,127}$"),
]
ShortIdentifier = Annotated[
    str,
    StringConstraints(min_length=1, max_length=128, pattern=r"^[A-Za-z0-9][A-Za-z0-9_.:/-]*$"),
]
CameraId = Annotated[
    str,
    StringConstraints(min_length=9, max_length=136, pattern=r"^sensors\.[A-Za-z][A-Za-z0-9_-]{0,127}$"),
]
DeformableId = Annotated[
    str,
    StringConstraints(min_length=13, max_length=140, pattern=r"^deformables\.[A-Za-z][A-Za-z0-9_-]{0,127}$"),
]
OperationId = Annotated[
    str,
    StringConstraints(
        min_length=36,
        max_length=36,
        pattern=r"^[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}$",
    ),
]
IdempotencyKey = Annotated[
    str,
    StringConstraints(min_length=1, max_length=128, pattern=r"^[A-Za-z0-9._:-]+$"),
]
Reason = Annotated[str, StringConstraints(min_length=1, max_length=256, strip_whitespace=True)]
VersionedId = Annotated[
    str,
    StringConstraints(min_length=3, max_length=128, pattern=r"^[a-z][a-z0-9_.-]*@[1-9][0-9]*$"),
]
UnitId = Annotated[
    str,
    StringConstraints(min_length=1, max_length=64, pattern=r"^[A-Za-z][A-Za-z0-9*/^_.-]*$"),
]


class StrictRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)


class EmptyRequest(StrictRequest):
    pass


class HealthRequest(StrictRequest):
    target: Literal["live", "ready", "both"] = Field(
        default="both",
        description="Select process liveness, admission readiness, or both side-effect-free checks.",
    )


class ScenarioRequest(StrictRequest):
    section: Literal["summary", "source", "scene", "behavior", "evaluation"] = Field(
        default="summary",
        description="Read one immutable Scenario projection; optional sections may return not_found.",
    )


class PluginStatusRequest(StrictRequest):
    instance: ShortIdentifier | None = Field(
        default=None,
        description="Exact plugin instance, or null for the bounded host snapshot.",
    )


class PluginEventsRequest(StrictRequest):
    after_sequence: int = Field(default=0, ge=0, le=2**63 - 1)
    limit: int = Field(default=50, ge=1, le=100)
    instance: ShortIdentifier | None = None
    topic: (
        Annotated[
            str,
            StringConstraints(min_length=1, max_length=128, pattern=r"^[A-Za-z0-9_.:-]+$"),
        ]
        | None
    ) = None


class ServerLogsRequest(StrictRequest):
    after_sequence: int = Field(default=0, ge=0, le=2**63 - 1)
    limit: int = Field(default=200, ge=1, le=500)
    wait_s: float = Field(default=0.0, ge=0.0, le=30.0)

    @field_validator("wait_s")
    @classmethod
    def finite_wait(cls, value: float) -> float:
        result = _finite(value, "wait_s")
        assert result is not None
        return result


class RunArtifactsRequest(StrictRequest):
    generation: int = Field(
        ge=1,
        le=2**63 - 1,
        description="Exact persistent Server slot generation owning the committed artifacts.",
    )


class SceneFilterRequest(StrictRequest):
    entity_ids: list[Identifier] = Field(default_factory=list, max_length=32)
    link_ids: list[Identifier] = Field(default_factory=list, max_length=32)
    kinds: list[Identifier] = Field(default_factory=list, max_length=32)
    enabled: bool | None = None

    @field_validator("entity_ids", "link_ids", "kinds")
    @classmethod
    def unique_filters(cls, value: list[str]) -> list[str]:
        if len(set(value)) != len(value):
            raise ValueError("filter values must be unique")
        return value


class ListEntitiesRequest(SceneFilterRequest):
    offset: int = Field(default=0, ge=0, le=100_000)
    limit: int = Field(default=100, ge=1, le=200)


class EntityRequest(StrictRequest):
    entity_id: Identifier


class CameraScreenshotRequest(StrictRequest):
    entity_id: CameraId
    timeout_s: float | None = Field(default=None, gt=0.0, le=30.0)

    @field_validator("timeout_s")
    @classmethod
    def finite_timeout(cls, value: float | None) -> float | None:
        return _finite(value, "timeout_s")


class DeformableStateRequest(StrictRequest):
    entity_id: DeformableId
    sample_count: int = Field(
        default=16,
        ge=0,
        le=64,
        description="Number of evenly distributed nodes to include after computing whole-body statistics.",
    )
    timeout_s: float | None = Field(default=None, gt=0.0, le=30.0)

    @field_validator("timeout_s")
    @classmethod
    def finite_timeout(cls, value: float | None) -> float | None:
        return _finite(value, "timeout_s")


class FrameTransformRequest(StrictRequest):
    source: Identifier
    target: Identifier
    generation: int | None = Field(default=None, ge=1, le=2**63 - 1)


class GeometryReferencesRequest(StrictRequest):
    entity_ids: list[Identifier] = Field(default_factory=list, max_length=32)
    motion_classes: list[Literal["dynamic", "kinematic", "static"]] = Field(default_factory=list, max_length=3)
    collision_layers: list[ShortIdentifier] = Field(default_factory=list, max_length=32)
    purposes: list[Literal["collision", "planning_proxy", "visual"]] = Field(default_factory=list, max_length=3)
    representations: list[
        Literal[
            "box",
            "capsule",
            "compound",
            "convex_mesh",
            "cylinder",
            "heightfield",
            "halfspace",
            "sdf",
            "sphere",
            "triangle_mesh",
            "voxel",
        ]
    ] = Field(default_factory=list, max_length=11)
    include_transforms: bool = False
    offset: int = Field(default=0, ge=0, le=100_000)
    limit: int = Field(default=100, ge=1, le=200)

    @field_validator("entity_ids", "motion_classes", "collision_layers", "purposes", "representations")
    @classmethod
    def unique_geometry_filters(cls, value: list[str]) -> list[str]:
        if len(set(value)) != len(value):
            raise ValueError("geometry filter values must be unique")
        return value


class SolveIkRequest(StrictRequest):
    """Solve one end-effector pose from the current committed robot state."""

    robot: Identifier = Field(description="Robot entity ID or Scenario alias.")
    base_frame: Identifier = Field(description="Base frame of the selected serial chain.")
    tip_frame: Identifier = Field(description="End-effector frame to place at the target pose.")
    xyz_m: list[float] = Field(min_length=3, max_length=3, description="Target position in metres.")
    quat_xyzw: list[float] = Field(min_length=4, max_length=4, description="Target orientation as xyzw.")
    reference_frame: Identifier | None = Field(
        default=None,
        description="Frame expressing the target pose; omit to use base_frame.",
    )
    request_id: ShortIdentifier | None = Field(
        default=None,
        description="Optional retry-stable solve identity; omit for an automatically generated ID.",
    )
    group: ShortIdentifier | None = Field(default=None, description="Optional actuator group for a multi-group robot.")
    position_tolerance_m: float = Field(default=1.0e-4, gt=0.0, le=1_000.0)
    orientation_tolerance_rad: float = Field(default=1.0e-3, gt=0.0, le=math.pi)
    max_iterations: int = Field(default=256, ge=1, le=100_000)
    timeout_s: float = Field(default=1.0, gt=0.0, le=300.0)
    collision_mode: Literal["none", "self", "world", "self_and_world"] = "none"
    seed: int | None = Field(default=None, ge=0, le=2**63 - 1)
    max_solutions: int = Field(default=1, ge=1, le=64)

    @field_validator("position_tolerance_m", "orientation_tolerance_rad", "timeout_s")
    @classmethod
    def finite_scalars(cls, value: float) -> float:
        result = _finite(value, "kinematics value")
        assert result is not None
        return result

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


class ControlStateRequest(StrictRequest):
    timeout_s: float | None = Field(default=None, gt=0.0, le=30.0)

    @field_validator("timeout_s")
    @classmethod
    def finite_timeout(cls, value: float | None) -> float | None:
        return _finite(value, "timeout_s")


class DebugBundleRequest(StrictRequest):
    entity_ids: list[Identifier] = Field(
        default_factory=list,
        max_length=8,
        description="Optional entities to focus in scene, state, and geometry sections.",
    )
    camera_entity_id: CameraId | None = Field(
        default=None,
        description="Optional scene camera to attach as one MCP image.",
    )
    include_geometry: bool = Field(
        default=False,
        description="Include bounded collision/planning geometry and current transforms.",
    )
    log_limit: int = Field(default=100, ge=1, le=200)
    event_limit: int = Field(default=50, ge=1, le=100)
    operation_limit: int = Field(default=50, ge=1, le=100)

    @field_validator("entity_ids")
    @classmethod
    def unique_entities(cls, value: list[str]) -> list[str]:
        if len(set(value)) != len(value):
            raise ValueError("entity_ids must be unique")
        return value


OperationState = Literal["queued", "running", "cancellation_requested", "succeeded", "failed", "cancelled"]


class ListOperationsRequest(StrictRequest):
    offset: int = Field(default=0, ge=0, le=100_000)
    limit: int = Field(default=50, ge=1, le=100)
    state: OperationState | None = None
    kind: (
        Annotated[
            str,
            StringConstraints(min_length=1, max_length=128, pattern=r"^[a-z][a-z0-9_.-]*$"),
        ]
        | None
    ) = None


class OperationRequest(StrictRequest):
    operation_id: OperationId


class MutationRequest(StrictRequest):
    confirm: Literal[True] = Field(description="Must be exactly true for every FastSim mutation.")
    reason: Reason = Field(description="Short human-auditable intent, never forwarded into the simulation.")


class IdempotentMutationRequest(MutationRequest):
    idempotency_key: IdempotencyKey = Field(
        description="Caller-stable key used by fastsim-http/1 to deduplicate retries.",
    )


class AwaitableMutationRequest(IdempotentMutationRequest):
    wait_timeout_s: float = Field(
        default=0.0,
        ge=0.0,
        le=60.0,
        description=(
            "Zero returns after submission; a positive value polls the operation for at most this many seconds."
        ),
    )

    @field_validator("wait_timeout_s")
    @classmethod
    def finite_wait(cls, value: float) -> float:
        result = _finite(value, "wait_timeout_s")
        assert result is not None
        return result


class LifecycleRequest(AwaitableMutationRequest):
    action: Literal["prepare", "start", "pause", "resume", "step", "reset", "stop", "close"]
    expected_generation: int = Field(ge=1, le=2**63 - 1)
    count: int = Field(default=1, ge=1, le=1000, description="Used only by the step action.")

    @model_validator(mode="after")
    def count_only_for_step(self) -> LifecycleRequest:
        if self.action != "step" and self.count != 1:
            raise ValueError("count may differ from 1 only for action='step'")
        return self


class LaunchCatalogRunRequest(AwaitableMutationRequest):
    root: Annotated[
        str,
        StringConstraints(min_length=1, max_length=64, pattern=r"^[A-Za-z][A-Za-z0-9_-]*$"),
    ]
    config: Annotated[str, StringConstraints(min_length=1, max_length=1024)]
    target_state: Literal["open", "prepared", "running"] = "running"

    @field_validator("config")
    @classmethod
    def safe_relative_config(cls, value: str) -> str:
        if "\\" in value or "\x00" in value:
            raise ValueError("config must be a portable POSIX relative path")
        path = PurePosixPath(value)
        if path.is_absolute() or any(part in {"", ".", ".."} for part in path.parts):
            raise ValueError("config must stay below the selected launch root")
        if path.suffix.lower() not in {".yaml", ".yml", ".json", ".toml"}:
            raise ValueError("config must end in .yaml, .yml, .json, or .toml")
        return value


class LaunchConfigRunRequest(AwaitableMutationRequest):
    filename: Annotated[
        str,
        StringConstraints(
            min_length=5,
            max_length=128,
            pattern=r"^[A-Za-z0-9][A-Za-z0-9_.-]*\.(?:yaml|yml|json|toml)$",
        ),
    ] = Field(
        default="run.yaml",
        description="Portable basename used only to select the FastSim configuration codec.",
    )
    content: str = Field(
        min_length=1,
        max_length=1_048_576,
        description="Complete standalone FastSim YAML, JSON, or TOML configuration text.",
    )
    target_state: Literal["open", "prepared", "running"] = "running"

    @field_validator("content")
    @classmethod
    def bounded_utf8_content(cls, value: str) -> str:
        if "\x00" in value:
            raise ValueError("content must not contain NUL bytes")
        if len(value.encode("utf-8")) > 1_048_576:
            raise ValueError("content exceeds the 1 MiB MCP configuration limit")
        return value


class JointPathRequest(AwaitableMutationRequest):
    actor: Identifier
    group: ShortIdentifier
    path: list[list[float]] = Field(min_length=1, max_length=256)
    dt: float = Field(gt=0.0, le=10.0)
    preempt: bool = False
    timeout_s: float | None = Field(default=None, gt=0.0, le=300.0)
    expected_generation: int = Field(ge=1, le=2**63 - 1)

    @field_validator("dt", "timeout_s")
    @classmethod
    def finite_scalars(cls, value: float | None) -> float | None:
        return _finite(value, "numeric value")

    @field_validator("path")
    @classmethod
    def bounded_path(cls, value: list[list[float]]) -> list[list[float]]:
        width: int | None = None
        count = 0
        for frame in value:
            if not 1 <= len(frame) <= 64:
                raise ValueError("each path frame must contain 1 to 64 axes")
            if width is None:
                width = len(frame)
            elif len(frame) != width:
                raise ValueError("all path frames must have the same axis count")
            count += len(frame)
            for item in frame:
                _finite_bounded(item, "path value")
        if count > 16_384:
            raise ValueError("path exceeds 16384 numeric values")
        return value


class ControlFrameRequest(StrictRequest):
    time_from_start_s: float = Field(ge=0.0, le=300.0)
    axes: list[ShortIdentifier] = Field(min_length=1, max_length=64)
    values: list[float] = Field(min_length=1, max_length=64)
    units: list[UnitId] = Field(min_length=1, max_length=64)
    frame: Identifier | None = None

    @field_validator("time_from_start_s")
    @classmethod
    def finite_time(cls, value: float) -> float:
        result = _finite(value, "time_from_start_s")
        assert result is not None
        return result

    @field_validator("values")
    @classmethod
    def finite_values(cls, value: list[float]) -> list[float]:
        for item in value:
            _finite_bounded(item, "control value")
        return value

    @model_validator(mode="after")
    def aligned_axes(self) -> ControlFrameRequest:
        if len(self.axes) != len(self.values) or len(self.axes) != len(self.units):
            raise ValueError("axes, values, and units must have identical lengths")
        if len(set(self.axes)) != len(self.axes):
            raise ValueError("axes must be unique")
        return self


class PhysicalTrackRequest(StrictRequest):
    entity_id: Identifier
    resource_group: ShortIdentifier
    controller: VersionedId
    command_space: VersionedId
    frames: list[ControlFrameRequest] = Field(min_length=1, max_length=512)
    interpolation: Literal["zero_order_hold", "linear"] = "zero_order_hold"
    semantics: dict[str, JsonValue] = Field(default_factory=dict)

    @field_validator("frames")
    @classmethod
    def coherent_frames(cls, value: list[ControlFrameRequest]) -> list[ControlFrameRequest]:
        if value[0].time_from_start_s != 0.0:
            raise ValueError("track timeline must start at 0 seconds")
        baseline = (value[0].axes, value[0].units, value[0].frame)
        previous = -1.0
        for frame in value:
            if frame.time_from_start_s <= previous:
                raise ValueError("track frame times must be strictly increasing")
            if (frame.axes, frame.units, frame.frame) != baseline:
                raise ValueError("track axes, units, and frame must remain stable")
            previous = frame.time_from_start_s
        return value

    @field_validator("semantics")
    @classmethod
    def bounded_semantics(cls, value: dict[str, JsonValue]) -> dict[str, JsonValue]:
        _validate_json(value)
        return value


class PhysicalTracksRequest(AwaitableMutationRequest):
    tracks: list[PhysicalTrackRequest] = Field(min_length=1, max_length=16)
    preempt: bool = False
    timeout_s: float | None = Field(default=None, gt=0.0, le=300.0)
    expected_generation: int = Field(ge=1, le=2**63 - 1)

    @field_validator("timeout_s")
    @classmethod
    def finite_timeout(cls, value: float | None) -> float | None:
        return _finite(value, "timeout_s")

    @field_validator("tracks")
    @classmethod
    def bounded_tracks(cls, value: list[PhysicalTrackRequest]) -> list[PhysicalTrackRequest]:
        resources = [(track.entity_id, track.resource_group) for track in value]
        if len(set(resources)) != len(resources):
            raise ValueError("tracks cannot overlap one actuator resource")
        if sum(len(track.frames) for track in value) > 2048:
            raise ValueError("tracks exceed the 2048-frame MCP limit")
        return value


class CancelOperationRequest(MutationRequest):
    operation_id: OperationId


class SceneMutationRequest(MutationRequest):
    generation: int | None = Field(
        default=None,
        ge=1,
        le=2**63 - 1,
        description="Optional simulation-generation fence; omit to bind when Core submits the command.",
    )
    command_id: SceneCommandId | None = Field(
        default=None,
        description="Optional retry-stable identity; reuse it only when retrying the exact same command.",
    )
    deadline_s: float | None = Field(default=None, gt=0.0, le=300.0)

    @field_validator("deadline_s")
    @classmethod
    def finite_deadline(cls, value: float | None) -> float | None:
        return _finite(value, "deadline_s")


class SetEntityPoseRequest(SceneMutationRequest):
    entity_id: SceneEntityId = Field(description="Existing FastSim entity, for example objects.cube.")
    xyz_m: list[float] = Field(
        min_length=3,
        max_length=3,
        description="Target world position in metres as [x, y, z].",
    )
    quat_xyzw: list[float] = Field(
        default=[0.0, 0.0, 0.0, 1.0],
        min_length=4,
        max_length=4,
        description="Target world orientation as unit quaternion [x, y, z, w].",
    )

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


class AttachEntityRequest(SceneMutationRequest):
    child_entity_id: SceneEntityId = Field(
        description="Existing rigid or articulated child entity to attach."
    )
    parent_entity_id: SceneEntityId = Field(description="Existing rigid or articulated parent entity.")
    parent_link_name: SceneCommandId | None = Field(
        default=None,
        description="Optional parent Link; omit to use the parent root body.",
    )
    child_link_name: SceneCommandId | None = Field(
        default=None,
        description="Optional articulated child Link; omit for an ordinary rigid object or root body.",
    )
    attachment_id: SceneCommandId | None = Field(
        default=None,
        description="Optional stable attachment identity; omit to let FastSim derive one.",
    )
    parent_T_child_xyz_m: list[float] | None = Field(
        default=None,
        min_length=3,
        max_length=3,
        description="Optional child position in the selected parent frame; omit to preserve the current pose.",
    )
    parent_T_child_quat_xyzw: list[float] = Field(
        default=[0.0, 0.0, 0.0, 1.0],
        min_length=4,
        max_length=4,
        description="Child orientation in the selected parent frame as [x, y, z, w].",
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


class DetachEntityRequest(SceneMutationRequest):
    child_entity_id: SceneEntityId = Field(description="Rigid or articulated child entity currently attached.")
    attachment_id: SceneCommandId = Field(description="attachment_id returned by fastsim_attach_entity.")


class BeginEntityDragRequest(SceneMutationRequest):
    entity_id: SceneEntityId = Field(description="Existing FastSim entity to drag.")
    grab_point_world_m: list[float] = Field(
        min_length=3,
        max_length=3,
        description="World-space point where the drag grabs the entity, as [x, y, z] metres.",
    )
    drag_id: SceneCommandId | None = Field(
        default=None,
        description="Optional drag identity; omit to let Core derive one and read it from the result.",
    )

    @field_validator("grab_point_world_m")
    @classmethod
    def finite_grab_point(cls, value: list[float]) -> list[float]:
        return _finite_vector(value, "grab_point_world_m")


class UpdateEntityDragRequest(SetEntityPoseRequest):
    drag_id: SceneCommandId = Field(description="drag_id returned by fastsim_begin_entity_drag.")


class FinishEntityDragRequest(SceneMutationRequest):
    entity_id: SceneEntityId = Field(description="Existing FastSim entity participating in the drag.")
    drag_id: SceneCommandId = Field(description="drag_id returned by fastsim_begin_entity_drag.")


class VisualizationSnapshotRequest(StrictRequest):
    layer: Identifier | None = None
    group: Identifier | None = None
    include_metrics: bool = True
    include_events: bool = True


class VisualizationLifetimeRequest(StrictRequest):
    mode: Literal["frame", "steps", "persistent", "manual"] = "persistent"
    step_count: int | None = Field(default=None, ge=1, le=1_000_000)

    @model_validator(mode="after")
    def coherent(self) -> VisualizationLifetimeRequest:
        if (self.mode == "steps") != (self.step_count is not None):
            raise ValueError("step_count is required only when lifetime mode is steps")
        return self


class VisualizationPrimitiveRequest(StrictRequest):
    primitive_id: Identifier
    kind: Literal["points", "lines", "poses", "labels", "boxes", "trajectory"]
    layer: Identifier = "debug"
    group: Identifier = "agent"
    frame_id: Identifier = "world"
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
        _validate_json(self.metadata)
        return self


class VisualizeRequest(MutationRequest):
    primitives: list[VisualizationPrimitiveRequest] = Field(min_length=1, max_length=128)
    event_id: SceneCommandId | None = None
    generation: int | None = Field(default=None, ge=1, le=2**63 - 1)
    deadline_s: float | None = Field(default=None, gt=0.0, le=30.0)

    @field_validator("deadline_s")
    @classmethod
    def finite_deadline(cls, value: float | None) -> float | None:
        return _finite(value, "deadline_s")


class ClearVisualizationRequest(MutationRequest):
    layer: Identifier | None = None
    group: Identifier | None = None
    primitive_id: Identifier | None = None
    generation: int | None = Field(default=None, ge=1, le=2**63 - 1)
    deadline_s: float | None = Field(default=None, gt=0.0, le=30.0)

    @field_validator("deadline_s")
    @classmethod
    def finite_deadline(cls, value: float | None) -> float | None:
        return _finite(value, "deadline_s")


class VisualizationMetricRequest(MutationRequest):
    series_id: Identifier
    values: dict[Identifier, float] = Field(min_length=1, max_length=256)
    units: dict[Identifier, str] = Field(min_length=1, max_length=256)
    metadata: dict[str, JsonValue] = Field(default_factory=dict)

    @model_validator(mode="after")
    def coherent(self) -> VisualizationMetricRequest:
        if set(self.values) != set(self.units):
            raise ValueError("units must match metric value names")
        for value in self.values.values():
            _finite_bounded(value, "metric value")
        _validate_json(self.metadata)
        return self


class VisualizationEventRequest(MutationRequest):
    event_id: Identifier
    message: Annotated[str, StringConstraints(min_length=1, max_length=4096)]
    category: Identifier = "application"
    severity: Literal["debug", "info", "warning", "error", "critical"] = "info"
    metadata: dict[str, JsonValue] = Field(default_factory=dict)

    @field_validator("metadata")
    @classmethod
    def portable_metadata(cls, value: dict[str, JsonValue]) -> dict[str, JsonValue]:
        _validate_json(value)
        return value


def _finite(value: float | None, label: str) -> float | None:
    if value is not None and (isinstance(value, bool) or not math.isfinite(value)):
        raise ValueError(f"{label} must be finite")
    return value


def _finite_bounded(value: float, label: str) -> None:
    if isinstance(value, bool) or not math.isfinite(value) or abs(value) > 1.0e9:
        raise ValueError(f"{label} must be finite and within +/-1e9")


def _finite_vector(value: list[float], label: str) -> list[float]:
    for item in value:
        _finite_bounded(item, label)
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


def _validate_json(value: JsonValue, *, depth: int = 0, budget: list[int] | None = None) -> None:
    if depth > 8:
        raise ValueError("semantics exceeds the nesting-depth limit")
    remaining = [1024] if budget is None else budget
    remaining[0] -= 1
    if remaining[0] < 0:
        raise ValueError("semantics exceeds the entry-count limit")
    if value is None or type(value) in {bool, int}:
        return
    if type(value) is float:
        _finite_bounded(value, "semantics number")
        return
    if type(value) is str:
        if len(value.encode("utf-8")) > 2048:
            raise ValueError("semantics contains an oversized string")
        return
    if isinstance(value, list):
        for item in value:
            _validate_json(item, depth=depth + 1, budget=remaining)
        return
    if isinstance(value, dict):
        for key, item in value.items():
            if not re.fullmatch(r"[^\x00]{1,128}", key):
                raise ValueError("semantics contains an invalid key")
            _validate_json(item, depth=depth + 1, budget=remaining)
        return
    raise ValueError("semantics contains a non-JSON value")


__all__ = (
    "BeginEntityDragRequest",
    "CameraScreenshotRequest",
    "CancelOperationRequest",
    "ClearVisualizationRequest",
    "ControlStateRequest",
    "DeformableStateRequest",
    "EmptyRequest",
    "EntityRequest",
    "FinishEntityDragRequest",
    "FrameTransformRequest",
    "GeometryReferencesRequest",
    "HealthRequest",
    "JointPathRequest",
    "LaunchCatalogRunRequest",
    "LaunchConfigRunRequest",
    "LifecycleRequest",
    "ListEntitiesRequest",
    "ListOperationsRequest",
    "OperationRequest",
    "PhysicalTracksRequest",
    "PluginEventsRequest",
    "PluginStatusRequest",
    "RunArtifactsRequest",
    "ScenarioRequest",
    "ServerLogsRequest",
    "SetEntityPoseRequest",
    "SolveIkRequest",
    "StrictRequest",
    "UpdateEntityDragRequest",
    "VisualizationEventRequest",
    "VisualizationLifetimeRequest",
    "VisualizationMetricRequest",
    "VisualizationPrimitiveRequest",
    "VisualizationSnapshotRequest",
    "VisualizeRequest",
)
