"""Mission-private dynamic navigation world materialization.

This module consumes one coherent FastSim planning capture.  It deliberately
does not own capture or control lifecycle and is not a public Mission contract.
"""

from __future__ import annotations

import asyncio
import hashlib
import math
import struct
from array import array
from bisect import bisect_left, bisect_right
from collections import OrderedDict
from collections.abc import Awaitable, Callable, Iterator, Mapping
from dataclasses import dataclass, field
from enum import StrEnum
from itertools import pairwise
from threading import Event
from typing import Protocol, TypeVar, cast, runtime_checkable

from fastsim.api.geometry import (
    GeometryAxis,
    GeometryAxisConvention,
    GeometryCatalogEntry,
    GeometryContentProfile,
    GeometryDType,
    GeometryPurpose,
    GeometryRepresentation,
    GeometryResourceLeaseDescriptor,
    GeometryResourceReadRequest,
    InlineBox,
    InlineCapsule,
    InlineCompound,
    InlineCompoundPart,
    InlineCylinder,
    InlineHalfspace,
    InlineSphere,
    MeshResourceSchema,
    ResolvedGeometryResourceBatch,
    SceneGeometryError,
    SignedGeometryAxis,
    validate_geometry_projection,
)
from fastsim.api.planning import PlanningCaptureView, PlanningGeometryResourceRef
from fastsim.api.scene import Pose

from fastsim_plugin_mission._geometry_cache import _Mesh, _resource_mesh_key, _ResourceMeshCache
from fastsim_plugin_mission._thread_runner import run_one_shot_thread
from fastsim_plugin_mission.navigation_scale import NavigationEntityScales
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.navigation.types import (
    MultiPolygonFootprint,
    NavigationCostmap,
    NavigationPath,
    NavigationPathValidationRequest,
    NavigationPathValidationResult,
)

_RESOLUTION_M = 0.05
_WINDOW_MARGIN_M = 2.0
_MAX_MAP_DIMENSION_CELLS = 1024
_MAX_MAP_CELLS = 1_000_000
# The navigation projection uses the captured moving assembly itself as its
# vertical query volume.  Raising the lower boundary by this tiny contact
# epsilon excludes a supporting floor whose top surface merely touches the
# robot.  The fixed upper allowance keeps near-overhead geometry conservative
# without exposing another navigation-world configuration surface.
_VERTICAL_CONTACT_EPSILON_M = 1.0e-4
_VERTICAL_UPWARD_ALLOWANCE_M = 0.05
_ROUND_SHAPE_SIDES = 20
_MAX_RELEVANT_GEOMETRIES = 65_536
_MAX_CAPTURE_GEOMETRIES = 100_000
_MAX_RESOURCE_COUNT = _MAX_RELEVANT_GEOMETRIES
_RESOURCE_RESOLVE_BATCH_SIZE = 4096
_MAX_RESOURCE_BYTES = 64 * 1024 * 1024
_MAX_TOTAL_RESOURCE_BYTES = 256 * 1024 * 1024
_MAX_MESH_VERTICES = 250_000
_MAX_MESH_TRIANGLES = 500_000
_MAX_RASTER_POLYGONS = 500_000
_MAX_RASTER_CELL_TESTS = 10_000_000
_MAX_FOOTPRINT_COMPONENTS = 1_024
_MAX_FOOTPRINT_VERTICES = 100_000
_MAX_PATH_POSES = 4_096
_MAX_PATH_CORRIDOR_TESTS = 2_000_000
_RESOURCE_METADATA_CACHE_LIMIT = _MAX_RESOURCE_COUNT * 2
_RESOURCE_PAYLOAD_CACHE_ENTRY_LIMIT = _MAX_RESOURCE_COUNT * 2
_RESOURCE_PAYLOAD_CACHE_BYTE_LIMIT = _MAX_TOTAL_RESOURCE_BYTES
# Every captured moving collider is projected exactly and then conservatively
# Minkowski-inflated by this fixed L-infinity square.  Revalidation may reuse
# the footprint only when the entire collider's possible point displacement is
# no greater than this already-published safety envelope.
_FOOTPRINT_MOTION_MARGIN_M = 0.005
# Native fixed constraints can report sub-micron pose noise between adjacent
# coherent captures even though their attachment identity and geometry closure
# are unchanged.  Keep this tolerance far below the independently enforced
# moving-footprint safety margin; larger local-transform changes still force a
# rebuild before control admission.
_ATTACHMENT_TRANSLATION_TOLERANCE_M = 1.0e-5
_ATTACHMENT_ROTATION_TOLERANCE_RAD = 1.0e-5
_LOGICAL_PAYLOAD_TRANSLATION_TOLERANCE_M = 1.0e-3
_LOGICAL_PAYLOAD_ROTATION_TOLERANCE_RAD = 1.0e-3
_MAX_LOGICAL_PAYLOAD_SELECTIONS = 256

_Point2 = tuple[float, float]
_Point3 = tuple[float, float, float]
_Polygon = tuple[_Point2, ...]
_T = TypeVar("_T")
_ProgressCallback = Callable[[str, int, int], None]
_PathValidationCallback = Callable[
    [NavigationPathValidationRequest],
    Awaitable[NavigationPathValidationResult],
]


@runtime_checkable
class NavigationWorldSource(Protocol):
    """Minimal public geometry source consumed by the Mission projector."""

    @property
    def planning(self) -> PlanningCaptureView: ...

    async def resolve_many(
        self,
        refs: tuple[PlanningGeometryResourceRef, ...] | None = None,
        *,
        timeout: float | None = None,
    ) -> ResolvedGeometryResourceBatch: ...


class _WorkerCancelled(Exception):
    pass


@dataclass(slots=True)
class _WorkCancellation:
    event: Event

    def check(self) -> None:
        if self.event.is_set():
            raise _WorkerCancelled


class NavigationWorldErrorCode(StrEnum):
    INVALID_INPUT = "invalid_input"
    REVISION_REGRESSION = "revision_regression"
    BUILD_BUSY = "build_busy"
    CAPTURE_MISMATCH = "capture_mismatch"
    CAPTURE_INCOMPLETE = "capture_incomplete"
    ROBOT_GEOMETRY_MISSING = "robot_geometry_missing"
    PAYLOAD_GEOMETRY_MISSING = "payload_geometry_missing"
    RESOURCE_MISSING = "resource_missing"
    RESOURCE_INVALID = "resource_invalid"
    UNSUPPORTED_GEOMETRY = "unsupported_geometry"
    FOOTPRINT_INVALID = "footprint_invalid"
    COSTMAP_LIMIT = "costmap_limit"


class NavigationWorldRevalidationDisposition(StrEnum):
    CURRENT = "current"
    STALE = "stale"
    REJECTED = "rejected"


class NavigationWorldRevalidationCode(StrEnum):
    CURRENT = "current"
    SOURCE_MISMATCH = "source_mismatch"
    RUN_MISMATCH = "run_mismatch"
    PLAN_MISMATCH = "plan_mismatch"
    GENERATION_MISMATCH = "generation_mismatch"
    CATALOG_MISMATCH = "catalog_mismatch"
    WORLD_FRAME_MISMATCH = "world_frame_mismatch"
    BASE_CHANGED = "base_changed"
    GOAL_CHANGED = "goal_changed"
    ATTACHMENT_CHANGED = "attachment_changed"
    ROBOT_GEOMETRY_CHANGED = "robot_geometry_changed"
    OBSTACLE_GEOMETRY_CHANGED = "obstacle_geometry_changed"
    PATH_VALIDATION_FAILED = "path_validation_failed"


class NavigationWorldError(RuntimeError):
    """Typed fail-closed error raised before a navigation context is published."""

    def __init__(
        self,
        code: NavigationWorldErrorCode,
        message: str,
        *,
        geometry_id: str | None = None,
        entity_id: str | None = None,
    ) -> None:
        super().__init__(message)
        self.code = code
        self.geometry_id = geometry_id
        self.entity_id = entity_id


@dataclass(frozen=True, slots=True)
class NavigationWorldRevalidation:
    disposition: NavigationWorldRevalidationDisposition
    code: NavigationWorldRevalidationCode
    message: str
    geometry_id: str | None = None
    entity_id: str | None = None

    @property
    def is_current(self) -> bool:
        return self.disposition is NavigationWorldRevalidationDisposition.CURRENT

    @property
    def rebuild_required(self) -> bool:
        return self.disposition is NavigationWorldRevalidationDisposition.STALE

    @property
    def rejected(self) -> bool:
        return self.disposition is NavigationWorldRevalidationDisposition.REJECTED


@dataclass(frozen=True, slots=True)
class WorldSE2:
    x_m: float
    y_m: float
    yaw_rad: float

    def __post_init__(self) -> None:
        values = (self.x_m, self.y_m, self.yaw_rad)
        if any(isinstance(value, bool) or not isinstance(value, (int, float)) for value in values):
            raise TypeError("world SE(2) coordinates must be numbers")
        canonical = tuple(float(value) for value in values)
        if not all(math.isfinite(value) for value in canonical):
            raise ValueError("world SE(2) coordinates must be finite")
        object.__setattr__(self, "x_m", canonical[0])
        object.__setattr__(self, "y_m", canonical[1])
        object.__setattr__(self, "yaw_rad", canonical[2])


@dataclass(frozen=True, slots=True)
class NavigationResourceProvenance:
    geometry_id: str
    representation: str
    sha256: str
    byte_size: int


@dataclass(frozen=True, slots=True)
class NavigationWorldProvenance:
    capture_id: str
    run_id: str
    plan_digest: str
    generation: int
    sim_tick: int
    scene_sequence: int
    captured_monotonic_ns: int
    world_revision: int
    catalog_revision: int
    geometry_revision: int
    transform_revision: int
    attachment_revision: int
    catalog_content_sha256: str
    world_frame_id: str
    robot_entity_id: str
    attached_payload_entity_ids: tuple[str, ...]
    context_revision: int
    base_world: WorldSE2
    goal_world: WorldSE2
    moving_min_z_m: float
    moving_max_z_m: float
    vertical_contact_epsilon_m: float
    vertical_upward_allowance_m: float
    geometry_ids: tuple[str, ...]
    resources: tuple[NavigationResourceProvenance, ...]
    plugin_instance_id: str | None = None
    session_id: str | None = None
    profile: str | None = None
    authorization_digest: str | None = None
    dependency_scope_universe: tuple[str, ...] = ()
    provider_id: str | None = None
    world_id: str | None = None
    environment_index: int | None = None
    goal_worlds: tuple[WorldSE2, ...] = ()


@dataclass(frozen=True, slots=True)
class NavigationLogicalPayload:
    """Task-private intent identity, never a native physical attachment record."""

    robot_entity_id: str
    object_entity_id: str
    anchor_link_id: str
    solver_profile: str
    selection_token: object = field(repr=False)

    def __post_init__(self) -> None:
        for name in ("robot_entity_id", "object_entity_id", "anchor_link_id", "solver_profile"):
            value = getattr(self, name)
            if type(value) is not str or not value.strip():
                raise ValueError(f"logical navigation payload {name} must be non-empty")
        if (self.object_entity_id == self.robot_entity_id or self.selection_token is None
                or type(self.selection_token) in (str, bytes, int, float, bool, tuple, frozenset)):
            raise ValueError("logical payload requires a separate object and a retained selection identity")

    def __eq__(self, other: object) -> bool:
        return type(other) is NavigationLogicalPayload and (
            self.robot_entity_id, self.object_entity_id, self.anchor_link_id, self.solver_profile
        ) == (
            other.robot_entity_id, other.object_entity_id, other.anchor_link_id, other.solver_profile
        ) and self.selection_token is other.selection_token

    def __hash__(self) -> int:
        return hash((self.robot_entity_id, self.object_entity_id, self.anchor_link_id,
                     self.solver_profile, id(self.selection_token)))


@dataclass(frozen=True, slots=True)
class _NavigationLogicalWitness:
    object_entity_id: str
    anchor_link_id: str
    anchor_T_object: Pose
    angular_tolerance_rad: float


@dataclass(frozen=True, slots=True)
class NavigationWorld:
    costmap: NavigationCostmap
    footprint: MultiPolygonFootprint
    provenance: NavigationWorldProvenance
    logical_payloads: tuple[NavigationLogicalPayload, ...] = field(default=(), repr=False)
    logical_witnesses: tuple[_NavigationLogicalWitness, ...] = field(default=(), repr=False)


@dataclass(frozen=True, slots=True)
class _ResourceGeometryMetadata:
    minimum_xyz_m: _Point3
    maximum_xyz_m: _Point3
    radius_m: float


_ResourceResolutionKey = tuple[str, GeometryRepresentation, str]
_ResourceMetadata = Mapping[_ResourceResolutionKey, _ResourceGeometryMetadata]


@dataclass(frozen=True, slots=True)
class _CachedResourcePayload:
    """Verified wire payload and optional decoded immutable local geometry."""

    data: bytes
    schema: MeshResourceSchema
    axis_convention: GeometryAxisConvention
    mesh: _Mesh | None = None

    @property
    def retained_bytes(self) -> int:
        return self.byte_size + (0 if self.mesh is None else 256 * (len(self.mesh.vertices) + len(self.mesh.triangles)))

    @property
    def byte_size(self) -> int:
        return len(self.data)


@dataclass(frozen=True, slots=True)
class _ProcessedResource:
    geometry_id: str
    result: object
    provenance: NavigationResourceProvenance
    payload: _CachedResourcePayload | None = None


@dataclass(frozen=True, slots=True)
class _MapWindow:
    origin_x: float
    origin_y: float
    width: int
    height: int


@dataclass(frozen=True, slots=True)
class _VerticalEnvelope:
    """World-Z obstacle query interval derived from moving collision geometry."""

    lower_z_m: float
    upper_z_m: float

    def overlaps(self, minimum_z_m: float, maximum_z_m: float) -> bool:
        # Strict inequalities require positive-volume overlap.  A surface that
        # only touches either boundary is intentionally not a 2-D obstacle.
        return maximum_z_m > self.lower_z_m and minimum_z_m < self.upper_z_m

    @property
    def moving_min_z_m(self) -> float:
        return self.lower_z_m - _VERTICAL_CONTACT_EPSILON_M

    @property
    def moving_max_z_m(self) -> float:
        return self.upper_z_m - _VERTICAL_UPWARD_ALLOWANCE_M


@dataclass(slots=True)
class _RasterBudget:
    max_polygons: int = _MAX_RASTER_POLYGONS
    cell_tests: int = 0
    polygons: int = 0

    def reserve_polygon(self) -> None:
        if self.polygons >= self.max_polygons:
            raise _error(
                NavigationWorldErrorCode.COSTMAP_LIMIT,
                f"obstacle projection exceeds the raster limit ({self.max_polygons} polygons)",
            )
        self.polygons += 1

    def reserve(self, cell_tests: int) -> None:
        if cell_tests > _MAX_RASTER_CELL_TESTS - self.cell_tests:
            raise _error(
                NavigationWorldErrorCode.COSTMAP_LIMIT,
                "obstacle rasterization exceeds the fixed cell-work limit",
            )
        self.cell_tests += cell_tests


class _SparseRasterRows:
    """Per-object raster contribution; allocate only touched rows."""

    def __init__(self, width: int) -> None:
        self.width = width
        self.rows: dict[int, bytearray] = {}

    def __getitem__(self, row: int) -> bytearray:
        if row not in self.rows:
            self.rows[row] = bytearray(self.width)
        return self.rows[row]


class _ObstacleRasterCache:
    """Object-to-cell ownership with overlap counts and exact invalidation."""

    def __init__(self) -> None:
        self.window: _MapWindow | None = None
        self.scope: tuple[object, ...] = ()
        self.entries: dict[str, tuple[tuple[object, ...], array[int]]] = {}
        self.counts: array[int] = array("I")
        self.rows: list[bytearray] = []
        self.seen: set[str] = set()
        self.cell_count = 0
        self.height_breaks: dict[str, tuple[float, ...]] = {}
        self.height_count = 0
        self.hits = 0
        self.updates = 0

    def begin(self, window: _MapWindow, scope: tuple[object, ...]) -> None:
        if self.window != window or self.scope != scope:
            self.entries.clear()
            self.height_breaks.clear()
            self.height_count = 0
            self.counts = array("I", [0]) * (window.width * window.height)
            self.rows = [bytearray(window.width) for _ in range(window.height)]
            self.cell_count = 0
            self.window, self.scope = window, scope
        self.seen.clear()

    def _remove(self, name: str) -> None:
        _, cells = self.entries.pop(name)
        self.height_count -= len(self.height_breaks.pop(name, ()))
        assert self.window is not None
        self.cell_count -= len(cells)
        for cell in cells:
            self.counts[cell] -= 1
            if self.counts[cell] == 0:
                self.rows[cell // self.window.width][cell % self.window.width] = 0

    def rasterize(
        self, entry: GeometryCatalogEntry, pose: Pose, mesh: _Mesh | None,
        envelope: _VerticalEnvelope, window: _MapWindow, budget: _RasterBudget,
        cancellation: _WorkCancellation,
    ) -> bool:
        key = (entry, pose, envelope)
        name = entry.geometry_id
        self.seen.add(name)
        previous = self.entries.get(name)
        same_projection = previous is not None and previous[0][:2] == key[:2]
        heights = self.height_breaks.get(name, ()) if same_projection else ()
        old_envelope = None if previous is None else cast(_VerticalEnvelope, previous[0][2])
        unchanged_height_selection = bool(heights and old_envelope is not None and (
            bisect_right(heights, old_envelope.lower_z_m) == bisect_right(heights, envelope.lower_z_m)
            and bisect_left(heights, old_envelope.upper_z_m) == bisect_left(heights, envelope.upper_z_m)
        ))
        if previous is not None and (previous[0] == key or (same_projection and unchanged_height_selection)):
            self.hits += 1
            return bool(previous[1])
        if not heights:
            if mesh is not None:
                heights = tuple(sorted({point[2] for point in _mesh_world_vertices(entry, pose, mesh, cancellation)}))
            elif type(entry.inline) in (InlineBox, InlineSphere, InlineCapsule, InlineCylinder):
                heights = _primitive_world_z_bounds(
                    cast(InlineBox | InlineSphere | InlineCapsule | InlineCylinder, entry.inline),
                    pose, entry.scale_xyz,
                )
        layer = _SparseRasterRows(window.width)
        for polygon in _obstacle_polygons(
            entry, pose, mesh, obstacle_envelope=envelope, cancellation=cancellation,
        ):
            if _polygon_intersects_window(polygon, window):
                budget.reserve_polygon()
                _rasterize(layer, window, polygon, budget, cancellation)
        cells = array("I", (
            row * window.width + column
            for row, values in layer.rows.items()
            for column, value in enumerate(values) if value
        ))
        retained = self.cell_count - (len(previous[1]) if previous is not None else 0)
        if retained + len(cells) > _MAX_RASTER_CELL_TESTS:
            raise _error(NavigationWorldErrorCode.COSTMAP_LIMIT, "obstacle cell ownership exceeds cache budget")
        if previous is not None:
            self._remove(name)
        self.entries[name] = (key, cells)
        if self.height_count + len(heights) <= _MAX_RASTER_CELL_TESTS:
            self.height_breaks[name] = heights
            self.height_count += len(heights)
        self.cell_count += len(cells)
        for cell in cells:
            self.counts[cell] += 1
            self.rows[cell // window.width][cell % window.width] = 254
        self.updates += 1
        return bool(cells)

    def finish(self) -> list[bytearray]:
        for name in self.entries.keys() - self.seen:
            self._remove(name)
        return self.rows


def _error(
    code: NavigationWorldErrorCode,
    message: str,
    *,
    entry: GeometryCatalogEntry | None = None,
    entity_id: str | None = None,
) -> NavigationWorldError:
    return NavigationWorldError(
        code,
        message,
        geometry_id=None if entry is None else entry.geometry_id,
        entity_id=entity_id if entry is None else entry.entity_id,
    )


def _revalidation(
    disposition: NavigationWorldRevalidationDisposition,
    code: NavigationWorldRevalidationCode,
    message: str,
    *,
    entry: GeometryCatalogEntry | None = None,
    geometry_id: str | None = None,
    entity_id: str | None = None,
) -> NavigationWorldRevalidation:
    return NavigationWorldRevalidation(
        disposition,
        code,
        message,
        geometry_id=geometry_id if entry is None else entry.geometry_id,
        entity_id=entity_id if entry is None else entry.entity_id,
    )


def _finite(value: object, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise _error(NavigationWorldErrorCode.INVALID_INPUT, f"{label} must be a finite number")
    converted = float(value)
    if not math.isfinite(converted):
        raise _error(NavigationWorldErrorCode.INVALID_INPUT, f"{label} must be a finite number")
    return converted


async def _run_cpu(work: Callable[[_WorkCancellation], _T]) -> _T:
    """Run bounded synchronous work without starving Mission's event loop.

    Shielding keeps the worker reachable during coroutine cancellation.  The
    worker observes the cancellation token at resource/chunk/mesh/raster
    boundaries, closes any owned lease, and is drained before cancellation is
    propagated to the caller.
    """

    cancellation = _WorkCancellation(Event())
    worker = asyncio.create_task(
        run_one_shot_thread("fastsim-navigation-world", work, cancellation),
        name="fastsim-navigation-world:cpu",
    )
    try:
        return await asyncio.shield(worker)
    except asyncio.CancelledError as cancelled:
        cancellation.event.set()
        repeated_cancellations = 0
        while True:
            try:
                await asyncio.shield(worker)
            except asyncio.CancelledError as repeated:
                if worker.cancelled():
                    cancelled.add_note("navigation worker wrapper was cancelled before its thread drained")
                    break
                repeated_cancellations += 1
                cancelled.add_note(
                    f"additional cancellation received while draining navigation worker: {type(repeated).__name__}"
                )
                continue
            except _WorkerCancelled:
                break
            except BaseException as cleanup_error:
                cancelled.add_note(f"additional navigation worker drain failure: {type(cleanup_error).__name__}")
                break
            else:
                break
        if repeated_cancellations:
            cancelled.add_note(
                f"navigation worker drained after {repeated_cancellations} additional cancellation request(s)"
            )
        raise cancelled


def _report_progress(
    callback: _ProgressCallback | None,
    phase: str,
    processed: int,
    total: int,
) -> None:
    if callback is not None:
        callback(phase, processed, total)


def _quaternion_rotate(quaternion: tuple[float, float, float, float], point: _Point3) -> _Point3:
    x, y, z, w = quaternion
    px, py, pz = point
    tx = 2.0 * (y * pz - z * py)
    ty = 2.0 * (z * px - x * pz)
    tz = 2.0 * (x * py - y * px)
    return (
        px + w * tx + (y * tz - z * ty),
        py + w * ty + (z * tx - x * tz),
        pz + w * tz + (x * ty - y * tx),
    )


def _quaternion_multiply(
    left: tuple[float, float, float, float],
    right: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return (
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    )


def _transform_point(pose: Pose, point: _Point3) -> _Point3:
    rotated = _quaternion_rotate(pose.quat_xyzw, point)
    return cast(_Point3, tuple(rotated[index] + pose.xyz_m[index] for index in range(3)))


def _compose_pose(
    parent: Pose,
    xyz_m: tuple[float, float, float],
    quat_xyzw: tuple[float, float, float, float],
) -> Pose:
    translated = _transform_point(parent, xyz_m)
    return Pose(parent.frame_id, translated, _quaternion_multiply(parent.quat_xyzw, quat_xyzw))


def _effective_geometry_projection(
    planning: PlanningCaptureView,
    entries: tuple[GeometryCatalogEntry, ...],
    captured_world_poses: dict[str, Pose],
    entity_scales: NavigationEntityScales,
) -> tuple[tuple[GeometryCatalogEntry, ...], dict[str, Pose]]:
    """Preserve the validated provider projection as effective physical geometry.

    The public planning catalog already contains effective collider scale and
    local poses, and its captured transforms already contain effective world
    poses.  ``entity_scales`` remains in this internal signature for caller
    compatibility, but a locked Scenario scale must not be guessed and applied
    a second time by Mission.
    """

    del planning, entity_scales
    return entries, captured_world_poses


def _compound_part_pose(entry: GeometryCatalogEntry, pose: Pose, part: InlineCompoundPart) -> Pose:
    local_pose = part.local_pose
    return _compose_pose(
        pose,
        cast(
            _Point3,
            tuple(local_pose.xyz_m[index] * entry.scale_xyz[index] for index in range(3)),
        ),
        local_pose.quat_xyzw,
    )


def _pose_relative_to_world_se2(pose: Pose, base: WorldSE2) -> Pose:
    """Express one world pose in an authored planar-base coordinate system."""

    delta_x = pose.xyz_m[0] - base.x_m
    delta_y = pose.xyz_m[1] - base.y_m
    cosine = math.cos(base.yaw_rad)
    sine = math.sin(base.yaw_rad)
    base_inverse = (0.0, 0.0, -math.sin(base.yaw_rad * 0.5), math.cos(base.yaw_rad * 0.5))
    return Pose(
        pose.frame_id,
        (
            cosine * delta_x + sine * delta_y,
            -sine * delta_x + cosine * delta_y,
            pose.xyz_m[2],
        ),
        _quaternion_multiply(base_inverse, pose.quat_xyzw),
    )


def _circle(center: _Point2, radius: float) -> _Polygon:
    if not math.isfinite(radius) or radius <= 0.0:
        raise _error(NavigationWorldErrorCode.UNSUPPORTED_GEOMETRY, "projected circle radius is invalid")
    conservative = radius / math.cos(math.pi / _ROUND_SHAPE_SIDES)
    return tuple(
        (
            center[0] + conservative * math.cos(2.0 * math.pi * index / _ROUND_SHAPE_SIDES),
            center[1] + conservative * math.sin(2.0 * math.pi * index / _ROUND_SHAPE_SIDES),
        )
        for index in range(_ROUND_SHAPE_SIDES)
    )


def _cross(origin: _Point2, left: _Point2, right: _Point2) -> float:
    return (left[0] - origin[0]) * (right[1] - origin[1]) - (left[1] - origin[1]) * (right[0] - origin[0])


def _convex_hull(points: tuple[_Point2, ...]) -> _Polygon:
    ordered = tuple(sorted(set(points)))
    if len(ordered) < 3:
        return ()
    lower: list[_Point2] = []
    for point in ordered:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], point) <= 0.0:
            lower.pop()
        lower.append(point)
    upper: list[_Point2] = []
    for point in reversed(ordered):
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], point) <= 0.0:
            upper.pop()
        upper.append(point)
    return tuple(lower[:-1] + upper[:-1])


def _inflate_polygon_linf(polygon: _Polygon, margin_m: float) -> _Polygon:
    """Return the exact convex Minkowski sum with an axis-aligned square."""

    if not polygon:
        return ()
    offsets = (
        (-margin_m, -margin_m),
        (-margin_m, margin_m),
        (margin_m, -margin_m),
        (margin_m, margin_m),
    )
    return _convex_hull(tuple((point[0] + offset[0], point[1] + offset[1]) for point in polygon for offset in offsets))


def _nondegenerate_hull(points: tuple[_Point2, ...]) -> _Polygon:
    hull = _convex_hull(points)
    if hull:
        return hull
    if not points:
        return ()
    minimum_x = min(point[0] for point in points) - _RESOLUTION_M * 0.5
    maximum_x = max(point[0] for point in points) + _RESOLUTION_M * 0.5
    minimum_y = min(point[1] for point in points) - _RESOLUTION_M * 0.5
    maximum_y = max(point[1] for point in points) + _RESOLUTION_M * 0.5
    return (
        (minimum_x, minimum_y),
        (maximum_x, minimum_y),
        (maximum_x, maximum_y),
        (minimum_x, maximum_y),
    )


def _box_points(box: InlineBox, pose: Pose, scale: tuple[float, float, float]) -> tuple[_Point3, ...]:
    half = tuple(box.size_xyz_m[index] * scale[index] * 0.5 for index in range(3))
    return tuple(
        _transform_point(pose, (x, y, z))
        for x in (-half[0], half[0])
        for y in (-half[1], half[1])
        for z in (-half[2], half[2])
    )


def _axial_radius(
    shape: InlineCapsule | InlineCylinder,
    scale: tuple[float, float, float],
) -> float:
    axis_index = {GeometryAxis.X: 0, GeometryAxis.Y: 1, GeometryAxis.Z: 2}[shape.axis]
    radial_scale = max(scale[index] for index in range(3) if index != axis_index)
    radial = shape.radius_m * radial_scale
    axial = shape.axial_length_m * scale[axis_index] * 0.5
    if type(shape) is InlineCapsule:
        return axial + shape.radius_m * max(scale)
    return math.hypot(radial, axial)


def _primitive_local_radius(
    primitive: InlineBox | InlineSphere | InlineCapsule | InlineCylinder,
    scale: tuple[float, float, float],
) -> float:
    """Return a strict radius bound about one primitive's local origin."""

    if type(primitive) is InlineBox:
        half_extents = tuple(primitive.size_xyz_m[index] * scale[index] * 0.5 for index in range(3))
        return math.sqrt(sum(component * component for component in half_extents))
    if type(primitive) is InlineSphere:
        return primitive.radius_m * max(scale)
    return _axial_radius(cast(InlineCapsule | InlineCylinder, primitive), scale)


def _primitive_world_z_bounds(
    primitive: InlineBox | InlineSphere | InlineCapsule | InlineCylinder,
    pose: Pose,
    scale: tuple[float, float, float],
) -> tuple[float, float]:
    """Return exact world-Z support bounds for an affine-scaled primitive."""

    world_z_coefficients = tuple(
        _quaternion_rotate(
            pose.quat_xyzw,
            cast(_Point3, tuple(1.0 if axis == basis else 0.0 for axis in range(3))),
        )[2]
        for basis in range(3)
    )
    if type(primitive) is InlineBox:
        extent = sum(
            primitive.size_xyz_m[index] * scale[index] * 0.5 * abs(world_z_coefficients[index]) for index in range(3)
        )
    elif type(primitive) is InlineSphere:
        extent = primitive.radius_m * math.sqrt(
            sum((scale[index] * world_z_coefficients[index]) ** 2 for index in range(3))
        )
    else:
        axial = cast(InlineCapsule | InlineCylinder, primitive)
        axis_index = {GeometryAxis.X: 0, GeometryAxis.Y: 1, GeometryAxis.Z: 2}[axial.axis]
        radial_term = axial.radius_m * math.sqrt(
            sum(
                (scale[index] * world_z_coefficients[index]) ** 2
                for index in range(3)
                if type(axial) is InlineCapsule or index != axis_index
            )
        )
        extent = axial.axial_length_m * scale[axis_index] * 0.5 * abs(world_z_coefficients[axis_index]) + radial_term
    return pose.xyz_m[2] - extent, pose.xyz_m[2] + extent


def _resource_world_aabb(
    entry: GeometryCatalogEntry,
    pose: Pose,
    resource_metadata: _ResourceMetadata,
) -> tuple[float, float, float, float, float, float]:
    key = entry.resolution_key
    metadata = None if key is None else resource_metadata.get(key)
    if metadata is None:
        raise _error(
            NavigationWorldErrorCode.CAPTURE_INCOMPLETE,
            "resource-backed geometry has no capture-verified local bounds",
            entry=entry,
        )
    scaled_minimum = cast(
        _Point3,
        tuple(metadata.minimum_xyz_m[index] * entry.scale_xyz[index] for index in range(3)),
    )
    scaled_maximum = cast(
        _Point3,
        tuple(metadata.maximum_xyz_m[index] * entry.scale_xyz[index] for index in range(3)),
    )
    world_corners = tuple(
        _transform_point(pose, (x, y, z))
        for x in (scaled_minimum[0], scaled_maximum[0])
        for y in (scaled_minimum[1], scaled_maximum[1])
        for z in (scaled_minimum[2], scaled_maximum[2])
    )
    return (
        min(point[0] for point in world_corners),
        min(point[1] for point in world_corners),
        min(point[2] for point in world_corners),
        max(point[0] for point in world_corners),
        max(point[1] for point in world_corners),
        max(point[2] for point in world_corners),
    )


def _entry_world_z_bounds(
    entry: GeometryCatalogEntry,
    pose: Pose,
    resource_metadata: _ResourceMetadata,
) -> tuple[float, float]:
    if entry.resource_id is not None:
        bounds = _resource_world_aabb(entry, pose, resource_metadata)
        return bounds[2], bounds[5]
    inline = entry.inline
    if type(inline) is InlineHalfspace:
        normal = _quaternion_rotate(pose.quat_xyzw, (0.0, 0.0, 1.0))
        if abs(normal[0]) <= 1.0e-6 and abs(normal[1]) <= 1.0e-6:
            if normal[2] >= 1.0 - 1.0e-6:
                return -math.inf, pose.xyz_m[2]
            if normal[2] <= -1.0 + 1.0e-6:
                return pose.xyz_m[2], math.inf
        # A tilted or vertical infinite halfspace spans every world-Z value.
        return -math.inf, math.inf
    if type(inline) in (InlineBox, InlineSphere, InlineCapsule, InlineCylinder):
        return _primitive_world_z_bounds(
            cast(InlineBox | InlineSphere | InlineCapsule | InlineCylinder, inline),
            pose,
            entry.scale_xyz,
        )
    if type(inline) is InlineCompound:
        part_bounds = tuple(
            _primitive_world_z_bounds(
                part.primitive,
                _compound_part_pose(entry, pose, part),
                cast(
                    tuple[float, float, float],
                    tuple(entry.scale_xyz[index] * part.scale_xyz[index] for index in range(3)),
                ),
            )
            for part in inline.parts
        )
        return (
            min(bounds[0] for bounds in part_bounds),
            max(bounds[1] for bounds in part_bounds),
        )
    raise _error(
        NavigationWorldErrorCode.UNSUPPORTED_GEOMETRY,
        "geometry representation has no bounded navigation height",
        entry=entry,
    )


def _moving_vertical_envelope(
    entries: tuple[GeometryCatalogEntry, ...],
    world_poses: dict[str, Pose],
    resource_metadata: _ResourceMetadata,
) -> _VerticalEnvelope:
    bounds = tuple(_entry_world_z_bounds(entry, world_poses[entry.geometry_id], resource_metadata) for entry in entries)
    minimum_z_m = min(item[0] for item in bounds)
    maximum_z_m = max(item[1] for item in bounds)
    if not math.isfinite(minimum_z_m) or not math.isfinite(maximum_z_m) or minimum_z_m > maximum_z_m:
        raise _error(
            NavigationWorldErrorCode.FOOTPRINT_INVALID,
            "target robot and attached payload require a finite world-Z collision envelope",
        )
    lower_z_m = minimum_z_m + _VERTICAL_CONTACT_EPSILON_M
    upper_z_m = maximum_z_m + _VERTICAL_UPWARD_ALLOWANCE_M
    if not lower_z_m < upper_z_m:
        raise _error(
            NavigationWorldErrorCode.FOOTPRINT_INVALID,
            "target robot and attached payload produce an empty world-Z collision envelope",
        )
    return _VerticalEnvelope(lower_z_m, upper_z_m)


def _entry_local_radius(
    entry: GeometryCatalogEntry,
    resource_metadata: _ResourceMetadata,
) -> float | None:
    """Bound every collider point from the captured transform origin.

    Resource geometry is bounded solely by Mission's digest-keyed metadata,
    computed from canonical bytes resolved through the planning capture.  No
    payload is resolved during revalidation.  Infinite or otherwise
    unprovable geometry intentionally returns ``None`` so reuse fails closed.
    """

    if entry.resource_id is not None:
        key = entry.resolution_key
        metadata = None if key is None else resource_metadata.get(key)
        if metadata is None:
            return None
        if entry.scale_xyz == (1.0, 1.0, 1.0):
            return metadata.radius_m
        maximum_absolute = tuple(
            max(
                abs(metadata.minimum_xyz_m[index] * entry.scale_xyz[index]),
                abs(metadata.maximum_xyz_m[index] * entry.scale_xyz[index]),
            )
            for index in range(3)
        )
        return math.sqrt(sum(component * component for component in maximum_absolute))
    inline = entry.inline
    if type(inline) in (InlineBox, InlineSphere, InlineCapsule, InlineCylinder):
        return _primitive_local_radius(
            cast(InlineBox | InlineSphere | InlineCapsule | InlineCylinder, inline),
            entry.scale_xyz,
        )
    if type(inline) is InlineCompound:
        return max(
            math.sqrt(sum((part.local_pose.xyz_m[index] * entry.scale_xyz[index]) ** 2 for index in range(3)))
            + _primitive_local_radius(
                part.primitive,
                cast(
                    tuple[float, float, float],
                    tuple(entry.scale_xyz[index] * part.scale_xyz[index] for index in range(3)),
                ),
            )
            for part in inline.parts
        )
    return None


def _pose_point_displacement_bound(
    entry: GeometryCatalogEntry,
    old_pose: Pose,
    new_pose: Pose,
    resource_metadata: _ResourceMetadata,
) -> float | None:
    """Bound motion of any collider point under two rigid transforms.

    For local radius ``r``, the rigid-motion bound is
    ``translation + 2*r*sin(angle/2)``.  The relative quaternion vector norm
    evaluates ``sin(angle/2)`` accurately for the tiny articulation motions
    seen while a robot is held.  ``nextafter`` keeps the floating result
    conservative at the fixed margin boundary.
    """

    radius = _entry_local_radius(entry, resource_metadata)
    if radius is None:
        return None
    old_x, old_y, old_z, old_w = old_pose.quat_xyzw
    relative = _quaternion_multiply(
        (-old_x, -old_y, -old_z, old_w),
        new_pose.quat_xyzw,
    )
    sin_half_angle = min(1.0, math.sqrt(sum(component * component for component in relative[:3])))
    bound = math.dist(old_pose.xyz_m, new_pose.xyz_m) + 2.0 * radius * sin_half_angle
    return math.nextafter(bound, math.inf)


def _primitive_projection(
    primitive: InlineBox | InlineSphere | InlineCapsule | InlineCylinder,
    pose: Pose,
    scale: tuple[float, float, float],
) -> _Polygon:
    if type(primitive) is InlineBox:
        points = _box_points(primitive, pose, scale)
        return _nondegenerate_hull(tuple((point[0], point[1]) for point in points))
    radius = (
        primitive.radius_m * max(scale)
        if type(primitive) is InlineSphere
        else _axial_radius(cast(InlineCapsule | InlineCylinder, primitive), scale)
    )
    return _circle((pose.xyz_m[0], pose.xyz_m[1]), radius)


def _mesh_world_vertices(
    entry: GeometryCatalogEntry,
    pose: Pose,
    mesh: _Mesh,
    cancellation: _WorkCancellation | None = None,
) -> tuple[_Point3, ...]:
    vertices: list[_Point3] = []
    scale_x, scale_y, scale_z = entry.scale_xyz
    x, y, z, w = pose.quat_xyzw
    offset_x, offset_y, offset_z = pose.xyz_m
    for index, vertex in enumerate(mesh.vertices):
        if cancellation is not None and index % 4_096 == 0:
            cancellation.check()
        # Preserve _quaternion_rotate/_transform_point's operation order,
        # including floating-point rounding, without per-vertex generators.
        px, py, pz = vertex[0] * scale_x, vertex[1] * scale_y, vertex[2] * scale_z
        tx = 2.0 * (y * pz - z * py)
        ty = 2.0 * (z * px - x * pz)
        tz = 2.0 * (x * py - y * px)
        vertices.append((
            px + w * tx + (y * tz - z * ty) + offset_x,
            py + w * ty + (z * tx - x * tz) + offset_y,
            pz + w * tz + (x * ty - y * tx) + offset_z,
        ))
    return tuple(vertices)


def _entry_projection(
    entry: GeometryCatalogEntry,
    pose: Pose,
    mesh: _Mesh | None,
    *,
    footprint: bool,
    obstacle_envelope: _VerticalEnvelope | None = None,
    cancellation: _WorkCancellation | None = None,
) -> tuple[_Polygon, ...]:
    if cancellation is not None:
        cancellation.check()
    if not footprint and obstacle_envelope is None:
        raise _error(
            NavigationWorldErrorCode.CAPTURE_INCOMPLETE,
            "obstacle projection requires a moving collision-height envelope",
            entry=entry,
        )
    filter_envelope = cast(_VerticalEnvelope, obstacle_envelope)
    inline = entry.inline
    if type(inline) is InlineHalfspace:
        if footprint:
            raise _error(
                NavigationWorldErrorCode.UNSUPPORTED_GEOMETRY,
                "moving navigation collision geometry cannot be an infinite halfspace",
                entry=entry,
            )
        minimum_z_m, maximum_z_m = _entry_world_z_bounds(entry, pose, {})
        if not filter_envelope.overlaps(minimum_z_m, maximum_z_m):
            return ()
        raise _error(
            NavigationWorldErrorCode.UNSUPPORTED_GEOMETRY,
            "an infinite halfspace intersects the moving collision-height envelope",
            entry=entry,
        )
    if type(inline) in (InlineBox, InlineSphere, InlineCapsule, InlineCylinder):
        primitive = cast(InlineBox | InlineSphere | InlineCapsule | InlineCylinder, inline)
        if not footprint and not filter_envelope.overlaps(*_primitive_world_z_bounds(primitive, pose, entry.scale_xyz)):
            return ()
        return (_primitive_projection(primitive, pose, entry.scale_xyz),)
    if type(inline) is InlineCompound:
        polygons: list[_Polygon] = []
        for part in inline.parts:
            part_pose = _compound_part_pose(entry, pose, part)
            scale = cast(
                tuple[float, float, float],
                tuple(entry.scale_xyz[index] * part.scale_xyz[index] for index in range(3)),
            )
            if not footprint and not filter_envelope.overlaps(
                *_primitive_world_z_bounds(part.primitive, part_pose, scale)
            ):
                continue
            polygons.append(_primitive_projection(part.primitive, part_pose, scale))
        return tuple(polygons)
    if inline is not None or mesh is None:
        raise _error(
            NavigationWorldErrorCode.UNSUPPORTED_GEOMETRY,
            "geometry representation cannot be projected into the navigation world",
            entry=entry,
        )
    world_vertices = _mesh_world_vertices(entry, pose, mesh, cancellation)
    if footprint:
        polygon = _nondegenerate_hull(tuple((point[0], point[1]) for point in world_vertices))
        return () if not polygon else (polygon,)
    polygons = []
    for index, triangle in enumerate(mesh.triangles):
        if cancellation is not None and index % 4_096 == 0:
            cancellation.check()
        points = tuple(world_vertices[index] for index in triangle)
        if not filter_envelope.overlaps(
            min(point[2] for point in points),
            max(point[2] for point in points),
        ):
            continue
        polygons.append(tuple((point[0], point[1]) for point in points))
    return tuple(polygons)


def _obstacle_polygons(
    entry: GeometryCatalogEntry,
    pose: Pose,
    mesh: _Mesh | None,
    *,
    obstacle_envelope: _VerticalEnvelope,
    cancellation: _WorkCancellation | None = None,
) -> Iterator[_Polygon]:
    if cancellation is not None:
        cancellation.check()
    if entry.resource_id is None:
        yield from _entry_projection(
            entry,
            pose,
            None,
            footprint=False,
            obstacle_envelope=obstacle_envelope,
            cancellation=cancellation,
        )
        return
    if entry.inline is not None or mesh is None:
        raise _error(
            NavigationWorldErrorCode.UNSUPPORTED_GEOMETRY,
            "geometry representation cannot be projected into the navigation world",
            entry=entry,
        )
    world_vertices = _mesh_world_vertices(entry, pose, mesh, cancellation)
    for index, triangle in enumerate(mesh.triangles):
        if cancellation is not None and index % 4_096 == 0:
            cancellation.check()
        first, second, third = (world_vertices[triangle[0]], world_vertices[triangle[1]],
                                world_vertices[triangle[2]])
        if not obstacle_envelope.overlaps(
            min(first[2], second[2], third[2]),
            max(first[2], second[2], third[2]),
        ):
            continue
        yield ((first[0], first[1]), (second[0], second[1]), (third[0], third[1]))


def _world_to_robot(point: _Point2, base: WorldSE2) -> _Point2:
    dx = point[0] - base.x_m
    dy = point[1] - base.y_m
    cosine = math.cos(base.yaw_rad)
    sine = math.sin(base.yaw_rad)
    return cosine * dx + sine * dy, -sine * dx + cosine * dy


def _map_window(start: WorldSE2, goal: WorldSE2, footprint: tuple[_Polygon, ...],
                goals: tuple[WorldSE2, ...] = ()) -> _MapWindow:
    footprint_radius = max(math.hypot(point[0], point[1]) for polygon in footprint for point in polygon)
    margin = _WINDOW_MARGIN_M + footprint_radius
    poses = (start, *(goals or (goal,)))
    minimum_x = math.floor((min(pose.x_m for pose in poses) - margin) / _RESOLUTION_M) * _RESOLUTION_M
    minimum_y = math.floor((min(pose.y_m for pose in poses) - margin) / _RESOLUTION_M) * _RESOLUTION_M
    maximum_x = math.ceil((max(pose.x_m for pose in poses) + margin) / _RESOLUTION_M) * _RESOLUTION_M
    maximum_y = math.ceil((max(pose.y_m for pose in poses) + margin) / _RESOLUTION_M) * _RESOLUTION_M
    width = max(2, round((maximum_x - minimum_x) / _RESOLUTION_M))
    height = max(2, round((maximum_y - minimum_y) / _RESOLUTION_M))
    if width > _MAX_MAP_DIMENSION_CELLS or height > _MAX_MAP_DIMENSION_CELLS or width * height > _MAX_MAP_CELLS:
        raise _error(
            NavigationWorldErrorCode.COSTMAP_LIMIT,
            "start/goal navigation window exceeds the fixed bounded costmap limit",
        )
    return _MapWindow(minimum_x, minimum_y, width, height)


def _window_xy_bounds(window: _MapWindow) -> tuple[float, float, float, float]:
    return (
        window.origin_x,
        window.origin_y,
        window.origin_x + window.width * _RESOLUTION_M,
        window.origin_y + window.height * _RESOLUTION_M,
    )


def _polygon_intersects_window(polygon: _Polygon, window: _MapWindow) -> bool:
    if not polygon:
        return False
    window_minimum_x, window_minimum_y, window_maximum_x, window_maximum_y = _window_xy_bounds(window)
    return not (
        max(point[0] for point in polygon) < window_minimum_x
        or min(point[0] for point in polygon) > window_maximum_x
        or max(point[1] for point in polygon) < window_minimum_y
        or min(point[1] for point in polygon) > window_maximum_y
    )


def _resource_world_bounds(
    entry: GeometryCatalogEntry,
    pose: Pose,
    obstacle_envelope: _VerticalEnvelope,
    resource_metadata: _ResourceMetadata,
) -> tuple[float, float, float, float] | None:
    bounds = _resource_world_aabb(entry, pose, resource_metadata)
    if not obstacle_envelope.overlaps(bounds[2], bounds[5]):
        return None
    return bounds[0], bounds[1], bounds[3], bounds[4]


def _resource_bounds_intersect_window(
    entry: GeometryCatalogEntry,
    pose: Pose,
    window: _MapWindow,
    obstacle_envelope: _VerticalEnvelope,
    resource_metadata: _ResourceMetadata,
) -> bool:
    bounds = _resource_world_bounds(entry, pose, obstacle_envelope, resource_metadata)
    if bounds is None:
        return False
    window_minimum_x, window_minimum_y, window_maximum_x, window_maximum_y = _window_xy_bounds(window)
    return not (
        bounds[2] < window_minimum_x
        or bounds[0] > window_maximum_x
        or bounds[3] < window_minimum_y
        or bounds[1] > window_maximum_y
    )


def _entry_may_affect_window(
    entry: GeometryCatalogEntry,
    pose: Pose,
    window: _MapWindow,
    obstacle_envelope: _VerticalEnvelope,
    resource_metadata: _ResourceMetadata,
) -> bool:
    if entry.resource_id is not None:
        return _resource_bounds_intersect_window(entry, pose, window, obstacle_envelope, resource_metadata)
    return any(
        _polygon_intersects_window(polygon, window)
        for polygon in _obstacle_polygons(
            entry,
            pose,
            None,
            obstacle_envelope=obstacle_envelope,
        )
    )


def _entry_world_xy_bounds(
    entry: GeometryCatalogEntry,
    pose: Pose,
    obstacle_envelope: _VerticalEnvelope,
    resource_metadata: _ResourceMetadata,
) -> tuple[float, float, float, float] | None:
    if entry.resource_id is not None:
        return _resource_world_bounds(entry, pose, obstacle_envelope, resource_metadata)
    polygons = tuple(
        _obstacle_polygons(
            entry,
            pose,
            None,
            obstacle_envelope=obstacle_envelope,
        )
    )
    if not polygons:
        return None
    return (
        min(point[0] for polygon in polygons for point in polygon),
        min(point[1] for polygon in polygons for point in polygon),
        max(point[0] for polygon in polygons for point in polygon),
        max(point[1] for polygon in polygons for point in polygon),
    )


def _bounds_intersect(
    left: tuple[float, float, float, float],
    right: tuple[float, float, float, float],
) -> bool:
    return not (left[2] < right[0] or left[0] > right[2] or left[3] < right[1] or left[1] > right[3])


def _path_corridor_bounds(
    path: NavigationPath,
    footprint: MultiPolygonFootprint,
    resolution_m: float,
) -> tuple[tuple[float, float, float, float], ...]:
    footprint_radius = max(math.hypot(point[0], point[1]) for polygon in footprint.polygons for point in polygon)
    # A full cell diagonal additionally covers every continuous geometry point
    # represented by a lethal grid cell at the native checker's resolution.
    radius = footprint_radius + math.sqrt(2.0) * resolution_m
    poses = path.poses
    segments = tuple(pairwise(poses))
    if not segments:
        segments = ((poses[0], poses[0]),)
    return tuple(
        (
            min(start.x, end.x) - radius,
            min(start.y, end.y) - radius,
            max(start.x, end.x) + radius,
            max(start.y, end.y) + radius,
        )
        for start, end in segments
    )


@dataclass(frozen=True, slots=True)
class _CorridorBoundsNode:
    bounds: tuple[float, float, float, float]
    children: tuple[_CorridorBoundsNode, ...] = ()


def _corridor_bounds_tree(
    corridors: tuple[tuple[float, float, float, float], ...],
    cancellation: _WorkCancellation,
) -> _CorridorBoundsNode:
    cancellation.check()
    bounds = (
        min(item[0] for item in corridors),
        min(item[1] for item in corridors),
        max(item[2] for item in corridors),
        max(item[3] for item in corridors),
    )
    if len(corridors) == 1:
        return _CorridorBoundsNode(bounds)
    axis = 0 if bounds[2] - bounds[0] >= bounds[3] - bounds[1] else 1
    ordered = tuple(sorted(corridors, key=lambda item: item[axis] + item[axis + 2]))
    middle = len(ordered) // 2
    return _CorridorBoundsNode(
        bounds,
        (
            _corridor_bounds_tree(ordered[:middle], cancellation),
            _corridor_bounds_tree(ordered[middle:], cancellation),
        ),
    )


def _changed_obstacles_near_path(
    entries: tuple[GeometryCatalogEntry, ...],
    planned_poses: dict[str, Pose],
    fresh_poses: dict[str, Pose],
    corridor_bounds: tuple[tuple[float, float, float, float], ...],
    planned_envelope: _VerticalEnvelope,
    fresh_envelope: _VerticalEnvelope,
    resource_metadata: _ResourceMetadata,
    cancellation: _WorkCancellation,
) -> tuple[GeometryCatalogEntry, ...]:
    selected: list[GeometryCatalogEntry] = []
    pair_tests = 0
    # Each node encloses every original segment AABB below it. Disjointness
    # therefore proves that none of those segments can intersect the obstacle;
    # height changes and real pose changes still use their exact fresh bounds.
    # The existing path-pose ceiling bounds construction, and every query-node
    # test (including internal nodes) consumes the unchanged pair-work budget.
    corridor_tree: _CorridorBoundsNode | None = None
    for entry in entries:
        cancellation.check()
        planned_pose = planned_poses[entry.geometry_id]
        fresh_pose = fresh_poses[entry.geometry_id]
        if planned_pose == fresh_pose and planned_envelope == fresh_envelope:
            continue
        fresh_bounds = _entry_world_xy_bounds(
            entry,
            fresh_pose,
            fresh_envelope,
            resource_metadata,
        )
        if fresh_bounds is None or not corridor_bounds:
            continue
        if corridor_tree is None:
            corridor_tree = _corridor_bounds_tree(corridor_bounds, cancellation)
        pending = [corridor_tree]
        while pending:
            cancellation.check()
            node = pending.pop()
            pair_tests += 1
            if pair_tests > _MAX_PATH_CORRIDOR_TESTS:
                raise _error(
                    NavigationWorldErrorCode.COSTMAP_LIMIT,
                    "fresh obstacle path-corridor checks exceed the fixed work limit",
                )
            if not _bounds_intersect(fresh_bounds, node.bounds):
                continue
            if not node.children:
                selected.append(entry)
                break
            pending.extend(node.children)
    if len(selected) > _MAX_RELEVANT_GEOMETRIES:
        raise _error(
            NavigationWorldErrorCode.COSTMAP_LIMIT,
            "fresh obstacle path-corridor candidates exceed the fixed geometry limit",
        )
    if sum(entry.resource_id is not None for entry in selected) > _MAX_RESOURCE_COUNT:
        raise _error(
            NavigationWorldErrorCode.COSTMAP_LIMIT,
            "fresh obstacle path-corridor resources exceed the fixed resource limit",
        )
    return tuple(selected)


def _window_from_world(world: NavigationWorld) -> _MapWindow:
    costmap = world.costmap
    height = len(costmap.cells)
    width = 0 if height == 0 else len(costmap.cells[0])
    if (
        costmap.resolution != _RESOLUTION_M
        or height == 0
        or width == 0
        or any(len(row) != width for row in costmap.cells)
        or costmap.frame_id.value != world.provenance.world_frame_id
        or costmap.revision != world.provenance.context_revision
        or world.footprint.revision != world.provenance.context_revision
    ):
        raise _error(
            NavigationWorldErrorCode.CAPTURE_MISMATCH,
            "navigation world no longer matches its planning provenance",
        )
    return _MapWindow(costmap.origin_x, costmap.origin_y, width, height)


def _relevant_attachments(
    planning: PlanningCaptureView,
    moving_entity_ids: frozenset[str],
) -> tuple[object, ...]:
    transforms = planning.geometry_transforms
    assert transforms is not None
    return tuple(
        attachment
        for attachment in transforms.attachments
        if attachment.parent_entity_id in moving_entity_ids or attachment.child_entity_id in moving_entity_ids
    )


def _attachment_metadata_equivalent(
    planned: tuple[object, ...],
    fresh: tuple[object, ...],
) -> bool:
    if len(planned) != len(fresh):
        return False
    identity_fields = (
        "attachment_id",
        "parent_entity_id",
        "child_entity_id",
        "parent_frame_id",
        "child_frame_id",
        "geometry_ids",
        "parent_link_id",
        "child_link_id",
    )
    for planned_record, fresh_record in zip(planned, fresh, strict=True):
        if any(
            getattr(planned_record, field_name, None)
            != getattr(fresh_record, field_name, None)
            for field_name in identity_fields
        ):
            return False
        planned_pose = getattr(planned_record, "parent_T_child", None)
        fresh_pose = getattr(fresh_record, "parent_T_child", None)
        if planned_pose is None and fresh_pose is None:
            continue
        if type(planned_pose) is not Pose or type(fresh_pose) is not Pose:
            return False
        if planned_pose.frame_id != fresh_pose.frame_id:
            return False
        if math.dist(planned_pose.xyz_m, fresh_pose.xyz_m) > _ATTACHMENT_TRANSLATION_TOLERANCE_M:
            return False
        quaternion_dot = abs(
            sum(
                planned_value * fresh_value
                for planned_value, fresh_value in zip(
                    planned_pose.quat_xyzw,
                    fresh_pose.quat_xyzw,
                    strict=True,
                )
            )
        )
        rotation_delta = 2.0 * math.acos(min(1.0, quaternion_dot))
        if rotation_delta > _ATTACHMENT_ROTATION_TOLERANCE_RAD:
            return False
    return True


def _point_in_rectangle(point: _Point2, bounds: tuple[float, float, float, float]) -> bool:
    return bounds[0] <= point[0] <= bounds[2] and bounds[1] <= point[1] <= bounds[3]


def _orientation(left: _Point2, right: _Point2, point: _Point2) -> float:
    return (right[0] - left[0]) * (point[1] - left[1]) - (right[1] - left[1]) * (point[0] - left[0])


def _on_segment(left: _Point2, right: _Point2, point: _Point2) -> bool:
    return (
        min(left[0], right[0]) - 1.0e-12 <= point[0] <= max(left[0], right[0]) + 1.0e-12
        and min(left[1], right[1]) - 1.0e-12 <= point[1] <= max(left[1], right[1]) + 1.0e-12
    )


def _segments_intersect(a: _Point2, b: _Point2, c: _Point2, d: _Point2) -> bool:
    orientations = (_orientation(a, b, c), _orientation(a, b, d), _orientation(c, d, a), _orientation(c, d, b))
    if orientations[0] * orientations[1] < 0.0 and orientations[2] * orientations[3] < 0.0:
        return True
    return any(
        abs(value) <= 1.0e-12 and _on_segment(left, right, point)
        for value, left, right, point in (
            (orientations[0], a, b, c),
            (orientations[1], a, b, d),
            (orientations[2], c, d, a),
            (orientations[3], c, d, b),
        )
    )


def _point_in_polygon(point: _Point2, polygon: _Polygon) -> bool:
    if len(polygon) < 3:
        return False
    inside = False
    previous = polygon[-1]
    for current in polygon:
        if abs(_orientation(previous, current, point)) <= 1.0e-12 and _on_segment(previous, current, point):
            return True
        if (current[1] > point[1]) != (previous[1] > point[1]):
            intersection_x = (previous[0] - current[0]) * (point[1] - current[1]) / (
                previous[1] - current[1]
            ) + current[0]
            if point[0] <= intersection_x:
                inside = not inside
        previous = current
    return inside


def _polygon_intersects_cell(polygon: _Polygon, bounds: tuple[float, float, float, float]) -> bool:
    if any(_point_in_rectangle(point, bounds) for point in polygon):
        return True
    corners = (
        (bounds[0], bounds[1]),
        (bounds[2], bounds[1]),
        (bounds[2], bounds[3]),
        (bounds[0], bounds[3]),
    )
    if any(_point_in_polygon(corner, polygon) for corner in corners):
        return True
    polygon_edges = tuple(zip(polygon, polygon[1:] + polygon[:1], strict=False))
    rectangle_edges = tuple(zip(corners, corners[1:] + corners[:1], strict=False))
    return any(
        _segments_intersect(left_a, right_a, left_b, right_b)
        for left_a, right_a in polygon_edges
        for left_b, right_b in rectangle_edges
    )


def _polygon_slab_x_bounds(
    polygon: _Polygon,
    minimum_y: float,
    maximum_y: float,
) -> tuple[float, float] | None:
    """Return the exact X projection of a convex polygon inside one Y slab."""

    intersections: list[float] = []
    previous = polygon[-1]
    for current in polygon:
        if minimum_y <= current[1] <= maximum_y:
            intersections.append(current[0])
        delta_y = current[1] - previous[1]
        if delta_y != 0.0:
            edge_minimum_y = min(previous[1], current[1])
            edge_maximum_y = max(previous[1], current[1])
            for boundary_y in (minimum_y, maximum_y):
                if edge_minimum_y <= boundary_y <= edge_maximum_y:
                    fraction = (boundary_y - previous[1]) / delta_y
                    intersections.append(previous[0] + fraction * (current[0] - previous[0]))
        previous = current
    if not intersections:
        return None
    return min(intersections), max(intersections)


def _rasterize(
    rows: list[bytearray] | _SparseRasterRows,
    window: _MapWindow,
    polygon: _Polygon,
    budget: _RasterBudget,
    cancellation: _WorkCancellation | None = None,
) -> None:
    if not polygon:
        return
    minimum_x = maximum_x = polygon[0][0]
    minimum_y = maximum_y = polygon[0][1]
    for x, y in polygon[1:]:
        if x < minimum_x:
            minimum_x = x
        if x > maximum_x:
            maximum_x = x
        if y < minimum_y:
            minimum_y = y
        if y > maximum_y:
            maximum_y = y
    first_column = max(0, math.floor((minimum_x - window.origin_x) / _RESOLUTION_M))
    last_column = min(window.width - 1, math.floor((maximum_x - window.origin_x) / _RESOLUTION_M))
    first_row = max(0, math.floor((minimum_y - window.origin_y) / _RESOLUTION_M))
    last_row = min(window.height - 1, math.floor((maximum_y - window.origin_y) / _RESOLUTION_M))
    if first_column > last_column or first_row > last_row:
        return
    budget.reserve((last_column - first_column + 1) * (last_row - first_row + 1))
    for row in range(first_row, last_row + 1):
        if cancellation is not None:
            cancellation.check()
        minimum_cell_y = window.origin_y + row * _RESOLUTION_M
        slab_bounds = _polygon_slab_x_bounds(
            polygon,
            minimum_cell_y,
            minimum_cell_y + _RESOLUTION_M,
        )
        if slab_bounds is None:
            continue
        slab_first_column = max(
            first_column,
            math.floor((slab_bounds[0] - window.origin_x) / _RESOLUTION_M),
        )
        slab_last_column = min(
            last_column,
            math.floor((slab_bounds[1] - window.origin_x) / _RESOLUTION_M),
        )
        if slab_first_column <= slab_last_column:
            rows[row][slab_first_column : slab_last_column + 1] = b"\xfe" * (slab_last_column - slab_first_column + 1)


def _payload_entities(
    planning: PlanningCaptureView,
    robot_entity_id: str,
    collision_entries: tuple[GeometryCatalogEntry, ...],
    *,
    seed_entity_ids: tuple[str, ...] = (),
) -> tuple[str, ...]:
    transforms = planning.geometry_transforms
    assert transforms is not None
    entry_by_id = {entry.geometry_id: entry for entry in collision_entries}
    collision_ids_by_entity: dict[str, set[str]] = {}
    for entry in collision_entries:
        collision_ids_by_entity.setdefault(entry.entity_id, set()).add(entry.geometry_id)
    selected = {robot_entity_id, *seed_entity_ids}
    changed = True
    while changed:
        changed = False
        candidates = {
            attachment.child_entity_id
            for attachment in transforms.attachments
            if attachment.parent_entity_id in selected and attachment.child_entity_id not in selected
        }
        for child_entity_id in sorted(candidates, key=str.encode):
            records = tuple(
                attachment
                for attachment in transforms.attachments
                if attachment.parent_entity_id in selected and attachment.child_entity_id == child_entity_id
            )
            attached_geometry_ids = {geometry_id for attachment in records for geometry_id in attachment.geometry_ids}
            if any(
                geometry_id in entry_by_id and entry_by_id[geometry_id].entity_id != child_entity_id
                for geometry_id in attached_geometry_ids
            ):
                raise _error(
                    NavigationWorldErrorCode.CAPTURE_MISMATCH,
                    "attachment geometry ownership differs from its child entity",
                    entity_id=child_entity_id,
                )
            child_collision_ids = collision_ids_by_entity.get(child_entity_id, set())
            if not child_collision_ids or not child_collision_ids.issubset(attached_geometry_ids):
                raise _error(
                    NavigationWorldErrorCode.CAPTURE_INCOMPLETE,
                    "attachment records do not cover every payload collision geometry",
                    entity_id=child_entity_id,
                )
            selected.add(child_entity_id)
            changed = True
    selected.remove(robot_entity_id)
    return tuple(sorted(selected, key=str.encode))


def _canonical_logical_payloads(
    payloads: tuple[NavigationLogicalPayload, ...],
) -> tuple[NavigationLogicalPayload, ...]:
    if (type(payloads) is not tuple or len(payloads) > _MAX_LOGICAL_PAYLOAD_SELECTIONS
            or any(type(payload) is not NavigationLogicalPayload for payload in payloads)):
        raise _error(NavigationWorldErrorCode.INVALID_INPUT, "logical payload selectors must be a bounded exact tuple")
    result = tuple(sorted(payloads, key=lambda item: (
        item.object_entity_id, item.anchor_link_id, item.solver_profile, item.robot_entity_id
    )))
    profiles: set[tuple[str, str]] = set()
    anchors: dict[str, tuple[str, str]] = {}
    for payload in result:
        profile = payload.robot_entity_id, payload.solver_profile
        anchor = payload.robot_entity_id, payload.anchor_link_id
        if profile in profiles or (payload.object_entity_id in anchors and anchors[payload.object_entity_id] != anchor):
            raise _error(
                NavigationWorldErrorCode.INVALID_INPUT, "logical payload selectors conflict in profile or anchor"
            )
        profiles.add(profile)
        anchors[payload.object_entity_id] = anchor
    return result


def _logical_payload_witnesses(
    planning: PlanningCaptureView,
    robot_entity_id: str,
    collision_entries: tuple[GeometryCatalogEntry, ...],
    payloads: tuple[NavigationLogicalPayload, ...],
) -> tuple[_NavigationLogicalWitness, ...]:
    if not payloads:
        return ()
    try:
        object_angles = dict(planning.object_angular_tolerances)
        groups = (
            (planning.scene_catalog.links, "link_id"),
            (planning.scene_catalog.entities, "entity_id"),
            (planning.scene_state.link_states, "link_id"),
            (planning.scene_state.entity_states, "entity_id"),
        )
        if any(type(values) is not tuple or len({getattr(item, key) for item in values}) != len(values)
               for values, key in groups):
            raise _error(NavigationWorldErrorCode.CAPTURE_MISMATCH,
                         "logical payload catalog and observations require unique immutable entity/link IDs")
        links = {item.link_id: item for item in planning.scene_catalog.links}
        entities = {item.entity_id: item for item in planning.scene_catalog.entities}
        link_states = {item.link_id: item for item in planning.scene_state.link_states}
        entity_states = {item.entity_id: item for item in planning.scene_state.entity_states}
    except (AttributeError, TypeError) as error:
        raise _error(
            NavigationWorldErrorCode.CAPTURE_INCOMPLETE,
            "logical payload requires actual scoped entity/link observations",
        ) from error
    transforms = planning.geometry_transforms
    assert transforms is not None
    physical_ids = frozenset((robot_entity_id, *_payload_entities(planning, robot_entity_id, collision_entries)))
    collision_by_entity: dict[str, list[GeometryCatalogEntry]] = {}
    for entry in collision_entries:
        collision_by_entity.setdefault(entry.entity_id, []).append(entry)
    result: dict[str, _NavigationLogicalWitness] = {}
    for payload in payloads:
        owner = links.get(payload.anchor_link_id)
        entity = entities.get(payload.object_entity_id)
        anchor_state = link_states.get(payload.anchor_link_id)
        object_state = entity_states.get(payload.object_entity_id)
        owned_geometry = collision_by_entity.get(payload.object_entity_id, [])
        if (payload.robot_entity_id != robot_entity_id or owner is None or owner.entity_id != robot_entity_id
                or entity is None or not entity.enabled or anchor_state is None or object_state is None):
            raise _error(
                NavigationWorldErrorCode.CAPTURE_INCOMPLETE,
                "logical payload owner or actual pose is absent from the capture", entity_id=payload.object_entity_id,
            )
        if not owned_geometry or not {entry.geometry_id for entry in owned_geometry}.issubset(set(entity.geometry_ids)):
            raise _error(
                NavigationWorldErrorCode.PAYLOAD_GEOMETRY_MISSING,
                "logical payload collision geometry is missing or misowned", entity_id=payload.object_entity_id,
            )
        if any(record.child_entity_id == payload.object_entity_id and record.parent_entity_id not in physical_ids
               for record in transforms.attachments):
            raise _error(
                NavigationWorldErrorCode.CAPTURE_MISMATCH,
                "logical payload is physically owned by another moving assembly", entity_id=payload.object_entity_id,
            )
        anchor_pose, object_pose = anchor_state.pose, object_state.pose
        if (type(anchor_pose) is not Pose or type(object_pose) is not Pose
                or anchor_pose.frame_id != transforms.world_frame_id
                or object_pose.frame_id != transforms.world_frame_id):
            raise _error(
                NavigationWorldErrorCode.CAPTURE_MISMATCH,
                "logical payload actual poses must use the captured world frame", entity_id=payload.object_entity_id,
            )
        inverse = (-anchor_pose.quat_xyzw[0], -anchor_pose.quat_xyzw[1],
                   -anchor_pose.quat_xyzw[2], anchor_pose.quat_xyzw[3])
        delta = cast(_Point3, tuple(object_pose.xyz_m[index] - anchor_pose.xyz_m[index] for index in range(3)))
        relative = Pose(owner.frame_id, _quaternion_rotate(inverse, delta),
                        _quaternion_multiply(inverse, object_pose.quat_xyzw))
        result[payload.object_entity_id] = _NavigationLogicalWitness(
            payload.object_entity_id, payload.anchor_link_id, relative,
            object_angles.get(payload.object_entity_id, _LOGICAL_PAYLOAD_ROTATION_TOLERANCE_RAD),
        )
    return tuple(result[key] for key in sorted(result))


def _logical_witnesses_equivalent(
    before: tuple[_NavigationLogicalWitness, ...], after: tuple[_NavigationLogicalWitness, ...],
) -> bool:
    if len(before) != len(after):
        return False
    for old, new in zip(before, after, strict=True):
        if (old.object_entity_id, old.anchor_link_id, old.anchor_T_object.frame_id, old.angular_tolerance_rad) != (
            new.object_entity_id, new.anchor_link_id, new.anchor_T_object.frame_id, new.angular_tolerance_rad
        ):
            return False
        a, b = old.anchor_T_object, new.anchor_T_object
        translation = math.dist(a.xyz_m, b.xyz_m)
        dot = min(1.0, abs(sum(left * right for left, right in zip(a.quat_xyzw, b.quat_xyzw, strict=True))))
        angle = 2.0 * math.acos(dot)
        angular_changed = (a.quat_xyzw != b.quat_xyzw and a.quat_xyzw != tuple(-v for v in b.quat_xyzw)
                           if old.angular_tolerance_rad == 0.0 else angle > old.angular_tolerance_rad)
        if (translation > _LOGICAL_PAYLOAD_TRANSLATION_TOLERANCE_M or angular_changed):
            return False
    return True


def _entries_interact(left: GeometryCatalogEntry, right: GeometryCatalogEntry) -> bool:
    return (
        right.collision_filter.layer in left.collision_filter.collides_with
        and left.collision_filter.layer in right.collision_filter.collides_with
    )


def _validate_planning_view(
    planning: PlanningCaptureView,
) -> tuple[tuple[GeometryCatalogEntry, ...], dict[str, Pose]]:
    catalog = planning.geometry_catalog
    transforms = planning.geometry_transforms
    scene_state = planning.scene_state
    if planning.profile != "collision-aware" or catalog is None or transforms is None:
        raise _error(
            NavigationWorldErrorCode.CAPTURE_INCOMPLETE,
            "dynamic navigation requires a collision-aware planning capture",
        )
    # FastSim's collision-aware PluginCaptureView contains an exact
    # PlanningCaptureView.  Reuse its public projection validator so Mission
    # follows the runtime's publication contract, including the fact that a
    # reusable structural geometry catalog may predate the current dynamic
    # scene/transform tick.  The structural test doubles used below are kept on
    # the equivalent explicit checks so unit tests can isolate Mission's
    # rasterization without reconstructing the entire FastSim capture graph.
    if type(planning) is PlanningCaptureView:
        try:
            validate_geometry_projection(
                planning.scene_catalog,
                scene_state,
                planning.frame_catalog,
                catalog,
                transforms,
                frame_transforms=planning.frame_transforms,
            )
        except (SceneGeometryError, TypeError, ValueError) as error:
            raise _error(
                NavigationWorldErrorCode.CAPTURE_MISMATCH,
                f"planning geometry projection is incoherent: {error}",
            ) from error
    if (
        (catalog.run_id, catalog.plan_digest, catalog.generation)
        != (planning.run_id, planning.plan_digest, planning.generation)
        or (transforms.run_id, transforms.generation) != (planning.run_id, planning.generation)
        or transforms.catalog_revision != catalog.catalog_revision
        or transforms.geometry_revision != catalog.geometry_revision
        or transforms.catalog_content_sha256 != catalog.content_sha256
        or transforms.world_revision < catalog.world_revision
        or (
            transforms.run_id,
            transforms.generation,
            transforms.sim_tick,
            transforms.sim_time_s,
            transforms.sequence,
            transforms.captured_monotonic_ns,
            transforms.world_revision,
            transforms.attachment_revision,
        )
        != (
            scene_state.run_id,
            scene_state.generation,
            scene_state.sim_tick,
            scene_state.sim_time_s,
            scene_state.sequence,
            scene_state.captured_monotonic_ns,
            scene_state.world_revision,
            scene_state.attachment_revision,
        )
        or transforms.sim_tick != planning.publication.sim_tick
    ):
        raise _error(
            NavigationWorldErrorCode.CAPTURE_MISMATCH,
            "planning geometry catalog and transforms do not share the capture identity",
        )
    entries = catalog.entries
    if len(entries) > _MAX_CAPTURE_GEOMETRIES:
        raise _error(NavigationWorldErrorCode.COSTMAP_LIMIT, "planning capture geometry exceeds the fixed limit")
    geometry_ids = tuple(entry.geometry_id for entry in entries)
    transform_ids = tuple(transform.geometry_id for transform in transforms.transforms)
    if len(set(geometry_ids)) != len(geometry_ids) or geometry_ids != transform_ids:
        raise _error(
            NavigationWorldErrorCode.CAPTURE_MISMATCH,
            "planning geometry transforms do not exactly close the catalog",
        )
    world_poses = {transform.geometry_id: transform.world_pose for transform in transforms.transforms}
    if any(pose.frame_id != transforms.world_frame_id for pose in world_poses.values()):
        raise _error(
            NavigationWorldErrorCode.CAPTURE_MISMATCH,
            "planning geometry transforms do not use one world frame",
        )
    return entries, world_poses


def _validate_capture(
    capture: NavigationWorldSource,
    planning: PlanningCaptureView,
) -> tuple[tuple[GeometryCatalogEntry, ...], dict[str, Pose]]:
    if capture.planning is not planning:
        raise _error(
            NavigationWorldErrorCode.CAPTURE_MISMATCH,
            "navigation geometry source and PlanningCaptureView must be the same coherent capture",
        )
    return _validate_planning_view(planning)


def _signed_axis_vector(axis: SignedGeometryAxis) -> _Point3:
    sign = -1.0 if axis.value.startswith("-") else 1.0
    index = {"x": 0, "y": 1, "z": 2}[axis.value[-1]]
    values = [0.0, 0.0, 0.0]
    values[index] = sign
    return cast(_Point3, tuple(values))


def _cross3(left: _Point3, right: _Point3) -> _Point3:
    return (
        left[1] * right[2] - left[2] * right[1],
        left[2] * right[0] - left[0] * right[2],
        left[0] * right[1] - left[1] * right[0],
    )


def _dot3(left: _Point3, right: _Point3) -> float:
    return sum(left[index] * right[index] for index in range(3))


def _canonical_resource_point(point: _Point3, convention: GeometryAxisConvention) -> _Point3:
    """Map a right-handed signed resource basis to +X-forward/+Y-left/+Z-up."""

    forward = _signed_axis_vector(convention.forward_axis)
    up = _signed_axis_vector(convention.up_axis)
    left = _cross3(up, forward)
    return _dot3(point, forward), _dot3(point, left), _dot3(point, up)


@dataclass(slots=True)
class _ResourceBudget:
    used_bytes: int = 0
    reserved_bytes: dict[_ResourceResolutionKey, int] = field(default_factory=dict)

    def reserve(self, byte_size: int, entry: GeometryCatalogEntry) -> None:
        key = entry.resolution_key
        if key is None:
            raise _error(
                NavigationWorldErrorCode.RESOURCE_INVALID,
                "resource work budget requires an immutable resolution key",
                entry=entry,
            )
        previous = self.reserved_bytes.get(key)
        if previous is not None:
            if previous != byte_size:
                raise _error(
                    NavigationWorldErrorCode.RESOURCE_INVALID,
                    "one immutable resource key reported inconsistent byte sizes",
                    entry=entry,
                )
            return
        if byte_size > _MAX_TOTAL_RESOURCE_BYTES - self.used_bytes:
            raise _error(
                NavigationWorldErrorCode.COSTMAP_LIMIT,
                "resolved geometry bytes exceed the fixed aggregate limit",
                entry=entry,
            )
        self.used_bytes += byte_size
        self.reserved_bytes[key] = byte_size


class _ResourcePayloadCache:
    """Byte- and entry-bounded LRU of verified immutable raw resources."""

    __slots__ = ("_byte_size", "_entries", "mesh_cache")

    def __init__(self, mesh_cache: _ResourceMeshCache | None = None) -> None:
        self._entries: OrderedDict[_ResourceResolutionKey, _CachedResourcePayload] = OrderedDict()
        self._byte_size = 0
        self.mesh_cache = _ResourceMeshCache() if mesh_cache is None else mesh_cache

    def get(self, entry: GeometryCatalogEntry) -> _CachedResourcePayload | None:
        key = entry.resolution_key
        if key is None:
            raise _error(
                NavigationWorldErrorCode.RESOURCE_INVALID,
                "resource payload lookup requires an immutable resolution key",
                entry=entry,
            )
        cached = self._entries.get(key)
        if cached is None:
            return None
        if (
            type(cached) is not _CachedResourcePayload
            or type(cached.data) is not bytes
            or type(cached.schema) is not MeshResourceSchema
            or type(cached.axis_convention) is not GeometryAxisConvention
            or cached.byte_size <= 0
            or cached.byte_size > _MAX_RESOURCE_BYTES
        ):
            raise _error(
                NavigationWorldErrorCode.RESOURCE_INVALID,
                "cached resource payload is invalid",
                entry=entry,
            )
        self._entries.move_to_end(key)
        return cached

    def put(self, entry: GeometryCatalogEntry, payload: _CachedResourcePayload) -> None:
        key = entry.resolution_key
        if key is None or type(payload) is not _CachedResourcePayload:
            raise _error(
                NavigationWorldErrorCode.RESOURCE_INVALID,
                "verified resource payload does not close its immutable catalog key",
                entry=entry,
            )
        if payload.byte_size > _RESOURCE_PAYLOAD_CACHE_BYTE_LIMIT:
            raise _error(
                NavigationWorldErrorCode.COSTMAP_LIMIT,
                "one immutable geometry payload exceeds the bounded navigation cache",
                entry=entry,
            )
        previous = self._entries.pop(key, None)
        if previous is not None:
            self._byte_size -= previous.retained_bytes
        self._entries[key] = payload
        self._byte_size += payload.retained_bytes
        while (
            len(self._entries) > _RESOURCE_PAYLOAD_CACHE_ENTRY_LIMIT
            or self._byte_size > _RESOURCE_PAYLOAD_CACHE_BYTE_LIMIT
        ):
            _, evicted = self._entries.popitem(last=False)
            self._byte_size -= evicted.retained_bytes

    def __len__(self) -> int:
        return len(self._entries)


def _validate_mesh_size(schema: MeshResourceSchema, entry: GeometryCatalogEntry) -> None:
    if schema.vertex_shape[0] > _MAX_MESH_VERTICES or schema.index_shape[0] > _MAX_MESH_TRIANGLES:
        raise _error(
            NavigationWorldErrorCode.RESOURCE_INVALID,
            "mesh resource exceeds the fixed vertex or triangle limit",
            entry=entry,
        )


def _decode_mesh(
    payload: bytes,
    schema: MeshResourceSchema,
    axis_convention: GeometryAxisConvention,
    entry: GeometryCatalogEntry,
    cancellation: _WorkCancellation,
) -> _Mesh:
    cancellation.check()
    _validate_mesh_size(schema, entry)
    vertex_count = schema.vertex_shape[0]
    triangle_count = schema.index_shape[0]
    vertex_code = {GeometryDType.FLOAT32: "f", GeometryDType.FLOAT64: "d"}.get(schema.vertex_dtype)
    index_code = {
        GeometryDType.UINT16: "H",
        GeometryDType.UINT32: "I",
        GeometryDType.UINT64: "Q",
    }.get(schema.index_dtype)
    if vertex_code is None or index_code is None or len(payload) != schema.decoded_byte_size:
        raise _error(
            NavigationWorldErrorCode.RESOURCE_INVALID,
            "mesh resource schema or decoded byte size is invalid",
            entry=entry,
        )
    raw_vertices_list: list[_Point3] = []
    for index, values in enumerate(struct.iter_unpack(f"<3{vertex_code}", payload[: schema.index_byte_offset])):
        if index % 4_096 == 0:
            cancellation.check()
        raw_vertices_list.append(cast(_Point3, tuple(float(value) for value in values)))
    raw_vertices = tuple(raw_vertices_list)
    if len(raw_vertices) != vertex_count or any(
        not all(math.isfinite(value) for value in point) for point in raw_vertices
    ):
        raise _error(
            NavigationWorldErrorCode.RESOURCE_INVALID,
            "mesh resource contains invalid vertices",
            entry=entry,
        )
    vertices_list: list[_Point3] = []
    for index, point in enumerate(raw_vertices):
        if index % 4_096 == 0:
            cancellation.check()
        vertices_list.append(_canonical_resource_point(point, axis_convention))
    vertices = tuple(vertices_list)
    triangles_list: list[tuple[int, int, int]] = []
    for index, values in enumerate(struct.iter_unpack(f"<3{index_code}", payload[schema.index_byte_offset :])):
        if index % 4_096 == 0:
            cancellation.check()
        triangles_list.append(cast(tuple[int, int, int], tuple(int(value) for value in values)))
    triangles = tuple(triangles_list)
    if len(triangles) != triangle_count or any(
        len(set(triangle)) != 3 or any(index >= vertex_count for index in triangle) for triangle in triangles
    ):
        raise _error(
            NavigationWorldErrorCode.RESOURCE_INVALID,
            "mesh resource contains invalid triangle indices",
            entry=entry,
        )
    return _Mesh(vertices, triangles)


def _mesh_metadata(mesh: _Mesh, cancellation: _WorkCancellation) -> _ResourceGeometryMetadata:
    cancellation.check()
    if not mesh.vertices:
        raise _error(
            NavigationWorldErrorCode.RESOURCE_INVALID,
            "mesh resource contains no vertices",
        )
    minimum = tuple(min(vertex[index] for vertex in mesh.vertices) for index in range(3))
    maximum = tuple(max(vertex[index] for vertex in mesh.vertices) for index in range(3))
    radius = max(math.sqrt(sum(component * component for component in vertex)) for vertex in mesh.vertices)
    if (
        not all(math.isfinite(component) for component in (*minimum, *maximum))
        or not math.isfinite(radius)
        or radius < 0.0
    ):
        raise _error(
            NavigationWorldErrorCode.RESOURCE_INVALID,
            "mesh resource local bounds are invalid",
        )
    return _ResourceGeometryMetadata(cast(_Point3, minimum), cast(_Point3, maximum), radius)


def _captured_resource_refs(planning: PlanningCaptureView) -> dict[str, PlanningGeometryResourceRef]:
    refs_by_geometry = {ref.geometry_id: ref for ref in planning.geometry_resources}
    if len(refs_by_geometry) != len(planning.geometry_resources):
        raise _error(NavigationWorldErrorCode.CAPTURE_MISMATCH, "planning capture contains duplicate resource refs")
    return refs_by_geometry


def _resource_ref_for_entry(
    planning: PlanningCaptureView,
    entry: GeometryCatalogEntry,
    refs_by_geometry: dict[str, PlanningGeometryResourceRef],
) -> PlanningGeometryResourceRef:
    if (
        entry.representation
        not in {
            GeometryRepresentation.CONVEX_MESH,
            GeometryRepresentation.TRIANGLE_MESH,
        }
        or entry.content_profile is not GeometryContentProfile.MESH_RAW_LE_V1
    ):
        raise _error(
            NavigationWorldErrorCode.UNSUPPORTED_GEOMETRY,
            "only digest-pinned triangle and convex mesh resources are supported",
            entry=entry,
        )
    ref = refs_by_geometry.get(entry.geometry_id)
    if ref is None:
        raise _error(
            NavigationWorldErrorCode.RESOURCE_MISSING,
            "resource-backed geometry has no reference in this capture",
            entry=entry,
        )
    catalog = planning.geometry_catalog
    assert catalog is not None
    if (
        ref.representation is not entry.representation
        or ref.content_profile is not entry.content_profile
        or ref.sha256 != entry.sha256
        or ref.catalog_revision != catalog.catalog_revision
        or ref.geometry_revision != catalog.geometry_revision
    ):
        raise _error(
            NavigationWorldErrorCode.CAPTURE_MISMATCH,
            "geometry resource ref differs from its captured catalog entry",
            entry=entry,
        )
    return ref


async def _open_resource_batch(
    capture: NavigationWorldSource,
    entries: tuple[GeometryCatalogEntry, ...],
    refs: tuple[PlanningGeometryResourceRef, ...],
    timeout: float | None,
) -> ResolvedGeometryResourceBatch:
    if not isinstance(capture, NavigationWorldSource):
        raise _error(
            NavigationWorldErrorCode.CAPTURE_INCOMPLETE,
            "dynamic navigation requires FastSim's geometry batch capture contract",
            entry=None if not entries else entries[0],
        )
    try:
        return await capture.resolve_many(refs, timeout=timeout)
    except Exception as error:
        raise _error(
            NavigationWorldErrorCode.RESOURCE_INVALID,
            f"failed to resolve geometry resource batch: {type(error).__name__}",
            entry=None if not entries else entries[0],
        ) from error


def _close_resource_batch(
    batch: ResolvedGeometryResourceBatch,
    entries: tuple[GeometryCatalogEntry, ...],
) -> None:
    try:
        closed = batch.closed
        if type(closed) is not bool:
            raise TypeError("geometry resource batch closed state must be an exact bool")
        if closed:
            return
        batch.close()
        if batch.closed is not True:
            raise RuntimeError("geometry resource batch did not close synchronously")
    except Exception as error:
        raise _error(
            NavigationWorldErrorCode.RESOURCE_INVALID,
            f"failed to close geometry resource batch: {type(error).__name__}",
            entry=None if not entries else entries[0],
        ) from error


def _validate_batch_descriptors(
    batch: ResolvedGeometryResourceBatch,
    planning: PlanningCaptureView,
    requests: tuple[tuple[GeometryCatalogEntry, PlanningGeometryResourceRef], ...],
) -> tuple[GeometryResourceLeaseDescriptor, ...]:
    try:
        descriptors = batch.descriptors
    except Exception as error:
        raise _error(
            NavigationWorldErrorCode.RESOURCE_INVALID,
            f"geometry resource batch descriptors failed: {type(error).__name__}",
            entry=None if not requests else requests[0][0],
        ) from error
    if type(descriptors) is not tuple or len(descriptors) != len(requests):
        raise _error(
            NavigationWorldErrorCode.RESOURCE_INVALID,
            "resolved geometry resource batch differs from the requested refs",
            entry=None if not requests else requests[0][0],
        )
    catalog = planning.geometry_catalog
    assert catalog is not None
    for descriptor, (entry, ref) in zip(descriptors, requests, strict=True):
        if (
            descriptor.resource_id != entry.resource_id
            or descriptor.geometry_id != entry.geometry_id
            or descriptor.representation is not entry.representation
            or descriptor.format is not GeometryContentProfile.MESH_RAW_LE_V1
            or descriptor.sha256 != entry.sha256
            or descriptor.sha256 != ref.sha256
            or descriptor.catalog_revision != catalog.catalog_revision
            or descriptor.geometry_revision != catalog.geometry_revision
            or descriptor.catalog_content_sha256 != catalog.content_sha256
            or descriptor.run_id != planning.run_id
            or descriptor.plan_digest != planning.plan_digest
            or descriptor.generation != planning.generation
            or type(descriptor.schema) is not MeshResourceSchema
            or descriptor.units != "m"
            or type(descriptor.axis_convention) is not GeometryAxisConvention
            or descriptor.axis_convention.handedness != "right_handed"
            or type(descriptor.byte_size) is not int
            or not 0 < descriptor.byte_size <= _MAX_RESOURCE_BYTES
        ):
            raise _error(
                NavigationWorldErrorCode.RESOURCE_INVALID,
                "resolved mesh descriptor differs from the captured catalog",
                entry=entry,
            )
    return descriptors


def _consume_mesh_batch(
    batch: ResolvedGeometryResourceBatch,
    requests: tuple[tuple[GeometryCatalogEntry, PlanningGeometryResourceRef], ...],
    descriptors: tuple[GeometryResourceLeaseDescriptor, ...],
    budget: _ResourceBudget,
    processor: Callable[[GeometryCatalogEntry, _Mesh, _WorkCancellation], _T],
    cancellation: _WorkCancellation,
    planning: PlanningCaptureView,
    mesh_cache: _ResourceMeshCache,
) -> tuple[_ProcessedResource, ...]:
    processed: list[_ProcessedResource] = []
    next_index = 0
    while next_index < len(requests):
        cancellation.check()
        remaining_budget = _MAX_TOTAL_RESOURCE_BYTES - budget.used_bytes
        group_end = next_index
        group_bytes = 0
        while group_end < len(requests):
            descriptor = descriptors[group_end]
            byte_size = descriptor.byte_size
            if group_bytes and (
                byte_size > _MAX_RESOURCE_BYTES - group_bytes or byte_size > remaining_budget - group_bytes
            ):
                break
            if not group_bytes and byte_size > remaining_budget:
                budget.reserve(byte_size, requests[group_end][0])
            group_bytes += byte_size
            group_end += 1
        group_requests = tuple(
            GeometryResourceReadRequest(
                geometry_id=requests[index][0].geometry_id,
                offset=0,
                length=descriptors[index].byte_size,
            )
            for index in range(next_index, group_end)
        )
        for index in range(next_index, group_end):
            budget.reserve(descriptors[index].byte_size, requests[index][0])
        try:
            read_results = batch.read_many(group_requests, max_total_bytes=group_bytes)
        except Exception as error:
            raise _error(
                NavigationWorldErrorCode.RESOURCE_INVALID,
                f"geometry resource batch read failed: {type(error).__name__}",
                entry=requests[next_index][0],
            ) from error
        if type(read_results) is not tuple or len(read_results) != len(group_requests):
            raise _error(
                NavigationWorldErrorCode.RESOURCE_INVALID,
                "geometry resource batch returned invalid ordered results",
                entry=requests[next_index][0],
            )
        for offset, (read_result, read_request) in enumerate(zip(read_results, group_requests, strict=True)):
            index = next_index + offset
            entry, _ = requests[index]
            descriptor = descriptors[index]
            cancellation.check()
            if (
                read_result.request != read_request
                or type(read_result.data) is not bytes
                or len(read_result.data) != descriptor.byte_size
            ):
                raise _error(
                    NavigationWorldErrorCode.RESOURCE_INVALID,
                    "geometry resource batch returned invalid bytes",
                    entry=entry,
                )
            payload = read_result.data
            if hashlib.sha256(payload).hexdigest() != descriptor.sha256:
                raise _error(
                    NavigationWorldErrorCode.RESOURCE_INVALID,
                    "resolved mesh failed SHA-256 verification",
                    entry=entry,
                )
            schema = descriptor.schema
            if type(schema) is not MeshResourceSchema:
                raise _error(
                    NavigationWorldErrorCode.RESOURCE_INVALID,
                    "resolved mesh descriptor schema changed during its live batch lease",
                    entry=entry,
                )
            _validate_mesh_size(schema, entry)
            key = _resource_mesh_key(planning, descriptor)
            mesh = mesh_cache.get(key) or _decode_mesh(
                payload,
                schema,
                descriptor.axis_convention,
                entry,
                cancellation,
            )
            mesh_cache.put(key, mesh)
            result = processor(entry, mesh, cancellation)
            cancellation.check()
            processed.append(
                _ProcessedResource(
                    geometry_id=entry.geometry_id,
                    result=result,
                    provenance=NavigationResourceProvenance(
                        entry.geometry_id,
                        entry.representation.value,
                        descriptor.sha256,
                        descriptor.byte_size,
                    ),
                    payload=_CachedResourcePayload(
                        payload,
                        schema,
                        descriptor.axis_convention,
                        mesh if len(payload) + 256 * (len(mesh.vertices) + len(mesh.triangles))
                        <= _RESOURCE_PAYLOAD_CACHE_BYTE_LIMIT else None,
                    ),
                )
            )
        next_index = group_end
    return tuple(processed)


async def _process_resource_entries(
    capture: NavigationWorldSource,
    planning: PlanningCaptureView,
    entries: tuple[GeometryCatalogEntry, ...],
    refs_by_geometry: dict[str, PlanningGeometryResourceRef],
    *,
    budget: _ResourceBudget,
    payload_cache: _ResourcePayloadCache,
    timeout: float | None,
    processor: Callable[[GeometryCatalogEntry, _Mesh, _WorkCancellation], _T],
    progress_phase: str,
    progress: _ProgressCallback | None,
) -> tuple[dict[str, _T], tuple[NavigationResourceProvenance, ...]]:
    resource_entries = tuple(entry for entry in entries if entry.resource_id is not None)
    if len(resource_entries) > _MAX_CAPTURE_GEOMETRIES:
        raise _error(
            NavigationWorldErrorCode.COSTMAP_LIMIT,
            f"geometry resource count {len(resource_entries)} exceeds the capture limit {_MAX_CAPTURE_GEOMETRIES}",
        )
    requests = tuple((entry, _resource_ref_for_entry(planning, entry, refs_by_geometry)) for entry in resource_entries)
    _report_progress(progress, progress_phase, 0, len(requests))
    if not requests:
        return {}, ()
    results: dict[str, _T] = {}
    provenance: list[NavigationResourceProvenance] = []
    cached_requests: list[tuple[GeometryCatalogEntry, _CachedResourcePayload]] = []
    missing_requests: list[tuple[GeometryCatalogEntry, PlanningGeometryResourceRef]] = []
    for entry, ref in requests:
        cached = payload_cache.get(entry)
        if cached is None:
            missing_requests.append((entry, ref))
        else:
            budget.reserve(cached.byte_size, entry)
            cached_requests.append((entry, cached))

    if cached_requests:

        def consume_cached(cancellation: _WorkCancellation) -> tuple[_ProcessedResource, ...]:
            consumed: list[_ProcessedResource] = []
            for entry, cached in cached_requests:
                cancellation.check()
                mesh = cached.mesh or _decode_mesh(
                    cached.data,
                    cached.schema,
                    cached.axis_convention,
                    entry,
                    cancellation,
                )
                result = processor(entry, mesh, cancellation)
                sha256 = entry.sha256
                if sha256 is None:
                    raise _error(
                        NavigationWorldErrorCode.RESOURCE_INVALID,
                        "cached mesh has no immutable catalog digest",
                        entry=entry,
                    )
                consumed.append(
                    _ProcessedResource(
                        entry.geometry_id,
                        result,
                        NavigationResourceProvenance(
                            entry.geometry_id,
                            entry.representation.value,
                            sha256,
                            cached.byte_size,
                        ),
                    )
                )
            return tuple(consumed)

        for item in await _run_cpu(consume_cached):
            results[item.geometry_id] = cast(_T, item.result)
            provenance.append(item.provenance)

    missing = tuple(missing_requests)
    for first in range(0, len(missing), _RESOURCE_RESOLVE_BATCH_SIZE):
        request_batch = missing[first : first + _RESOURCE_RESOLVE_BATCH_SIZE]
        entry_batch = tuple(entry for entry, _ in request_batch)
        refs = tuple(ref for _, ref in request_batch)
        batch = await _open_resource_batch(capture, entry_batch, refs, timeout)
        failure: BaseException | None = None
        try:
            descriptors = _validate_batch_descriptors(batch, planning, request_batch)
            entry_by_id = {entry.geometry_id: entry for entry in entry_batch}

            def consume_batch(
                cancellation: _WorkCancellation,
                bound_batch: ResolvedGeometryResourceBatch = batch,
                bound_requests: tuple[tuple[GeometryCatalogEntry, PlanningGeometryResourceRef], ...] = request_batch,
                bound_descriptors: tuple[GeometryResourceLeaseDescriptor, ...] = descriptors,
            ) -> tuple[_ProcessedResource, ...]:
                return _consume_mesh_batch(
                    bound_batch,
                    bound_requests,
                    bound_descriptors,
                    budget,
                    processor,
                    cancellation,
                    planning,
                    payload_cache.mesh_cache,
                )

            consumed = await _run_cpu(consume_batch)
            for item in consumed:
                resolved_entry = entry_by_id.get(item.geometry_id)
                if resolved_entry is None:
                    raise _error(
                        NavigationWorldErrorCode.RESOURCE_INVALID,
                        "resolved mesh result does not close its requested batch",
                        entry=entry_batch[0],
                    )
                if item.payload is None:
                    raise _error(
                        NavigationWorldErrorCode.RESOURCE_INVALID,
                        "resolved mesh did not produce a cacheable immutable payload",
                        entry=resolved_entry,
                    )
                payload_cache.put(resolved_entry, item.payload)
                results[item.geometry_id] = cast(_T, item.result)
                provenance.append(item.provenance)
            processed_count = len(cached_requests) + min(first + len(request_batch), len(missing))
            if processed_count < len(requests) and processed_count % 64 == 0:
                _report_progress(progress, progress_phase, processed_count, len(requests))
        except BaseException as error:
            failure = error
            raise
        finally:
            try:
                _close_resource_batch(batch, entry_batch)
            except NavigationWorldError as close_error:
                if failure is None:
                    raise
                failure.add_note(f"additional geometry resource batch close failure: {close_error}")
    _report_progress(progress, progress_phase, len(requests), len(requests))
    return results, tuple(provenance)


def _project_inline_footprints(
    entries: tuple[GeometryCatalogEntry, ...],
    world_poses: dict[str, Pose],
    cancellation: _WorkCancellation,
) -> dict[str, tuple[_Polygon, ...]]:
    projections: dict[str, tuple[_Polygon, ...]] = {}
    for entry in entries:
        if entry.resource_id is not None:
            continue
        cancellation.check()
        projections[entry.geometry_id] = _entry_projection(
            entry,
            world_poses[entry.geometry_id],
            None,
            footprint=True,
            cancellation=cancellation,
        )
    return projections


def _assemble_inflated_footprint(
    entries: tuple[GeometryCatalogEntry, ...],
    resource_projections: dict[str, tuple[_Polygon, ...]],
    inline_projections: dict[str, tuple[_Polygon, ...]],
    base_world: WorldSE2,
    cancellation: _WorkCancellation,
) -> tuple[_Polygon, ...]:
    polygons: list[_Polygon] = []
    vertex_count = 0
    for entry in entries:
        cancellation.check()
        world_polygons = (
            resource_projections[entry.geometry_id]
            if entry.resource_id is not None
            else inline_projections[entry.geometry_id]
        )
        for polygon in world_polygons:
            local = _nondegenerate_hull(tuple(_world_to_robot(point, base_world) for point in polygon))
            if not local:
                continue
            if len(polygons) >= _MAX_FOOTPRINT_COMPONENTS or len(local) > _MAX_FOOTPRINT_VERTICES - vertex_count:
                raise _error(
                    NavigationWorldErrorCode.COSTMAP_LIMIT,
                    "navigation footprint exceeds the fixed component or vertex limit",
                    entry=entry,
                )
            inflated = _inflate_polygon_linf(local, _FOOTPRINT_MOTION_MARGIN_M)
            if len(inflated) > _MAX_FOOTPRINT_VERTICES - vertex_count:
                raise _error(
                    NavigationWorldErrorCode.COSTMAP_LIMIT,
                    "inflated navigation footprint exceeds the fixed vertex limit",
                    entry=entry,
                )
            polygons.append(inflated)
            vertex_count += len(inflated)
    return tuple(polygons)


def _select_and_rasterize_inline_obstacles(
    entries: tuple[GeometryCatalogEntry, ...],
    world_poses: dict[str, Pose],
    obstacle_envelope: _VerticalEnvelope,
    rows: list[bytearray],
    window: _MapWindow,
    budget: _RasterBudget,
    cancellation: _WorkCancellation,
    cache: _ObstacleRasterCache | None = None,
) -> tuple[GeometryCatalogEntry, ...]:
    selected_entries: list[GeometryCatalogEntry] = []
    for entry in entries:
        cancellation.check()
        if cache is not None:
            if cache.rasterize(
                entry, world_poses[entry.geometry_id], None, obstacle_envelope, window, budget, cancellation,
            ):
                selected_entries.append(entry)
            continue
        selected = False
        for polygon in _obstacle_polygons(
            entry,
            world_poses[entry.geometry_id],
            None,
            obstacle_envelope=obstacle_envelope,
            cancellation=cancellation,
        ):
            if not _polygon_intersects_window(polygon, window):
                continue
            selected = True
            budget.reserve_polygon()
            _rasterize(rows, window, polygon, budget, cancellation)
        if selected:
            selected_entries.append(entry)
    return tuple(selected_entries)


def _rasterize_resource_obstacle(
    entry: GeometryCatalogEntry,
    pose: Pose,
    mesh: _Mesh,
    obstacle_envelope: _VerticalEnvelope,
    rows: list[bytearray],
    window: _MapWindow,
    budget: _RasterBudget,
    cancellation: _WorkCancellation,
    cache: _ObstacleRasterCache | None = None,
) -> None:
    if cache is not None:
        cache.rasterize(entry, pose, mesh, obstacle_envelope, window, budget, cancellation)
        return
    for polygon in _obstacle_polygons(
        entry,
        pose,
        mesh,
        obstacle_envelope=obstacle_envelope,
        cancellation=cancellation,
    ):
        if not _polygon_intersects_window(polygon, window):
            continue
        budget.reserve_polygon()
        _rasterize(rows, window, polygon, budget, cancellation)


def _materialize_cold_resource_obstacle(
    entry: GeometryCatalogEntry,
    pose: Pose,
    mesh: _Mesh,
    obstacle_envelope: _VerticalEnvelope,
    rows: list[bytearray],
    window: _MapWindow,
    budget: _RasterBudget,
    cancellation: _WorkCancellation,
    cache: _ObstacleRasterCache | None = None,
) -> tuple[_ResourceGeometryMetadata, bool]:
    """Decode metadata and, when selected, raster one cold mesh immediately."""

    metadata = _mesh_metadata(mesh, cancellation)
    key = entry.resolution_key
    if key is None:
        raise _error(
            NavigationWorldErrorCode.RESOURCE_INVALID,
            "cold resource obstacle has no immutable resolution key",
            entry=entry,
        )
    selected = _resource_bounds_intersect_window(
        entry,
        pose,
        window,
        obstacle_envelope,
        {key: metadata},
    )
    if selected:
        _rasterize_resource_obstacle(
            entry,
            pose,
            mesh,
            obstacle_envelope,
            rows,
            window,
            budget,
            cancellation,
            cache,
        )
    return metadata, selected


def _revalidation_geometry_partition(
    planning: PlanningCaptureView,
    entries: tuple[GeometryCatalogEntry, ...],
    world_poses: dict[str, Pose],
    *,
    robot_entity_id: str,
    window: _MapWindow,
    resource_metadata: _ResourceMetadata,
    logical_payloads: tuple[NavigationLogicalPayload, ...] = (),
) -> tuple[
    tuple[str, ...],
    tuple[GeometryCatalogEntry, ...],
    tuple[GeometryCatalogEntry, ...],
    tuple[str, ...],
    _VerticalEnvelope,
]:
    collision_entries = tuple(entry for entry in entries if entry.purpose is GeometryPurpose.COLLISION)
    payload_ids = _payload_entities(planning, robot_entity_id, collision_entries)
    moving_payload_ids = _payload_entities(
        planning, robot_entity_id, collision_entries,
        seed_entity_ids=tuple(item.object_entity_id for item in logical_payloads),
    ) if logical_payloads else payload_ids
    moving_ids = frozenset((robot_entity_id, *moving_payload_ids))
    moving_entries = tuple(entry for entry in collision_entries if entry.entity_id in moving_ids)
    if not any(entry.entity_id == robot_entity_id for entry in moving_entries):
        raise _error(
            NavigationWorldErrorCode.ROBOT_GEOMETRY_MISSING,
            "planning capture has no collision geometry for the target robot",
            entity_id=robot_entity_id,
        )
    obstacle_envelope = _moving_vertical_envelope(moving_entries, world_poses, resource_metadata)
    obstacle_candidates = tuple(
        entry
        for entry in collision_entries
        if entry.entity_id not in moving_ids and any(_entries_interact(entry, moving) for moving in moving_entries)
    )
    selected_obstacles = tuple(
        entry
        for entry in obstacle_candidates
        if _entry_may_affect_window(
            entry,
            world_poses[entry.geometry_id],
            window,
            obstacle_envelope,
            resource_metadata,
        )
    )
    relevant_ids = tuple(
        sorted(
            (entry.geometry_id for entry in (*moving_entries, *selected_obstacles)),
        )
    )
    return payload_ids, moving_entries, obstacle_candidates, relevant_ids, obstacle_envelope


@dataclass(frozen=True, slots=True)
class NavigationProjectionBudget:
    """Per-build and per-revalidation polygon work limit; other limits are unchanged."""

    max_polygons: int = _MAX_RASTER_POLYGONS

    def __post_init__(self) -> None:
        if type(self.max_polygons) is not int or not 1 <= self.max_polygons <= 5_000_000:
            raise ValueError("navigation_projection.max_polygons must be an integer in [1, 5000000]")

    @classmethod
    def from_document(cls, value: object) -> NavigationProjectionBudget:
        if value is None:
            return cls()
        if not isinstance(value, Mapping) or set(value) - {"max_polygons"}:
            raise ValueError("navigation_projection must be a mapping containing only max_polygons")
        return cls(max_polygons=value.get("max_polygons", _MAX_RASTER_POLYGONS))


class NavigationWorldBuilder:
    """Build strictly increasing, capture-pinned navigation contexts."""

    __slots__ = (
        "_busy",
        "_entity_scales",
        "_last_context_revision",
        "_projection_budget",
        "_raster_cache",
        "_resource_metadata",
        "_resource_payloads",
    )

    def __init__(
        self, entity_scales: NavigationEntityScales | None = None, *, mesh_cache: _ResourceMeshCache | None = None,
        projection_budget: NavigationProjectionBudget | None = None,
    ) -> None:
        if entity_scales is not None and type(entity_scales) is not NavigationEntityScales:
            raise TypeError("navigation entity scales must be exact NavigationEntityScales or None")
        if projection_budget is not None and type(projection_budget) is not NavigationProjectionBudget:
            raise TypeError("navigation projection budget must be exact NavigationProjectionBudget or None")
        self._projection_budget = NavigationProjectionBudget() if projection_budget is None else projection_budget
        self._last_context_revision = -1
        self._busy = False
        self._entity_scales = NavigationEntityScales({}) if entity_scales is None else entity_scales
        self._resource_metadata: OrderedDict[_ResourceResolutionKey, _ResourceGeometryMetadata] = OrderedDict()
        self._resource_payloads = _ResourcePayloadCache(mesh_cache)
        self._raster_cache = _ObstacleRasterCache()

    def _remember_resource_metadata(
        self,
        entries: tuple[GeometryCatalogEntry, ...],
        metadata_by_geometry: Mapping[str, _ResourceGeometryMetadata],
    ) -> None:
        for entry in entries:
            if entry.resource_id is None:
                continue
            key = entry.resolution_key
            metadata = metadata_by_geometry.get(entry.geometry_id)
            if key is None or type(metadata) is not _ResourceGeometryMetadata:
                raise _error(
                    NavigationWorldErrorCode.RESOURCE_INVALID,
                    "capture-verified resource metadata does not close its catalog entry",
                    entry=entry,
                )
            self._resource_metadata[key] = metadata
            self._resource_metadata.move_to_end(key)
            while len(self._resource_metadata) > _RESOURCE_METADATA_CACHE_LIMIT:
                self._resource_metadata.popitem(last=False)

    @property
    def last_context_revision(self) -> int | None:
        return None if self._last_context_revision < 0 else self._last_context_revision

    async def revalidate(
        self,
        world: NavigationWorld,
        planned: PlanningCaptureView,
        fresh_source: NavigationWorldSource,
        *,
        base_world: WorldSE2,
        goal_world: WorldSE2,
        path: NavigationPath,
        validate_path: _PathValidationCallback,
        resource_timeout_s: float | None = None,
        logical_payloads: tuple[NavigationLogicalPayload, ...] = (),
    ) -> NavigationWorldRevalidation:
        """Decide whether a planned path remains safe for one fresh capture.

        ``base_world`` is the authored first pose of the exact submission path,
        not an observation reconstructed from the fresh capture.  Moving
        geometry is therefore compared in the C0 and submission-base-local
        coordinate systems before consuming the footprint's fixed margin.
        """

        if self._busy:
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.PATH_VALIDATION_FAILED,
                "navigation world builder is already in use",
            )
        if not callable(validate_path):
            raise _error(
                NavigationWorldErrorCode.INVALID_INPUT,
                "navigation path validator must be callable",
            )
        timeout = None if resource_timeout_s is None else _finite(resource_timeout_s, "resource timeout")
        if timeout is not None and timeout <= 0.0:
            raise _error(NavigationWorldErrorCode.INVALID_INPUT, "resource timeout must be positive")

        self._busy = True
        try:
            return await self._revalidate(
                world,
                planned,
                fresh_source,
                base_world=base_world,
                goal_world=goal_world,
                path=path,
                validate_path=validate_path,
                resource_timeout_s=timeout,
                logical_payloads=_canonical_logical_payloads(logical_payloads),
            )
        finally:
            self._busy = False

    async def _revalidate(
        self,
        world: NavigationWorld,
        planned: PlanningCaptureView,
        fresh_source: NavigationWorldSource,
        *,
        base_world: WorldSE2,
        goal_world: WorldSE2,
        path: NavigationPath,
        validate_path: _PathValidationCallback,
        resource_timeout_s: float | None,
        logical_payloads: tuple[NavigationLogicalPayload, ...],
    ) -> NavigationWorldRevalidation:
        """Perform focused C0-to-fresh path safety revalidation.

        Metadata and moving geometry are checked first.  Changed obstacles are
        broad-phased against a conservative swept-path corridor; only corridor
        candidates are materialized from the exact fresh capture and rastered
        into a standalone delta costmap for a backend-neutral path validator.
        """

        if type(world) is not NavigationWorld:
            raise _error(NavigationWorldErrorCode.INVALID_INPUT, "navigation world must be exact")
        if type(base_world) is not WorldSE2 or type(goal_world) is not WorldSE2:
            raise _error(
                NavigationWorldErrorCode.INVALID_INPUT,
                "revalidation base and goal must be exact WorldSE2 values",
            )
        if (
            type(path) is not NavigationPath
            or not path.poses
            or len(path.poses) > _MAX_PATH_POSES
            or len(path.poses) != len(path.directions)
            or path.map_revision != world.costmap.revision
            or path.robot_revision != world.footprint.revision
            or any(
                pose.frame_id != world.costmap.frame_id
                or not all(math.isfinite(value) for value in (pose.x, pose.y, pose.yaw))
                for pose in path.poses
            )
        ):
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.PATH_VALIDATION_FAILED,
                "planned navigation path does not match the captured world evidence",
            )
        try:
            planned_catalog_entries, planned_captured_poses = _validate_planning_view(planned)
            fresh = fresh_source.planning
            fresh_catalog_entries, fresh_captured_poses = _validate_capture(fresh_source, fresh)
            window = _window_from_world(world)
        except (AttributeError, NavigationWorldError) as error:
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.SOURCE_MISMATCH,
                f"planning capture or navigation provenance is invalid: {error}",
                geometry_id=(error.geometry_id if isinstance(error, NavigationWorldError) else None),
                entity_id=(error.entity_id if isinstance(error, NavigationWorldError) else None),
            )

        provenance = world.provenance
        planned_catalog = planned.geometry_catalog
        planned_transforms = planned.geometry_transforms
        fresh_catalog = fresh.geometry_catalog
        fresh_transforms = fresh.geometry_transforms
        assert (
            planned_catalog is not None
            and planned_transforms is not None
            and fresh_catalog is not None
            and fresh_transforms is not None
        )
        if (
            provenance.capture_id,
            provenance.run_id,
            provenance.plan_digest,
            provenance.generation,
            provenance.sim_tick,
            provenance.scene_sequence,
            provenance.captured_monotonic_ns,
            provenance.world_revision,
            provenance.catalog_revision,
            provenance.geometry_revision,
            provenance.transform_revision,
            provenance.attachment_revision,
            provenance.catalog_content_sha256,
            provenance.world_frame_id,
            provenance.plugin_instance_id,
            provenance.session_id,
            provenance.profile,
            provenance.authorization_digest,
            provenance.dependency_scope_universe,
            provenance.provider_id,
            provenance.world_id,
            provenance.environment_index,
        ) != (
            planned.capture_id,
            planned.run_id,
            planned.plan_digest,
            planned.generation,
            planned_transforms.sim_tick,
            planned_transforms.sequence,
            planned_transforms.captured_monotonic_ns,
            planned_transforms.world_revision,
            planned_catalog.catalog_revision,
            planned_catalog.geometry_revision,
            planned_transforms.transform_revision,
            planned_transforms.attachment_revision,
            planned_catalog.content_sha256,
            planned_transforms.world_frame_id,
            planned.plugin_instance_id,
            planned.session_id,
            planned.profile,
            planned.authorization_digest,
            planned.dependency_scope_universe,
            planned.publication.provider_id,
            planned.publication.world_id,
            planned.publication.environment_index,
        ):
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.SOURCE_MISMATCH,
                "navigation world provenance does not match its planning capture",
            )
        if fresh.run_id != planned.run_id:
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.RUN_MISMATCH,
                "fresh planning capture belongs to another run",
            )
        if fresh.plan_digest != planned.plan_digest:
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.PLAN_MISMATCH,
                "fresh planning capture belongs to another admitted plan",
            )
        if (
            fresh.schema_version,
            fresh.plugin_instance_id,
            fresh.session_id,
            fresh.profile,
            fresh.authorization_digest,
            fresh.dependency_scope_universe,
            fresh.publication.provider_id,
            fresh.publication.world_id,
            fresh.publication.environment_index,
        ) != (
            planned.schema_version,
            planned.plugin_instance_id,
            planned.session_id,
            planned.profile,
            planned.authorization_digest,
            planned.dependency_scope_universe,
            planned.publication.provider_id,
            planned.publication.world_id,
            planned.publication.environment_index,
        ):
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.SOURCE_MISMATCH,
                "planning authority, session, profile, or authorization scope changed",
            )
        if fresh.generation != planned.generation:
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.GENERATION_MISMATCH,
                "runtime generation changed between navigation planning and submission",
            )
        if (
            fresh_catalog.catalog_revision,
            fresh_catalog.geometry_revision,
            fresh_catalog.content_sha256,
            fresh_catalog_entries,
        ) != (
            planned_catalog.catalog_revision,
            planned_catalog.geometry_revision,
            planned_catalog.content_sha256,
            planned_catalog_entries,
        ):
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.CATALOG_MISMATCH,
                "collision geometry catalog changed after navigation planning",
            )
        try:
            planned_entries, planned_poses = _effective_geometry_projection(
                planned,
                planned_catalog_entries,
                planned_captured_poses,
                self._entity_scales,
            )
            fresh_entries, fresh_poses = _effective_geometry_projection(
                fresh,
                fresh_catalog_entries,
                fresh_captured_poses,
                self._entity_scales,
            )
        except NavigationWorldError as error:
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.SOURCE_MISMATCH,
                f"scaled navigation collision geometry is incomplete: {error}",
                geometry_id=error.geometry_id,
                entity_id=error.entity_id,
            )
        if fresh_transforms.world_frame_id != planned_transforms.world_frame_id:
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.WORLD_FRAME_MISMATCH,
                "navigation world frame changed after planning",
            )
        if goal_world not in (provenance.goal_worlds or (provenance.goal_world,)):
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.GOAL_CHANGED,
                "navigation goal differs from the planning-time goal",
            )

        if world.logical_payloads != logical_payloads:
            return _revalidation(
                NavigationWorldRevalidationDisposition.STALE,
                NavigationWorldRevalidationCode.ATTACHMENT_CHANGED,
                "Task logical payload selection, profile, anchor, or retained identity changed after planning",
            )
        if not logical_payloads and world.logical_witnesses:
            return _revalidation(NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.SOURCE_MISMATCH, "logical witnesses have no Task selector basis")
        if logical_payloads:
            clock_fields = ("sim_tick", "sequence", "captured_monotonic_ns", "world_revision", "transform_revision")
            if any(getattr(fresh_transforms, name) < getattr(planned_transforms, name) for name in clock_fields):
                return _revalidation(NavigationWorldRevalidationDisposition.REJECTED,
                    NavigationWorldRevalidationCode.SOURCE_MISMATCH,
                    "logical payload observation regressed after planning")
            try:
                planned_witnesses = _logical_payload_witnesses(
                    planned, provenance.robot_entity_id,
                    tuple(entry for entry in planned_entries if entry.purpose is GeometryPurpose.COLLISION),
                    world.logical_payloads,
                )
                fresh_witnesses = _logical_payload_witnesses(
                    fresh, provenance.robot_entity_id,
                    tuple(entry for entry in fresh_entries if entry.purpose is GeometryPurpose.COLLISION),
                    logical_payloads,
                )
            except (AttributeError, NavigationWorldError) as error:
                return _revalidation(NavigationWorldRevalidationDisposition.REJECTED,
                    NavigationWorldRevalidationCode.SOURCE_MISMATCH,
                    f"logical payload observation is incomplete: {error}")
            if planned_witnesses != world.logical_witnesses:
                return _revalidation(NavigationWorldRevalidationDisposition.REJECTED,
                    NavigationWorldRevalidationCode.SOURCE_MISMATCH,
                    "logical payload C0 actual geometry basis differs from its world")
            if tuple(w.angular_tolerance_rad for w in planned_witnesses) != tuple(
                w.angular_tolerance_rad for w in fresh_witnesses
            ):
                return _revalidation(NavigationWorldRevalidationDisposition.REJECTED,
                    NavigationWorldRevalidationCode.SOURCE_MISMATCH,
                    "logical payload capture angular policy changed after planning")
            if not _logical_witnesses_equivalent(planned_witnesses, fresh_witnesses):
                return _revalidation(NavigationWorldRevalidationDisposition.REJECTED,
                    NavigationWorldRevalidationCode.ROBOT_GEOMETRY_CHANGED,
                    "logical payload actual anchor-relative position or orientation changed; "
                    "physical holding is unproved")

        try:
            (
                planned_payload_ids,
                planned_moving,
                planned_obstacles,
                planned_relevant_ids,
                planned_envelope,
            ) = _revalidation_geometry_partition(
                planned,
                planned_entries,
                planned_poses,
                robot_entity_id=provenance.robot_entity_id,
                window=window,
                resource_metadata=self._resource_metadata,
                logical_payloads=world.logical_payloads,
            )
            fresh_payload_ids, fresh_moving, fresh_obstacles, _, fresh_envelope = _revalidation_geometry_partition(
                fresh,
                fresh_entries,
                fresh_poses,
                robot_entity_id=provenance.robot_entity_id,
                window=window,
                resource_metadata=self._resource_metadata,
                logical_payloads=logical_payloads,
            )
        except NavigationWorldError as error:
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.SOURCE_MISMATCH,
                f"navigation collision geometry is incomplete: {error}",
                geometry_id=error.geometry_id,
                entity_id=error.entity_id,
            )
        if (
            planned_payload_ids != provenance.attached_payload_entity_ids
            or planned_relevant_ids != provenance.geometry_ids
            or provenance.moving_min_z_m != planned_envelope.moving_min_z_m
            or provenance.moving_max_z_m != planned_envelope.moving_max_z_m
            or provenance.vertical_contact_epsilon_m != _VERTICAL_CONTACT_EPSILON_M
            or provenance.vertical_upward_allowance_m != _VERTICAL_UPWARD_ALLOWANCE_M
        ):
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.SOURCE_MISMATCH,
                "navigation world geometry provenance does not close its planning capture",
            )
        planned_by_id = {entry.geometry_id: entry for entry in planned_entries}
        expected_resource_ids = {
            geometry_id for geometry_id in planned_relevant_ids if planned_by_id[geometry_id].resource_id is not None
        }
        resources_by_id = {item.geometry_id: item for item in provenance.resources}
        if len(resources_by_id) != len(provenance.resources) or set(resources_by_id) != expected_resource_ids:
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.SOURCE_MISMATCH,
                "navigation resource provenance does not close relevant geometry",
            )
        if any(
            item.representation != planned_by_id[geometry_id].representation.value
            or item.sha256 != planned_by_id[geometry_id].sha256
            for geometry_id, item in resources_by_id.items()
        ):
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.SOURCE_MISMATCH,
                "navigation resource provenance differs from the captured catalog",
            )

        if planned_payload_ids != fresh_payload_ids:
            return _revalidation(
                NavigationWorldRevalidationDisposition.STALE,
                NavigationWorldRevalidationCode.ATTACHMENT_CHANGED,
                "target robot attachment closure changed after navigation planning",
                entity_id=provenance.robot_entity_id,
            )
        moving_entity_ids = frozenset(entry.entity_id for entry in planned_moving)
        if not _attachment_metadata_equivalent(
            _relevant_attachments(planned, moving_entity_ids),
            _relevant_attachments(fresh, moving_entity_ids),
        ):
            return _revalidation(
                NavigationWorldRevalidationDisposition.STALE,
                NavigationWorldRevalidationCode.ATTACHMENT_CHANGED,
                "target robot or payload attachment metadata changed after navigation planning",
                entity_id=provenance.robot_entity_id,
            )
        fresh_moving_by_id = {entry.geometry_id: entry for entry in fresh_moving}
        if {entry.geometry_id for entry in planned_moving} != set(fresh_moving_by_id):
            return _revalidation(
                NavigationWorldRevalidationDisposition.STALE,
                NavigationWorldRevalidationCode.ROBOT_GEOMETRY_CHANGED,
                "target robot footprint geometry membership changed after planning",
                entity_id=provenance.robot_entity_id,
            )
        for entry in planned_moving:
            old_pose = _pose_relative_to_world_se2(
                planned_poses[entry.geometry_id],
                provenance.base_world,
            )
            new_pose = _pose_relative_to_world_se2(
                fresh_poses[entry.geometry_id],
                base_world,
            )
            if old_pose == new_pose:
                continue
            displacement_bound = _pose_point_displacement_bound(
                entry,
                old_pose,
                new_pose,
                self._resource_metadata,
            )
            if displacement_bound is None or displacement_bound > _FOOTPRINT_MOTION_MARGIN_M:
                return _revalidation(
                    NavigationWorldRevalidationDisposition.STALE,
                    NavigationWorldRevalidationCode.ROBOT_GEOMETRY_CHANGED,
                    "target robot or payload collision motion relative to the authored submission base "
                    "exceeds the published footprint margin",
                    entry=entry,
                )

        fresh_obstacles_by_id = {entry.geometry_id: entry for entry in fresh_obstacles}
        if {entry.geometry_id for entry in planned_obstacles} != set(fresh_obstacles_by_id):
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.CATALOG_MISMATCH,
                "navigation obstacle membership differs despite an unchanged catalog",
            )
        corridor_bounds = _path_corridor_bounds(
            path,
            world.footprint,
            world.costmap.resolution,
        )
        try:
            changed_candidates = await _run_cpu(
                lambda cancellation: _changed_obstacles_near_path(
                    planned_obstacles,
                    planned_poses,
                    fresh_poses,
                    corridor_bounds,
                    planned_envelope,
                    fresh_envelope,
                    self._resource_metadata,
                    cancellation,
                )
            )
        except NavigationWorldError as error:
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.PATH_VALIDATION_FAILED,
                f"fresh obstacle path corridor cannot be proven safely: {error}",
                geometry_id=error.geometry_id,
                entity_id=error.entity_id,
            )
        if not changed_candidates:
            return _revalidation(
                NavigationWorldRevalidationDisposition.CURRENT,
                NavigationWorldRevalidationCode.CURRENT,
                "changed collision geometry remains outside the planned path corridor",
            )

        rows = [bytearray(window.width) for _ in range(window.height)]
        raster_budget = _RasterBudget(max_polygons=self._projection_budget.max_polygons)
        inline_candidates = tuple(entry for entry in changed_candidates if entry.resource_id is None)
        resource_candidates = tuple(entry for entry in changed_candidates if entry.resource_id is not None)
        try:
            await _run_cpu(
                lambda cancellation: _select_and_rasterize_inline_obstacles(
                    inline_candidates,
                    fresh_poses,
                    fresh_envelope,
                    rows,
                    window,
                    raster_budget,
                    cancellation,
                )
            )
            refs_by_geometry = _captured_resource_refs(fresh)
            await _process_resource_entries(
                fresh_source,
                fresh,
                resource_candidates,
                refs_by_geometry,
                budget=_ResourceBudget(),
                payload_cache=self._resource_payloads,
                timeout=resource_timeout_s,
                processor=lambda entry, mesh, cancellation: _rasterize_resource_obstacle(
                    entry,
                    fresh_poses[entry.geometry_id],
                    mesh,
                    fresh_envelope,
                    rows,
                    window,
                    raster_budget,
                    cancellation,
                ),
                progress_phase="path_obstacle_resources",
                progress=None,
            )
        except NavigationWorldError as error:
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.PATH_VALIDATION_FAILED,
                f"fresh path obstacle materialization failed: {error}",
                geometry_id=error.geometry_id,
                entity_id=error.entity_id,
            )

        delta_costmap = NavigationCostmap(
            frame_id=world.costmap.frame_id,
            cells=tuple(tuple(row) for row in rows),
            resolution=world.costmap.resolution,
            origin_x=world.costmap.origin_x,
            origin_y=world.costmap.origin_y,
            revision=world.costmap.revision,
        )
        request = NavigationPathValidationRequest(
            costmap=delta_costmap,
            poses=path.poses,
            footprint=world.footprint,
        )
        try:
            validation = await validate_path(request)
        except asyncio.CancelledError:
            raise
        except Exception as error:
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.PATH_VALIDATION_FAILED,
                f"navigation path validator failed: {type(error).__name__}: {error}",
            )
        if (
            type(validation) is not NavigationPathValidationResult
            or type(validation.collision) is not bool
            or type(validation.outside_map) is not bool
            or type(validation.max_cost) is not int
            or not 0 <= validation.max_cost <= 255
            or type(validation.map_revision) is not int
            or validation.map_revision != delta_costmap.revision
        ):
            return _revalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.PATH_VALIDATION_FAILED,
                "navigation path validator returned invalid or stale evidence",
            )
        if validation.collision or validation.outside_map:
            return _revalidation(
                NavigationWorldRevalidationDisposition.STALE,
                NavigationWorldRevalidationCode.OBSTACLE_GEOMETRY_CHANGED,
                "fresh collision geometry intersects or invalidates the planned path swept footprint",
            )
        return _revalidation(
            NavigationWorldRevalidationDisposition.CURRENT,
            NavigationWorldRevalidationCode.CURRENT,
            "fresh changed collision geometry is clear of the planned path swept footprint",
        )

    async def build(
        self,
        capture: NavigationWorldSource,
        planning: PlanningCaptureView,
        *,
        robot_entity_id: str,
        base_world: WorldSE2,
        goal_world: WorldSE2,
        context_revision: int,
        resource_timeout_s: float | None = None,
        progress: _ProgressCallback | None = None,
        goal_worlds: tuple[WorldSE2, ...] = (),
        logical_payloads: tuple[NavigationLogicalPayload, ...] = (),
    ) -> NavigationWorld:
        if self._busy:
            raise _error(NavigationWorldErrorCode.BUILD_BUSY, "navigation world builder is already in use")
        if type(context_revision) is not int or context_revision < 0:
            raise _error(
                NavigationWorldErrorCode.INVALID_INPUT,
                "navigation context revision must be a non-negative exact integer",
            )
        if context_revision <= self._last_context_revision:
            raise _error(
                NavigationWorldErrorCode.REVISION_REGRESSION,
                "navigation context revision must increase strictly after each successful build",
            )
        if type(robot_entity_id) is not str or not robot_entity_id.strip():
            raise _error(NavigationWorldErrorCode.INVALID_INPUT, "robot entity ID must be non-empty")
        if type(base_world) is not WorldSE2 or type(goal_world) is not WorldSE2:
            raise _error(NavigationWorldErrorCode.INVALID_INPUT, "base and goal must be exact WorldSE2 values")
        if (type(goal_worlds) is not tuple or len(goal_worlds) > 256
                or any(type(goal) is not WorldSE2 for goal in goal_worlds)):
            raise _error(NavigationWorldErrorCode.INVALID_INPUT, "navigation requires up to 256 world goals")
        timeout = None if resource_timeout_s is None else _finite(resource_timeout_s, "resource timeout")
        if timeout is not None and timeout <= 0.0:
            raise _error(NavigationWorldErrorCode.INVALID_INPUT, "resource timeout must be positive")
        if progress is not None and not callable(progress):
            raise _error(NavigationWorldErrorCode.INVALID_INPUT, "progress callback must be callable")

        self._busy = True
        try:
            result = await self._build(
                capture,
                planning,
                robot_entity_id=robot_entity_id,
                base_world=base_world,
                goal_world=goal_world,
                goal_worlds=goal_worlds,
                context_revision=context_revision,
                resource_timeout_s=timeout,
                progress=progress,
                logical_payloads=_canonical_logical_payloads(logical_payloads),
            )
        finally:
            self._busy = False
        self._last_context_revision = context_revision
        return result

    async def _build(
        self,
        capture: NavigationWorldSource,
        planning: PlanningCaptureView,
        *,
        robot_entity_id: str,
        base_world: WorldSE2,
        goal_world: WorldSE2,
        context_revision: int,
        resource_timeout_s: float | None,
        progress: _ProgressCallback | None,
        goal_worlds: tuple[WorldSE2, ...],
        logical_payloads: tuple[NavigationLogicalPayload, ...],
    ) -> NavigationWorld:
        catalog_entries, captured_world_poses = _validate_capture(capture, planning)
        entries, world_poses = _effective_geometry_projection(
            planning,
            catalog_entries,
            captured_world_poses,
            self._entity_scales,
        )
        collision_entries = tuple(entry for entry in entries if entry.purpose is GeometryPurpose.COLLISION)
        payload_ids = _payload_entities(planning, robot_entity_id, collision_entries)
        logical_witnesses = _logical_payload_witnesses(planning, robot_entity_id, collision_entries, logical_payloads)
        moving_payload_ids = _payload_entities(
            planning, robot_entity_id, collision_entries,
            seed_entity_ids=tuple(item.object_entity_id for item in logical_payloads),
        ) if logical_payloads else payload_ids
        moving_ids = frozenset((robot_entity_id, *moving_payload_ids))
        moving_entries = tuple(entry for entry in collision_entries if entry.entity_id in moving_ids)
        robot_entries = tuple(entry for entry in moving_entries if entry.entity_id == robot_entity_id)
        if not robot_entries:
            raise _error(
                NavigationWorldErrorCode.ROBOT_GEOMETRY_MISSING,
                "planning capture has no collision geometry for the target robot",
                entity_id=robot_entity_id,
            )
        for payload_id in payload_ids:
            if not any(entry.entity_id == payload_id for entry in moving_entries):
                raise _error(
                    NavigationWorldErrorCode.PAYLOAD_GEOMETRY_MISSING,
                    "attached payload has no collision geometry",
                    entity_id=payload_id,
                )
        obstacle_candidates = tuple(
            entry
            for entry in collision_entries
            if entry.entity_id not in moving_ids and any(_entries_interact(entry, moving) for moving in moving_entries)
        )
        if len(moving_entries) > _MAX_RELEVANT_GEOMETRIES:
            raise _error(
                NavigationWorldErrorCode.COSTMAP_LIMIT,
                f"relevant navigation geometry count {len(moving_entries)} "
                f"exceeds the limit {_MAX_RELEVANT_GEOMETRIES}",
            )
        refs_by_geometry = _captured_resource_refs(planning)
        resource_budget = _ResourceBudget()
        moving_resource_results, moving_resource_provenance = await _process_resource_entries(
            capture,
            planning,
            moving_entries,
            refs_by_geometry,
            budget=resource_budget,
            payload_cache=self._resource_payloads,
            timeout=resource_timeout_s,
            processor=lambda entry, mesh, cancellation: (
                _entry_projection(
                    entry,
                    world_poses[entry.geometry_id],
                    mesh,
                    footprint=True,
                    cancellation=cancellation,
                ),
                _mesh_metadata(mesh, cancellation),
            ),
            progress_phase="moving_resources",
            progress=progress,
        )
        moving_resource_projections = {
            geometry_id: result[0] for geometry_id, result in moving_resource_results.items()
        }
        self._remember_resource_metadata(
            tuple(entry for entry in moving_entries if entry.resource_id is not None),
            {geometry_id: result[1] for geometry_id, result in moving_resource_results.items()},
        )
        moving_inline_projections = await _run_cpu(
            lambda cancellation: _project_inline_footprints(
                moving_entries,
                world_poses,
                cancellation,
            )
        )

        obstacle_envelope = _moving_vertical_envelope(
            moving_entries,
            world_poses,
            self._resource_metadata,
        )

        footprint_polygons = await _run_cpu(
            lambda cancellation: _assemble_inflated_footprint(
                moving_entries,
                moving_resource_projections,
                moving_inline_projections,
                base_world,
                cancellation,
            )
        )
        if not footprint_polygons:
            raise _error(
                NavigationWorldErrorCode.FOOTPRINT_INVALID,
                "target robot and attached payload do not produce a navigation footprint",
                entity_id=robot_entity_id,
            )
        moving_resource_projections.clear()
        moving_inline_projections.clear()

        window = _map_window(base_world, goal_world, footprint_polygons, goal_worlds)
        assert planning.geometry_transforms is not None
        scope = (planning.run_id, planning.plan_digest, planning.generation,
                 planning.plugin_instance_id, planning.session_id, planning.authorization_digest,
                 planning.geometry_transforms.world_frame_id)
        previous_window = self._raster_cache.window
        if previous_window is not None and scope == self._raster_cache.scope:
            old = _window_xy_bounds(previous_window)
            new = _window_xy_bounds(window)
            if old[0] <= new[0] and old[1] <= new[1] and old[2] >= new[2] and old[3] >= new[3]:
                window = previous_window
        self._raster_cache.begin(window, scope)
        rows = self._raster_cache.rows
        raster_budget = _RasterBudget(max_polygons=self._projection_budget.max_polygons)
        resource_obstacle_candidates = tuple(entry for entry in obstacle_candidates if entry.resource_id is not None)
        missing_resource_metadata = tuple(
            entry for entry in resource_obstacle_candidates if entry.resolution_key not in self._resource_metadata
        )
        missing_resource_ids = frozenset(entry.geometry_id for entry in missing_resource_metadata)
        cold_obstacle_results, cold_obstacle_provenance = await _process_resource_entries(
            capture,
            planning,
            missing_resource_metadata,
            refs_by_geometry,
            budget=resource_budget,
            payload_cache=self._resource_payloads,
            timeout=resource_timeout_s,
            processor=lambda entry, mesh, cancellation: _materialize_cold_resource_obstacle(
                entry,
                world_poses[entry.geometry_id],
                mesh,
                obstacle_envelope,
                rows,
                window,
                raster_budget,
                cancellation,
                self._raster_cache,
            ),
            progress_phase="obstacle_resource_metadata",
            progress=progress,
        )
        self._remember_resource_metadata(
            missing_resource_metadata,
            {geometry_id: result[0] for geometry_id, result in cold_obstacle_results.items()},
        )
        cold_selected_ids = {geometry_id for geometry_id, result in cold_obstacle_results.items() if result[1]}
        selected_resource_obstacles: list[GeometryCatalogEntry] = []
        inline_obstacle_candidates: list[GeometryCatalogEntry] = []
        _report_progress(progress, "obstacle_selection", 0, len(obstacle_candidates))
        for index, entry in enumerate(obstacle_candidates, start=1):
            if entry.resource_id is not None:
                if entry.geometry_id in cold_selected_ids or (
                    entry.geometry_id not in missing_resource_ids
                    and _resource_bounds_intersect_window(
                        entry,
                        world_poses[entry.geometry_id],
                        window,
                        obstacle_envelope,
                        self._resource_metadata,
                    )
                ):
                    selected_resource_obstacles.append(entry)
            else:
                inline_obstacle_candidates.append(entry)
            if index % 64 == 0 or index == len(obstacle_candidates):
                _report_progress(
                    progress,
                    "obstacle_selection",
                    index,
                    len(obstacle_candidates),
                )
        _report_progress(progress, "inline_obstacles", 0, len(inline_obstacle_candidates))
        selected_inline_obstacles = await _run_cpu(
            lambda cancellation: _select_and_rasterize_inline_obstacles(
                tuple(inline_obstacle_candidates),
                world_poses,
                obstacle_envelope,
                rows,
                window,
                raster_budget,
                cancellation,
                self._raster_cache,
            )
        )
        if inline_obstacle_candidates:
            _report_progress(
                progress,
                "inline_obstacles",
                len(inline_obstacle_candidates),
                len(inline_obstacle_candidates),
            )

        selected_obstacles = tuple(
            sorted((*selected_inline_obstacles, *selected_resource_obstacles), key=lambda entry: entry.geometry_id)
        )
        relevant_entries = tuple(sorted((*moving_entries, *selected_obstacles), key=lambda entry: entry.geometry_id))
        if len(relevant_entries) > _MAX_RELEVANT_GEOMETRIES:
            raise _error(
                NavigationWorldErrorCode.COSTMAP_LIMIT,
                f"relevant navigation geometry count {len(relevant_entries)} "
                f"exceeds the limit {_MAX_RELEVANT_GEOMETRIES}",
            )
        relevant_resource_count = sum(entry.resource_id is not None for entry in relevant_entries)
        if relevant_resource_count > _MAX_RESOURCE_COUNT:
            raise _error(
                NavigationWorldErrorCode.COSTMAP_LIMIT,
                f"relevant geometry resource count {relevant_resource_count} exceeds the limit {_MAX_RESOURCE_COUNT}",
            )
        hot_selected_resource_obstacles = tuple(
            entry for entry in selected_resource_obstacles if entry.geometry_id not in cold_selected_ids
        )
        _, hot_obstacle_resource_provenance = await _process_resource_entries(
            capture,
            planning,
            hot_selected_resource_obstacles,
            refs_by_geometry,
            budget=resource_budget,
            payload_cache=self._resource_payloads,
            timeout=resource_timeout_s,
            processor=lambda entry, mesh, cancellation: _rasterize_resource_obstacle(
                entry,
                world_poses[entry.geometry_id],
                mesh,
                obstacle_envelope,
                rows,
                window,
                raster_budget,
                cancellation,
                self._raster_cache,
            ),
            progress_phase="obstacle_resources",
            progress=progress,
        )
        cold_provenance_by_id = {item.geometry_id: item for item in cold_obstacle_provenance}
        selected_cold_resource_provenance = tuple(
            cold_provenance_by_id[entry.geometry_id]
            for entry in selected_resource_obstacles
            if entry.geometry_id in cold_selected_ids
        )
        resource_provenance = tuple(
            sorted(
                (
                    *moving_resource_provenance,
                    *selected_cold_resource_provenance,
                    *hot_obstacle_resource_provenance,
                ),
                key=lambda provenance: provenance.geometry_id,
            )
        )
        transforms = planning.geometry_transforms
        catalog = planning.geometry_catalog
        assert transforms is not None and catalog is not None
        rows = self._raster_cache.finish()
        costmap = NavigationCostmap(
            frame_id=FrameId(transforms.world_frame_id),
            cells=tuple(tuple(row) for row in rows),
            resolution=_RESOLUTION_M,
            origin_x=window.origin_x,
            origin_y=window.origin_y,
            revision=context_revision,
        )
        footprint = MultiPolygonFootprint(tuple(footprint_polygons), revision=context_revision)
        provenance = NavigationWorldProvenance(
            capture_id=planning.capture_id,
            run_id=planning.run_id,
            plan_digest=planning.plan_digest,
            generation=planning.generation,
            sim_tick=transforms.sim_tick,
            scene_sequence=transforms.sequence,
            captured_monotonic_ns=transforms.captured_monotonic_ns,
            world_revision=transforms.world_revision,
            catalog_revision=catalog.catalog_revision,
            geometry_revision=catalog.geometry_revision,
            transform_revision=transforms.transform_revision,
            attachment_revision=transforms.attachment_revision,
            catalog_content_sha256=catalog.content_sha256,
            world_frame_id=transforms.world_frame_id,
            robot_entity_id=robot_entity_id,
            attached_payload_entity_ids=payload_ids,
            context_revision=context_revision,
            base_world=base_world,
            goal_world=goal_world,
            goal_worlds=goal_worlds,
            moving_min_z_m=obstacle_envelope.moving_min_z_m,
            moving_max_z_m=obstacle_envelope.moving_max_z_m,
            vertical_contact_epsilon_m=_VERTICAL_CONTACT_EPSILON_M,
            vertical_upward_allowance_m=_VERTICAL_UPWARD_ALLOWANCE_M,
            geometry_ids=tuple(entry.geometry_id for entry in relevant_entries),
            resources=resource_provenance,
            plugin_instance_id=planning.plugin_instance_id,
            session_id=planning.session_id,
            profile=planning.profile,
            authorization_digest=planning.authorization_digest,
            dependency_scope_universe=planning.dependency_scope_universe,
            provider_id=planning.publication.provider_id,
            world_id=planning.publication.world_id,
            environment_index=planning.publication.environment_index,
        )
        _report_progress(progress, "raster_polygons", raster_budget.polygons, self._projection_budget.max_polygons)
        return NavigationWorld(costmap, footprint, provenance, logical_payloads, logical_witnesses)


__all__ = (
    "NavigationProjectionBudget",
    "NavigationResourceProvenance",
    "NavigationWorld",
    "NavigationWorldBuilder",
    "NavigationWorldError",
    "NavigationWorldErrorCode",
    "NavigationWorldProvenance",
    "NavigationWorldRevalidation",
    "NavigationWorldRevalidationCode",
    "NavigationWorldRevalidationDisposition",
    "WorldSE2",
)
