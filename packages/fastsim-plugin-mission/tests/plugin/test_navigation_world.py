from __future__ import annotations

import asyncio
import hashlib
import math
import struct
from dataclasses import replace
from threading import Event
from types import SimpleNamespace

import pytest
from fastsim.api.geometry import (
    CollisionFilterMetadata,
    GeometryAxisConvention,
    GeometryCatalogEntry,
    GeometryContentProfile,
    GeometryDType,
    GeometryLocalPose,
    GeometryMotionClass,
    GeometryPurpose,
    GeometryRepresentation,
    GeometryResourceReadRequest,
    GeometryResourceReadResult,
    GeometryTransform,
    InlineBox,
    InlineCompound,
    InlineCompoundPart,
    InlineHalfspace,
    InlineSphere,
    MeshResourceSchema,
    SignedGeometryAxis,
)
from fastsim.api.planning import PlanningGeometryResourceRef
from fastsim.api.scene import Pose

import fastsim_plugin_mission.navigation_world as navigation_world_module
from fastsim_plugin_mission.navigation_scale import NavigationEntityScales
from fastsim_plugin_mission.navigation_world import (
    NavigationWorldBuilder,
    NavigationWorldError,
    NavigationWorldErrorCode,
    NavigationWorldRevalidationCode,
    NavigationWorldRevalidationDisposition,
    WorldSE2,
)
from fastsim_plugin_mission.task.unisolver.navigation.types import (
    NavigationDirection,
    NavigationPath,
    NavigationPathValidationRequest,
    NavigationPathValidationResult,
    NavigationPose2D,
)

_RUN_ID = "run-navigation-world"
_PLAN_DIGEST = "a" * 64
_CATALOG_DIGEST = "b" * 64
_GENERATION = 3
_CATALOG_REVISION = 5
_GEOMETRY_REVISION = 7
_WORLD_REVISION = 11
_SIM_TICK = 13
_SEQUENCE = 17
_CAPTURED_NS = 19
_TRANSFORM_REVISION = 23
_ATTACHMENT_REVISION = 29
_WORLD_FRAME = "frame.world"
_ROBOT = "robots.g2"


def _pose(x: float, y: float, z: float, quaternion: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)) -> Pose:
    return Pose(_WORLD_FRAME, (x, y, z), quaternion)


def _filter(layer: str, *collides_with: str) -> CollisionFilterMetadata:
    return CollisionFilterMetadata(layer, tuple(sorted(collides_with)))


async def _wait_for_thread_event(event: Event) -> bool:
    while not event.is_set():
        await asyncio.sleep(0.001)
    return True


def _inline_entry(
    geometry_id: str,
    entity_id: str,
    inline: InlineBox | InlineSphere | InlineCompound | InlineHalfspace,
    collision_filter: CollisionFilterMetadata,
    *,
    purpose: GeometryPurpose = GeometryPurpose.COLLISION,
) -> GeometryCatalogEntry:
    return GeometryCatalogEntry(
        geometry_id=geometry_id,
        entity_id=entity_id,
        link_id=None,
        purpose=purpose,
        representation=(GeometryRepresentation.HALFSPACE if type(inline) is InlineHalfspace else inline.representation),
        local_pose=Pose(f"frame.{geometry_id}", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
        scale_xyz=(1.0, 1.0, 1.0),
        motion_class=GeometryMotionClass.KINEMATIC if entity_id == _ROBOT else GeometryMotionClass.STATIC,
        collision_filter=collision_filter,
        provenance_sha256="c" * 64,
        inline=inline,
    )


class _Descriptor:
    def __init__(
        self,
        ref: PlanningGeometryResourceRef,
        schema: MeshResourceSchema,
        payload: bytes,
        axis_convention: GeometryAxisConvention,
    ) -> None:
        self.run_id = _RUN_ID
        self.plan_digest = _PLAN_DIGEST
        self.generation = _GENERATION
        self.catalog_revision = _CATALOG_REVISION
        self.geometry_revision = _GEOMETRY_REVISION
        self.catalog_content_sha256 = _CATALOG_DIGEST
        self.resource_id = f"resource.{ref.geometry_id}"
        self.geometry_id = ref.geometry_id
        self.representation = ref.representation
        self.format = ref.content_profile
        self.sha256 = ref.sha256
        self.schema = schema
        self.units = "m"
        self.axis_convention = axis_convention
        self.byte_size = len(payload)

    def read_span(self, offset: int, length: int | None = None) -> tuple[int, int]:
        requested = min(17, self.byte_size - offset) if length is None else length
        return offset, requested


class _Resource:
    def __init__(
        self,
        ref: PlanningGeometryResourceRef,
        schema: MeshResourceSchema,
        payload: bytes,
        axis_convention: GeometryAxisConvention,
    ) -> None:
        self.descriptor = _Descriptor(ref, schema, payload, axis_convention)
        self.payload = payload
        self.closed = False
        self.read_calls: list[tuple[int, int]] = []

    def read(self, offset: int, length: int) -> bytes:
        assert not self.closed
        self.read_calls.append((offset, length))
        return self.payload[offset : offset + length]

    def close(self) -> None:
        self.closed = True


class _Batch:
    def __init__(self, resources: tuple[_Resource, ...]) -> None:
        self._resources = resources
        self.descriptors = tuple(resource.descriptor for resource in resources)
        self.closed = False
        for resource in resources:
            resource.closed = False

    def read(self, geometry_id: str, offset: int = 0, length: int | None = None) -> bytes:
        resource = next(item for item in self._resources if item.descriptor.geometry_id == geometry_id)
        span = resource.descriptor.read_span(offset, length)
        return resource.read(*span)

    def read_many(
        self,
        requests: tuple[GeometryResourceReadRequest, ...],
        *,
        max_total_bytes: int,
    ) -> tuple[GeometryResourceReadResult, ...]:
        assert not self.closed
        if type(requests) is not tuple or sum(request.length or 0 for request in requests) > max_total_bytes:
            raise ValueError("invalid batch read request")
        return tuple(
            GeometryResourceReadResult(request, self.read(request.geometry_id, request.offset, request.length))
            for request in requests
        )

    def close(self) -> None:
        if self.closed:
            return
        for resource in self._resources:
            resource.close()
        self.closed = True


def _mesh_entry(
    geometry_id: str,
    entity_id: str,
    vertices: tuple[tuple[float, float, float], ...],
    triangles: tuple[tuple[int, int, int], ...],
    collision_filter: CollisionFilterMetadata,
    *,
    axis_convention: GeometryAxisConvention | None = None,
    scale_xyz: tuple[float, float, float] = (1.0, 1.0, 1.0),
) -> tuple[GeometryCatalogEntry, PlanningGeometryResourceRef, _Resource]:
    vertex_payload = b"".join(struct.pack("<3f", *vertex) for vertex in vertices)
    index_payload = b"".join(struct.pack("<3I", *triangle) for triangle in triangles)
    payload = vertex_payload + index_payload
    sha256 = hashlib.sha256(payload).hexdigest()
    convention = axis_convention or GeometryAxisConvention(
        SignedGeometryAxis.POSITIVE_Z,
        SignedGeometryAxis.POSITIVE_X,
    )
    entry = GeometryCatalogEntry(
        geometry_id=geometry_id,
        entity_id=entity_id,
        link_id=None,
        purpose=GeometryPurpose.COLLISION,
        representation=GeometryRepresentation.TRIANGLE_MESH,
        local_pose=Pose(f"frame.{geometry_id}", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
        scale_xyz=scale_xyz,
        motion_class=GeometryMotionClass.KINEMATIC if entity_id == _ROBOT else GeometryMotionClass.STATIC,
        collision_filter=collision_filter,
        provenance_sha256="d" * 64,
        resource_id=f"resource.{geometry_id}",
        sha256=sha256,
        content_profile=GeometryContentProfile.MESH_RAW_LE_V1,
    )
    ref = PlanningGeometryResourceRef(
        resource_ref_id=f"ref.{geometry_id}",
        geometry_id=geometry_id,
        representation=GeometryRepresentation.TRIANGLE_MESH,
        content_profile=GeometryContentProfile.MESH_RAW_LE_V1,
        sha256=sha256,
        catalog_revision=_CATALOG_REVISION,
        geometry_revision=_GEOMETRY_REVISION,
    )
    schema = MeshResourceSchema(
        GeometryDType.FLOAT32,
        (len(vertices), 3),
        GeometryDType.UINT32,
        (len(triangles), 3),
    )
    return entry, ref, _Resource(ref, schema, payload, convention)


class _Capture:
    def __init__(self, planning: SimpleNamespace, resources: dict[str, _Resource] | None = None) -> None:
        self.view = SimpleNamespace(planning=planning)
        self.planning = planning
        self.closed = False
        self.resources = resources or {}
        self.resolve_calls: list[str] = []
        self.batch_resolve_calls: list[tuple[str, ...]] = []
        self.expires_at_monotonic_ns = 2**63 - 1
        self.projection_capabilities = SimpleNamespace()

    async def resolve(self, ref: PlanningGeometryResourceRef, *, timeout: float | None = None) -> _Resource:
        assert timeout is None or timeout > 0.0
        assert not self.closed
        self.resolve_calls.append(ref.geometry_id)
        return self.resources[ref.geometry_id]

    async def resolve_many(
        self,
        refs: tuple[PlanningGeometryResourceRef, ...] | None = None,
        *,
        timeout: float | None = None,
    ) -> _Batch:
        assert timeout is None or timeout > 0.0
        assert not self.closed
        selected = tuple(self.resources) if refs is None else tuple(ref.geometry_id for ref in refs)
        self.resolve_calls.extend(selected)
        self.batch_resolve_calls.append(selected)
        return _Batch(tuple(self.resources[geometry_id] for geometry_id in selected))

    async def close(self) -> None:
        self.closed = True

    async def __aenter__(self):
        return self

    async def __aexit__(self, _exc_type, _exc, _traceback) -> None:
        await self.close()


class _SingleResourceCapture:
    """Complete legacy capture shape without the additive batch extension."""

    def __init__(self, planning: SimpleNamespace, resources: dict[str, _Resource]) -> None:
        self.view = SimpleNamespace(planning=planning)
        self.planning = planning
        self.closed = False
        self.resources = resources
        self.resolve_calls: list[str] = []
        self.expires_at_monotonic_ns = 2**63 - 1
        self.projection_capabilities = SimpleNamespace()

    async def resolve(self, ref: PlanningGeometryResourceRef, *, timeout: float | None = None) -> _Resource:
        assert timeout is None or timeout > 0.0
        self.resolve_calls.append(ref.geometry_id)
        return self.resources[ref.geometry_id]

    async def close(self) -> None:
        self.closed = True

    async def __aenter__(self):
        return self

    async def __aexit__(self, _exc_type, _exc, _traceback) -> None:
        await self.close()


def _planning(
    entries_and_poses: tuple[tuple[GeometryCatalogEntry, Pose], ...],
    *,
    refs: tuple[PlanningGeometryResourceRef, ...] = (),
    attachments: tuple[object, ...] = (),
) -> SimpleNamespace:
    ordered = tuple(sorted(entries_and_poses, key=lambda item: item[0].geometry_id))
    entries = tuple(item[0] for item in ordered)
    transforms = tuple(GeometryTransform(entry.geometry_id, pose) for entry, pose in ordered)
    catalog = SimpleNamespace(
        run_id=_RUN_ID,
        plan_digest=_PLAN_DIGEST,
        generation=_GENERATION,
        world_revision=_WORLD_REVISION,
        catalog_revision=_CATALOG_REVISION,
        geometry_revision=_GEOMETRY_REVISION,
        content_sha256=_CATALOG_DIGEST,
        entries=entries,
    )
    geometry_transforms = SimpleNamespace(
        run_id=_RUN_ID,
        generation=_GENERATION,
        sim_tick=_SIM_TICK,
        sim_time_s=0.13,
        sequence=_SEQUENCE,
        captured_monotonic_ns=_CAPTURED_NS,
        world_revision=_WORLD_REVISION,
        catalog_revision=_CATALOG_REVISION,
        geometry_revision=_GEOMETRY_REVISION,
        catalog_content_sha256=_CATALOG_DIGEST,
        transform_revision=_TRANSFORM_REVISION,
        attachment_revision=_ATTACHMENT_REVISION,
        world_frame_id=_WORLD_FRAME,
        transforms=transforms,
        attachments=attachments,
    )
    return SimpleNamespace(
        schema_version="fastsim-planning-capture/1",
        object_angular_tolerances=(),
        profile="collision-aware",
        capture_id="capture-navigation-world",
        run_id=_RUN_ID,
        plan_digest=_PLAN_DIGEST,
        generation=_GENERATION,
        plugin_instance_id="plugin.mission",
        session_id="session.mission",
        authorization_digest="e" * 64,
        dependency_scope_universe=("geometry",),
        publication=SimpleNamespace(
            provider_id="provider.isaaclab",
            world_id="world.scene005",
            environment_index=0,
            raw_sequence=_SEQUENCE,
            sim_tick=_SIM_TICK,
            publication_sha256="f" * 64,
        ),
        scene_state=SimpleNamespace(
            run_id=_RUN_ID,
            generation=_GENERATION,
            sim_tick=_SIM_TICK,
            sim_time_s=0.13,
            sequence=_SEQUENCE,
            captured_monotonic_ns=_CAPTURED_NS,
            world_revision=_WORLD_REVISION,
            attachment_revision=_ATTACHMENT_REVISION,
        ),
        frame_transforms=(),
        geometry_catalog=catalog,
        geometry_transforms=geometry_transforms,
        geometry_resources=refs,
    )


def _publish_parent_world_poses(
    planning: SimpleNamespace,
    entries_and_poses: tuple[tuple[GeometryCatalogEntry, Pose], ...],
) -> None:
    planning.frame_transforms = tuple(
        SimpleNamespace(
            target_frame=_WORLD_FRAME,
            source_frame=entry.local_pose.frame_id,
            target_T_source=pose,
        )
        for entry, pose in entries_and_poses
    )


def _cell(costmap, x: float, y: float) -> int:
    column = math.floor((x - costmap.origin_x) / costmap.resolution)
    row = math.floor((y - costmap.origin_y) / costmap.resolution)
    return costmap.cells[row][column]


def _revalidation_path(world) -> NavigationPath:
    frame_id = world.costmap.frame_id
    start = world.provenance.base_world
    goal = world.provenance.goal_world
    poses = (
        NavigationPose2D(frame_id, start.x_m, start.y_m, start.yaw_rad),
        NavigationPose2D(frame_id, goal.x_m, goal.y_m, goal.yaw_rad),
    )
    return NavigationPath(
        poses=poses,
        directions=(NavigationDirection.FORWARD, NavigationDirection.FORWARD),
        map_revision=world.costmap.revision,
        robot_revision=world.footprint.revision,
        goal_revision=1,
    )


def _revalidate(
    builder: NavigationWorldBuilder,
    world,
    planned: SimpleNamespace,
    fresh: SimpleNamespace,
    *,
    base_world: WorldSE2,
    goal_world: WorldSE2,
    path: NavigationPath | None = None,
    validate_path=None,
    resources: dict[str, _Resource] | None = None,
):
    async def colliding(request: NavigationPathValidationRequest) -> NavigationPathValidationResult:
        return NavigationPathValidationResult(True, False, 254, request.costmap.revision)

    return asyncio.run(
        builder.revalidate(
            world,
            planned,
            _Capture(fresh, resources),
            base_world=base_world,
            goal_world=goal_world,
            path=_revalidation_path(world) if path is None else path,
            validate_path=colliding if validate_path is None else validate_path,
        )
    )


def _advance_planning_envelope(planning: SimpleNamespace) -> SimpleNamespace:
    planning.capture_id = "capture-navigation-world-fresh"
    planning.publication.raw_sequence += 1
    planning.publication.sim_tick += 1
    planning.publication.publication_sha256 = "1" * 64
    # a19 reuses the immutable geometry catalog across dynamic publications;
    # its world_revision may therefore lag the current transforms/scene tick.
    planning.geometry_transforms.sim_tick += 1
    planning.geometry_transforms.sim_time_s += 0.01
    planning.geometry_transforms.sequence += 1
    planning.geometry_transforms.captured_monotonic_ns += 1
    planning.geometry_transforms.world_revision += 1
    planning.geometry_transforms.transform_revision += 1
    planning.scene_state.sim_tick += 1
    planning.scene_state.sim_time_s += 0.01
    planning.scene_state.sequence += 1
    planning.scene_state.captured_monotonic_ns += 1
    planning.scene_state.world_revision += 1
    return planning


def test_revalidate_accepts_a19_publication_with_reused_structural_geometry_catalog() -> None:
    builder, world, planned, robot, near, far = _built_inline_revalidation_world()
    fresh = _advance_planning_envelope(
        _planning(
            (
                (robot, _pose(0.0, 0.0, 0.3)),
                (near, _pose(1.0, 0.0, 0.25)),
                (far, _pose(100.0, 100.0, 0.25)),
            )
        )
    )

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
    )

    assert fresh.geometry_catalog.world_revision == _WORLD_REVISION
    assert fresh.geometry_transforms.world_revision == _WORLD_REVISION + 1
    assert fresh.scene_state.world_revision == fresh.geometry_transforms.world_revision
    assert outcome.disposition is NavigationWorldRevalidationDisposition.CURRENT
    assert outcome.code is NavigationWorldRevalidationCode.CURRENT


def test_revalidate_detects_static_obstacle_entering_shifted_moving_height() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter)
    obstacle = _inline_entry(
        "geometry.obstacle.height_boundary",
        "objects.height_boundary",
        InlineBox((0.1, 0.1, 0.002)),
        world_filter,
    )
    planned = _planning(
        (
            (robot, _pose(0.0, 0.0, 0.3)),
            (obstacle, _pose(1.0, 0.0, 0.651)),
        )
    )
    builder = NavigationWorldBuilder()
    world = asyncio.run(
        builder.build(
            _Capture(planned),
            planned,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=96,
        )
    )
    fresh = _advance_planning_envelope(
        _planning(
            (
                (robot, _pose(0.0, 0.0, 0.304)),
                (obstacle, _pose(1.0, 0.0, 0.651)),
            )
        )
    )

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
    )

    assert obstacle.geometry_id not in world.provenance.geometry_ids
    assert outcome.disposition is NavigationWorldRevalidationDisposition.STALE
    assert outcome.code is NavigationWorldRevalidationCode.OBSTACLE_GEOMETRY_CHANGED


def _built_inline_revalidation_world():
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter)
    near = _inline_entry("geometry.obstacle.near", "objects.near", InlineSphere(0.2), world_filter)
    far = _inline_entry("geometry.obstacle.far", "objects.far", InlineSphere(0.2), world_filter)
    planned = _planning(
        (
            (robot, _pose(0.0, 0.0, 0.3)),
            (near, _pose(1.0, 0.0, 0.25)),
            (far, _pose(100.0, 100.0, 0.25)),
        )
    )
    builder = NavigationWorldBuilder()
    world = asyncio.run(
        builder.build(
            _Capture(planned),
            planned,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=97,
        )
    )
    return builder, world, planned, robot, near, far


def test_live_primitives_respect_filters_and_move_target_payload_into_footprint() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    isolated_filter = _filter("layer.isolated", "layer.isolated")
    entries = (
        (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.35)),
        (
            _inline_entry("geometry.payload", "objects.dish", InlineBox((0.2, 0.2, 0.2)), robot_filter),
            _pose(0.6, 0.0, 0.3),
        ),
        (_inline_entry("geometry.floor", "environment.floor", InlineHalfspace(), world_filter), _pose(0.0, 0.0, 0.0)),
        (
            _inline_entry("geometry.wall", "environment.wall", InlineBox((0.1, 1.0, 1.0)), world_filter),
            _pose(1.0, 0.0, 0.5),
        ),
        (
            _inline_entry("geometry.ignored", "objects.ignored", InlineBox((0.4, 0.4, 0.4)), isolated_filter),
            _pose(-1.0, 0.0, 0.2),
        ),
        (
            _inline_entry("geometry.other_robot", "robots.other", InlineSphere(0.2), world_filter),
            _pose(-1.0, 1.0, 0.25),
        ),
        (
            _inline_entry("geometry.other_payload", "objects.other_payload", InlineSphere(0.15), world_filter),
            _pose(-0.6, 1.0, 0.2),
        ),
    )
    attachments = (
        SimpleNamespace(
            parent_entity_id=_ROBOT,
            child_entity_id="objects.dish",
            geometry_ids=("geometry.payload",),
        ),
        SimpleNamespace(
            parent_entity_id="robots.other",
            child_entity_id="objects.other_payload",
            geometry_ids=("geometry.other_payload",),
        ),
    )
    planning = _planning(entries, attachments=attachments)
    capture = _Capture(planning)

    world = asyncio.run(
        NavigationWorldBuilder().build(
            capture,
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=31,
        )
    )

    assert world.costmap.resolution == 0.05
    assert world.costmap.revision == 31
    assert set(value for row in world.costmap.cells for value in row) <= {0, 254}
    assert _cell(world.costmap, 1.0, 0.0) == 254
    assert _cell(world.costmap, 0.0, 0.0) == 0
    assert _cell(world.costmap, 0.6, 0.0) == 0
    assert _cell(world.costmap, -1.0, 0.0) == 0
    assert _cell(world.costmap, -1.0, 1.0) == 254
    assert _cell(world.costmap, -0.6, 1.0) == 254
    assert len(world.footprint.polygons) == 2
    assert max(point[0] for polygon in world.footprint.polygons for point in polygon) > 0.69
    assert world.footprint.revision == 31
    assert world.provenance.attached_payload_entity_ids == ("objects.dish",)
    assert world.provenance.scene_sequence == _SEQUENCE
    assert world.provenance.transform_revision == _TRANSFORM_REVISION
    assert world.provenance.base_world == WorldSE2(0.0, 0.0, 0.0)


def test_moving_collision_height_filters_floor_and_overhead_without_authored_floor() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    half_sqrt_two = math.sqrt(0.5)
    robot = _inline_entry(
        "geometry.robot",
        _ROBOT,
        InlineBox((1.0, 0.4, 0.4)),
        robot_filter,
    )
    payload = _inline_entry(
        "geometry.payload",
        "objects.payload",
        InlineSphere(0.1),
        robot_filter,
    )
    compound = InlineCompound(
        (
            InlineCompoundPart(
                "support",
                GeometryLocalPose((0.0, 0.0, -0.1), (0.0, 0.0, 0.0, 1.0)),
                (1.0, 1.0, 1.0),
                InlineBox((4.0, 4.0, 0.2)),
            ),
            InlineCompoundPart(
                "wall",
                GeometryLocalPose((-1.0, 0.0, 0.5), (0.0, 0.0, 0.0, 1.0)),
                (1.0, 1.0, 1.0),
                InlineBox((0.1, 0.4, 1.0)),
            ),
        )
    )
    entries = (
        # Rotating local X onto world Z makes the robot's real height [0, 1].
        (robot, _pose(0.0, 0.0, 0.5, (0.0, half_sqrt_two, 0.0, half_sqrt_two))),
        # The attached payload raises the complete moving maximum to 1.25 m.
        (payload, _pose(0.6, 0.0, 1.15)),
        (
            _inline_entry("geometry.floor.halfspace", "environment.floor", InlineHalfspace(), world_filter),
            _pose(0.0, 0.0, 0.0),
        ),
        (
            _inline_entry("geometry.floor.box", "environment.floor_box", InlineBox((4.0, 4.0, 0.2)), world_filter),
            _pose(0.0, 0.0, -0.1),
        ),
        (
            _inline_entry("geometry.compound", "environment.compound", compound, world_filter),
            _pose(0.0, 0.0, 0.0),
        ),
        (
            _inline_entry("geometry.wall", "environment.wall", InlineBox((0.1, 0.4, 1.0)), world_filter),
            _pose(1.0, 0.0, 0.5),
        ),
        (
            _inline_entry(
                "geometry.near_overhead",
                "environment.near_overhead",
                InlineBox((0.1, 0.1, 0.1)),
                world_filter,
            ),
            _pose(-1.5, 0.0, 1.28),
        ),
        (
            _inline_entry(
                "geometry.high_overhead",
                "environment.high_overhead",
                InlineBox((0.1, 0.1, 0.1)),
                world_filter,
            ),
            _pose(1.5, 0.0, 1.36),
        ),
        (
            _inline_entry("geometry.ceiling.halfspace", "environment.ceiling", InlineHalfspace(), world_filter),
            _pose(0.0, 0.0, 1.31, (1.0, 0.0, 0.0, 0.0)),
        ),
    )
    planning = _planning(
        entries,
        attachments=(
            SimpleNamespace(
                parent_entity_id=_ROBOT,
                child_entity_id="objects.payload",
                geometry_ids=(payload.geometry_id,),
            ),
        ),
    )

    world = asyncio.run(
        NavigationWorldBuilder().build(
            _Capture(planning),
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=32,
        )
    )

    assert world.provenance.moving_min_z_m == pytest.approx(0.0, abs=1.0e-12)
    assert world.provenance.moving_max_z_m == pytest.approx(1.25)
    assert world.provenance.vertical_contact_epsilon_m == pytest.approx(1.0e-4)
    assert world.provenance.vertical_upward_allowance_m == pytest.approx(0.05)
    assert _cell(world.costmap, 1.0, 0.0) == 254
    assert _cell(world.costmap, -1.0, 0.0) == 254
    assert _cell(world.costmap, -1.5, 0.0) == 254
    assert _cell(world.costmap, 1.5, 0.0) == 0
    assert _cell(world.costmap, 0.0, 1.5) == 0
    assert "geometry.floor.halfspace" not in world.provenance.geometry_ids
    assert "geometry.floor.box" not in world.provenance.geometry_ids
    assert "geometry.high_overhead" not in world.provenance.geometry_ids
    assert "geometry.ceiling.halfspace" not in world.provenance.geometry_ids


def test_halfspace_intersecting_moving_collision_height_fails_closed() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    planning = _planning(
        (
            (
                _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter),
                _pose(0.0, 0.0, 0.3),
            ),
            (
                _inline_entry("geometry.halfspace", "environment.halfspace", InlineHalfspace(), world_filter),
                _pose(0.0, 0.0, 0.2),
            ),
        )
    )

    with pytest.raises(NavigationWorldError) as raised:
        asyncio.run(
            NavigationWorldBuilder().build(
                _Capture(planning),
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(1.0, 0.0, 0.0),
                context_revision=33,
            )
        )

    assert raised.value.code is NavigationWorldErrorCode.UNSUPPORTED_GEOMETRY
    assert raised.value.geometry_id == "geometry.halfspace"


def test_mixed_environment_mesh_keeps_only_triangles_crossing_moving_height_and_normalizes_basis() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    convention = GeometryAxisConvention(
        SignedGeometryAxis.POSITIVE_Z,
        SignedGeometryAxis.POSITIVE_Y,
    )

    def resource_coordinates(point: tuple[float, float, float]) -> tuple[float, float, float]:
        # For +Y forward and +Z up, canonical (x, y, z) is raw (-y, x, z).
        return -point[1], point[0], point[2]

    robot_vertices = tuple(
        resource_coordinates(point)
        for point in ((-0.25, -0.2, 0.1), (0.25, -0.2, 0.1), (0.25, 0.2, 0.1), (-0.25, 0.2, 0.1))
    )
    robot_entry, robot_ref, robot_resource = _mesh_entry(
        "geometry.robot.mesh",
        _ROBOT,
        robot_vertices,
        ((0, 1, 2), (0, 2, 3)),
        robot_filter,
        axis_convention=convention,
    )
    canonical_environment_vertices = (
        (-1.5, -1.5, 0.0),
        (2.5, -1.5, 0.0),
        (2.5, 1.5, 0.0),
        (-1.5, 1.5, 0.0),
        (1.0, -0.4, 0.0),
        (1.0, 0.4, 0.0),
        (1.0, 0.4, 1.0),
        (1.0, -0.4, 1.0),
        (1.4, -0.2, 0.2),
        (1.6, -0.2, 0.2),
        (1.6, 0.2, 0.2),
        (1.4, 0.2, 0.2),
    )
    environment_entry, environment_ref, environment_resource = _mesh_entry(
        "geometry.environment.mesh",
        "environment.scene005",
        tuple(resource_coordinates(point) for point in canonical_environment_vertices),
        ((0, 1, 2), (0, 2, 3), (4, 5, 6), (4, 6, 7), (8, 9, 10), (8, 10, 11)),
        world_filter,
        axis_convention=convention,
    )
    planning = _planning(
        (
            (robot_entry, _pose(0.0, 0.0, 0.0)),
            (environment_entry, _pose(0.0, 0.0, 0.0)),
        ),
        refs=tuple(sorted((robot_ref, environment_ref), key=lambda ref: ref.resource_ref_id)),
    )
    capture = _Capture(
        planning,
        {
            robot_entry.geometry_id: robot_resource,
            environment_entry.geometry_id: environment_resource,
        },
    )

    world = asyncio.run(
        NavigationWorldBuilder().build(
            capture,
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=37,
        )
    )

    assert capture.resolve_calls == [
        "geometry.robot.mesh",
        "geometry.environment.mesh",
    ]
    assert robot_resource.closed and environment_resource.closed
    assert _cell(world.costmap, 1.0, 0.0) == 254, "a wall crossing the moving height must remain occupied"
    assert _cell(world.costmap, 0.0, 1.0) == 0, "supporting floor triangles must not fill the map"
    assert _cell(world.costmap, 1.5, 0.0) == 0, "mesh triangles above the moving height must be ignored"
    footprint = world.footprint.polygons[0]
    assert min(point[0] for point in footprint) == pytest.approx(-0.255)
    assert max(point[0] for point in footprint) == pytest.approx(0.255)
    assert min(point[1] for point in footprint) == pytest.approx(-0.205)
    assert max(point[1] for point in footprint) == pytest.approx(0.205)
    assert len(world.provenance.resources) == 2


def test_catalog_effective_scales_shrink_resource_obstacles_without_locked_scale_reapplication() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    dish, dish_ref, dish_resource = _mesh_entry(
        "geometry.dish.mesh",
        "objects.dish_a",
        ((-0.5, -0.5, 0.0), (0.5, -0.5, 0.5), (0.0, 0.5, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    fork, fork_ref, fork_resource = _mesh_entry(
        "geometry.fork.mesh",
        "objects.fork_a",
        ((-0.5, -0.5, 0.0), (0.5, -0.5, 0.5), (0.0, 0.5, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    dish = replace(dish, scale_xyz=(0.1, 0.1, 0.1))
    fork = replace(fork, scale_xyz=(0.12, 0.12, 0.12))
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter)
    planning = _planning(
        (
            (robot, _pose(0.0, 0.0, 0.3)),
            (dish, _pose(1.0, 0.0, 0.0)),
            (fork, _pose(1.5, 0.0, 0.0)),
        ),
        refs=(dish_ref, fork_ref),
    )
    capture = _Capture(
        planning,
        {dish.geometry_id: dish_resource, fork.geometry_id: fork_resource},
    )

    world = asyncio.run(
        NavigationWorldBuilder(NavigationEntityScales({"objects.dish_a": 0.1, "objects.fork_a": 0.12})).build(
            capture,
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=38,
        )
    )

    assert capture.resolve_calls == [dish.geometry_id, fork.geometry_id]
    assert _cell(world.costmap, 1.0, 0.0) == 254
    assert _cell(world.costmap, 1.5, 0.0) == 254
    assert _cell(world.costmap, 1.3, 0.0) == 0
    assert _cell(world.costmap, 1.75, 0.0) == 0


@pytest.mark.parametrize(
    ("entity_id", "locked_scenario_scale"),
    (("objects.mug", 0.1), ("objects.coffee_machine", 1.5)),
)
def test_effective_projection_preserves_catalog_scale_pose_without_squaring_scenario_scale(
    entity_id: str,
    locked_scenario_scale: float,
) -> None:
    world_filter = _filter("layer.world", "layer.robot")
    entry, _, _ = _mesh_entry(
        f"geometry.{entity_id.removeprefix('objects.')}.offset",
        entity_id,
        ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 1.0)),
        ((0, 1, 2),),
        world_filter,
        scale_xyz=(locked_scenario_scale, locked_scenario_scale, locked_scenario_scale),
    )
    entry = replace(
        entry,
        local_pose=Pose(
            entry.local_pose.frame_id,
            (locked_scenario_scale, 2.0, 3.0),
            (0.0, 0.0, math.sin(0.1), math.cos(0.1)),
        ),
    )
    parent_world = _pose(10.0, 0.0, 0.0)
    captured_pose = navigation_world_module._compose_pose(
        parent_world,
        entry.local_pose.xyz_m,
        entry.local_pose.quat_xyzw,
    )
    planning = _planning(((entry, captured_pose),))
    entries = (entry,)
    poses = {entry.geometry_id: captured_pose}

    effective_entries, effective_poses = navigation_world_module._effective_geometry_projection(
        planning,
        entries,
        poses,
        NavigationEntityScales({entry.entity_id: locked_scenario_scale}),
    )

    assert effective_entries is entries
    assert effective_poses is poses
    assert effective_entries[0].scale_xyz[0] == pytest.approx(locked_scenario_scale)
    assert effective_entries[0].scale_xyz[0] != pytest.approx(locked_scenario_scale**2)
    assert effective_entries[0].local_pose is entry.local_pose
    assert effective_poses[entry.geometry_id] is captured_pose


def test_identity_entity_scale_preserves_validated_entries_and_world_poses() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    robot = _inline_entry("geometry.robot.identity", _ROBOT, InlineSphere(0.3), robot_filter)
    entries = (robot,)
    poses = {robot.geometry_id: _pose(0.0, 0.0, 0.3)}
    planning = _planning(((robot, poses[robot.geometry_id]),))

    effective_entries, effective_poses = navigation_world_module._effective_geometry_projection(
        planning,
        entries,
        poses,
        NavigationEntityScales({}),
    )

    assert effective_entries is entries
    assert effective_poses is poses


def test_compound_effective_scale_applies_to_part_offset_projection_height_and_radius() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    compound = _inline_entry(
        "geometry.robot.compound.scaled",
        _ROBOT,
        InlineCompound(
            (
                InlineCompoundPart(
                    "part.offset",
                    GeometryLocalPose((1.0, 1.0, 1.0), (0.0, 0.0, 0.0, 1.0)),
                    (1.0, 1.0, 1.0),
                    InlineSphere(0.1),
                ),
            )
        ),
        robot_filter,
    )
    compound = replace(compound, scale_xyz=(2.0, 0.5, 3.0))
    pose = _pose(0.0, 0.0, 0.0)

    polygons = navigation_world_module._entry_projection(
        compound,
        pose,
        None,
        footprint=True,
    )
    center_x = sum(point[0] for point in polygons[0]) / len(polygons[0])
    center_y = sum(point[1] for point in polygons[0]) / len(polygons[0])
    minimum_z, maximum_z = navigation_world_module._entry_world_z_bounds(compound, pose, {})
    radius = navigation_world_module._entry_local_radius(compound, {})

    assert center_x == pytest.approx(2.0)
    assert center_y == pytest.approx(0.5)
    assert minimum_z == pytest.approx(2.7)
    assert maximum_z == pytest.approx(3.3)
    assert radius == pytest.approx(math.sqrt(2.0**2 + 0.5**2 + 3.0**2) + 0.3)


def test_attachment_with_partial_collision_geometry_fails_closed() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    entries = (
        (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
        (
            _inline_entry("geometry.payload.first", "objects.payload", InlineSphere(0.1), robot_filter),
            _pose(0.4, 0.0, 0.2),
        ),
        (
            _inline_entry("geometry.payload.second", "objects.payload", InlineSphere(0.1), robot_filter),
            _pose(0.6, 0.0, 0.2),
        ),
    )
    planning = _planning(
        entries,
        attachments=(
            SimpleNamespace(
                parent_entity_id=_ROBOT,
                child_entity_id="objects.payload",
                geometry_ids=("geometry.payload.first",),
            ),
        ),
    )
    capture = _Capture(planning)

    with pytest.raises(NavigationWorldError) as raised:
        asyncio.run(
            NavigationWorldBuilder().build(
                capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(1.0, 0.0, 0.0),
                context_revision=1,
            )
        )

    assert raised.value.code is NavigationWorldErrorCode.CAPTURE_INCOMPLETE
    assert raised.value.entity_id == "objects.payload"


def test_context_revision_is_strictly_monotonic_and_preserves_capture_revision_evidence() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    planning = _planning(
        ((_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),)
    )
    capture = _Capture(planning)
    builder = NavigationWorldBuilder()
    first = asyncio.run(
        builder.build(
            capture,
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(1.0, 0.0, 0.0),
            context_revision=101,
        )
    )

    assert first.costmap.revision == 101
    assert first.provenance.context_revision == 101
    assert first.provenance.scene_sequence == _SEQUENCE
    assert first.provenance.world_revision == _WORLD_REVISION
    with pytest.raises(NavigationWorldError) as raised:
        asyncio.run(
            builder.build(
                capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(2.0, 0.0, 0.0),
                context_revision=101,
            )
        )
    assert raised.value.code is NavigationWorldErrorCode.REVISION_REGRESSION


def test_revalidate_ignores_far_geometry_and_unrelated_attachment_revision_changes() -> None:
    builder, world, planned, robot, near, far = _built_inline_revalidation_world()
    fresh = _planning(
        (
            (robot, _pose(0.0, 0.0, 0.3)),
            (near, _pose(1.0, 0.0, 0.25)),
            (far, _pose(101.0, 99.0, 0.25)),
        ),
        attachments=(
            SimpleNamespace(
                attachment_id="attachment.unrelated",
                parent_entity_id="robots.other",
                child_entity_id="objects.far",
                geometry_ids=(far.geometry_id,),
            ),
        ),
    )
    _advance_planning_envelope(fresh)
    fresh.geometry_transforms.attachment_revision += 1
    fresh.scene_state.attachment_revision += 1

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
    )

    assert outcome.disposition is NavigationWorldRevalidationDisposition.CURRENT
    assert outcome.code is NavigationWorldRevalidationCode.CURRENT
    assert outcome.is_current


def test_revalidate_compares_moving_geometry_in_authored_submission_base_frame() -> None:
    builder, world, planned, robot, near, far = _built_inline_revalidation_world()
    base_x = 0.003
    base_y = -0.002
    base_yaw = 0.01
    fresh = _advance_planning_envelope(
        _planning(
            (
                (
                    robot,
                    _pose(
                        base_x,
                        base_y,
                        0.3,
                        (0.0, 0.0, math.sin(base_yaw * 0.5), math.cos(base_yaw * 0.5)),
                    ),
                ),
                (near, _pose(1.0, 0.0, 0.25)),
                (far, _pose(100.0, 100.0, 0.25)),
            )
        )
    )

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(base_x, base_y, base_yaw),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
    )

    assert outcome.is_current


def test_revalidate_rotates_offset_collider_into_authored_submission_base_frame() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    robot = _inline_entry("geometry.robot.offset", _ROBOT, InlineSphere(0.1), robot_filter)
    planned = _planning(((robot, _pose(0.4, 0.0, 0.3)),))
    builder = NavigationWorldBuilder()
    world = asyncio.run(
        builder.build(
            _Capture(planned),
            planned,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=970,
        )
    )
    base = WorldSE2(1.0, 2.0, 0.2)
    fresh = _advance_planning_envelope(
        _planning(
            (
                (
                    robot,
                    _pose(
                        base.x_m + 0.4 * math.cos(base.yaw_rad),
                        base.y_m + 0.4 * math.sin(base.yaw_rad),
                        0.3,
                        (
                            0.0,
                            0.0,
                            math.sin(base.yaw_rad * 0.5),
                            math.cos(base.yaw_rad * 0.5),
                        ),
                    ),
                ),
            )
        )
    )

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=base,
        goal_world=WorldSE2(2.0, 0.0, 0.0),
    )

    assert outcome.is_current


def test_revalidate_accepts_moving_collider_motion_covered_by_inflated_footprint() -> None:
    builder, world, planned, robot, near, far = _built_inline_revalidation_world()
    angle = 0.001017
    fresh = _advance_planning_envelope(
        _planning(
            (
                (
                    robot,
                    _pose(
                        0.000218,
                        0.0,
                        0.3,
                        (0.0, 0.0, math.sin(angle * 0.5), math.cos(angle * 0.5)),
                    ),
                ),
                (near, _pose(1.0, 0.0, 0.25)),
                (far, _pose(100.0, 100.0, 0.25)),
            )
        )
    )

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
    )

    assert (
        navigation_world_module._pose_point_displacement_bound(
            robot,
            planned.geometry_transforms.transforms[2].world_pose,
            fresh.geometry_transforms.transforms[2].world_pose,
            {},
        )
        < navigation_world_module._FOOTPRINT_MOTION_MARGIN_M
    )
    assert outcome.is_current


def test_revalidate_rebuilds_when_moving_collider_exceeds_footprint_margin() -> None:
    builder, world, planned, robot, near, far = _built_inline_revalidation_world()
    fresh = _advance_planning_envelope(
        _planning(
            (
                (robot, _pose(0.005001, 0.0, 0.3)),
                (near, _pose(1.0, 0.0, 0.25)),
                (far, _pose(100.0, 100.0, 0.25)),
            )
        )
    )

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
    )

    assert outcome.disposition is NavigationWorldRevalidationDisposition.STALE
    assert outcome.code is NavigationWorldRevalidationCode.ROBOT_GEOMETRY_CHANGED


def test_revalidate_accounts_for_compound_long_lever_under_small_rotation() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    robot = _inline_entry(
        "geometry.robot.compound",
        _ROBOT,
        InlineCompound(
            (
                InlineCompoundPart(
                    "part.long_lever",
                    GeometryLocalPose((5.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
                    (1.0, 1.0, 1.0),
                    InlineSphere(0.1),
                ),
            )
        ),
        robot_filter,
    )
    planned = _planning(((robot, _pose(0.0, 0.0, 0.3)),))
    builder = NavigationWorldBuilder()
    world = asyncio.run(
        builder.build(
            _Capture(planned),
            planned,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=971,
        )
    )
    angle = 0.001
    fresh = _advance_planning_envelope(
        _planning(
            (
                (
                    robot,
                    _pose(
                        0.0,
                        0.0,
                        0.3,
                        (0.0, 0.0, math.sin(angle * 0.5), math.cos(angle * 0.5)),
                    ),
                ),
            )
        )
    )

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
    )

    assert navigation_world_module._entry_local_radius(robot, {}) == pytest.approx(5.1)
    assert outcome.disposition is NavigationWorldRevalidationDisposition.STALE
    assert outcome.code is NavigationWorldRevalidationCode.ROBOT_GEOMETRY_CHANGED


def test_revalidate_resource_radius_uses_capture_verified_scaled_mesh_bounds() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    robot, robot_ref, robot_resource = _mesh_entry(
        "geometry.robot.mesh.no_bounds",
        _ROBOT,
        ((-0.2, -0.1, 0.0), (0.2, -0.1, 0.0), (0.0, 0.1, 0.2)),
        ((0, 1, 2),),
        robot_filter,
        scale_xyz=(2.0, 0.5, 3.0),
    )

    planned = _planning(((robot, _pose(0.0, 0.0, 0.0)),), refs=(robot_ref,))
    capture = _Capture(planned, {robot.geometry_id: robot_resource})
    builder = NavigationWorldBuilder()
    world = asyncio.run(
        builder.build(
            capture,
            planned,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(1.0, 0.0, 0.0),
            context_revision=972,
        )
    )
    fresh = _advance_planning_envelope(_planning(((robot, _pose(0.0001, 0.0, 0.0)),), refs=(robot_ref,)))

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(1.0, 0.0, 0.0),
    )

    assert navigation_world_module._entry_local_radius(robot, builder._resource_metadata) == pytest.approx(
        math.sqrt(0.5225)
    )
    assert capture.resolve_calls == [robot.geometry_id]
    assert outcome.disposition is NavigationWorldRevalidationDisposition.CURRENT
    assert outcome.code is NavigationWorldRevalidationCode.CURRENT


@pytest.mark.parametrize(
    ("change", "expected_code"),
    (
        ("near_obstacle", NavigationWorldRevalidationCode.OBSTACLE_GEOMETRY_CHANGED),
        ("near_obstacle_sub_tolerance", NavigationWorldRevalidationCode.OBSTACLE_GEOMETRY_CHANGED),
        ("far_obstacle_enters", NavigationWorldRevalidationCode.OBSTACLE_GEOMETRY_CHANGED),
        ("robot", NavigationWorldRevalidationCode.ROBOT_GEOMETRY_CHANGED),
        ("base_without_fresh_geometry", NavigationWorldRevalidationCode.ROBOT_GEOMETRY_CHANGED),
    ),
)
def test_revalidate_requires_rebuild_for_navigation_relevant_changes(change: str, expected_code) -> None:
    builder, world, planned, robot, near, far = _built_inline_revalidation_world()
    fresh = _planning(
        (
            (robot, _pose(0.01 if change == "robot" else 0.0, 0.0, 0.3)),
            (
                near,
                _pose(
                    1.1 if change == "near_obstacle" else 1.00005 if change == "near_obstacle_sub_tolerance" else 1.0,
                    0.0,
                    0.25,
                ),
            ),
            (
                far,
                _pose(1.5, 0.0, 0.25) if change == "far_obstacle_enters" else _pose(100.0, 100.0, 0.25),
            ),
        )
    )
    _advance_planning_envelope(fresh)

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.01 if change == "base_without_fresh_geometry" else 0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
    )

    assert outcome.disposition is NavigationWorldRevalidationDisposition.STALE
    assert outcome.code is expected_code
    assert outcome.rebuild_required


def test_revalidate_reuses_verified_bounds_then_resolves_only_resource_moving_into_path_corridor() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter)
    obstacle, obstacle_ref, obstacle_resource = _mesh_entry(
        "geometry.resource.far",
        "objects.resource.far",
        ((-0.2, -0.2, 0.0), (0.2, -0.2, 0.5), (0.0, 0.2, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    planned = _planning(
        ((robot, _pose(0.0, 0.0, 0.3)), (obstacle, _pose(100.0, 100.0, 0.0))),
        refs=(obstacle_ref,),
    )
    capture = _Capture(planned, {obstacle.geometry_id: obstacle_resource})
    builder = NavigationWorldBuilder()
    world = asyncio.run(
        builder.build(
            capture,
            planned,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=98,
        )
    )
    fresh = _advance_planning_envelope(
        _planning(
            ((robot, _pose(0.0, 0.0, 0.3)), (obstacle, _pose(1.0, 0.0, 0.0))),
            refs=(obstacle_ref,),
        )
    )

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
        resources={obstacle.geometry_id: obstacle_resource},
    )

    assert outcome.code is NavigationWorldRevalidationCode.OBSTACLE_GEOMETRY_CHANGED
    assert outcome.rebuild_required
    assert capture.resolve_calls == [obstacle.geometry_id]
    assert obstacle_resource.read_calls
    assert obstacle_resource.closed


def test_revalidate_requires_rebuild_when_target_attachment_closure_changes() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter)
    payload = _inline_entry("geometry.payload", "objects.payload", InlineSphere(0.1), robot_filter)
    attachment = SimpleNamespace(
        attachment_id="attachment.payload",
        parent_entity_id=_ROBOT,
        child_entity_id="objects.payload",
        geometry_ids=(payload.geometry_id,),
    )
    planned = _planning(
        ((robot, _pose(0.0, 0.0, 0.3)), (payload, _pose(0.4, 0.0, 0.2))),
        attachments=(attachment,),
    )
    builder = NavigationWorldBuilder()
    world = asyncio.run(
        builder.build(
            _Capture(planned),
            planned,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=99,
        )
    )
    fresh = _advance_planning_envelope(
        _planning(
            ((robot, _pose(0.0, 0.0, 0.3)), (payload, _pose(0.4, 0.0, 0.2))),
        )
    )
    fresh.geometry_transforms.attachment_revision += 1
    fresh.scene_state.attachment_revision += 1

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
    )

    assert outcome.disposition is NavigationWorldRevalidationDisposition.STALE
    assert outcome.code is NavigationWorldRevalidationCode.ATTACHMENT_CHANGED


def test_attachment_metadata_allows_only_sub_margin_native_pose_noise() -> None:
    identity = {
        "attachment_id": "attachment.payload",
        "parent_entity_id": _ROBOT,
        "child_entity_id": "objects.payload",
        "parent_frame_id": "frame.robot.tool",
        "child_frame_id": "frame.payload",
        "geometry_ids": ("geometry.payload",),
        "parent_link_id": "link.robot.tool",
        "child_link_id": "link.payload",
    }
    planned = SimpleNamespace(
        **identity,
        parent_T_child=Pose(
            "frame.robot.tool",
            (0.1325, 0.0, -0.0656),
            (0.0, 0.0, 0.0, 1.0),
        ),
    )
    half_angle = 2.0e-6
    native_jitter = SimpleNamespace(
        **identity,
        parent_T_child=Pose(
            "frame.robot.tool",
            (0.1325003, -0.0000001, -0.0655997),
            (0.0, 0.0, math.sin(half_angle), math.cos(half_angle)),
        ),
    )
    translated = SimpleNamespace(
        **identity,
        parent_T_child=Pose(
            "frame.robot.tool",
            (0.13252, 0.0, -0.0656),
            (0.0, 0.0, 0.0, 1.0),
        ),
    )
    rebound = SimpleNamespace(
        **{**identity, "attachment_id": "attachment.rebound"},
        parent_T_child=planned.parent_T_child,
    )

    assert navigation_world_module._attachment_metadata_equivalent(
        (planned,),
        (native_jitter,),
    )
    assert not navigation_world_module._attachment_metadata_equivalent(
        (planned,),
        (translated,),
    )
    assert not navigation_world_module._attachment_metadata_equivalent(
        (planned,),
        (rebound,),
    )


@pytest.mark.parametrize(
    "boundary",
    (
        "provider_id",
        "world_id",
        "environment_index",
        "plugin_instance_id",
        "session_id",
        "profile",
        "authorization_digest",
        "dependency_scope_universe",
    ),
)
def test_revalidate_rejects_planning_authority_boundary_changes(boundary: str) -> None:
    builder, world, planned, robot, near, far = _built_inline_revalidation_world()
    fresh = _advance_planning_envelope(
        _planning(
            (
                (robot, _pose(0.0, 0.0, 0.3)),
                (near, _pose(1.0, 0.0, 0.25)),
                (far, _pose(100.0, 100.0, 0.25)),
            )
        )
    )
    if boundary in {"provider_id", "world_id", "environment_index"}:
        replacement = 1 if boundary == "environment_index" else f"changed.{boundary}"
        setattr(fresh.publication, boundary, replacement)
    elif boundary in {"plugin_instance_id", "session_id"}:
        setattr(fresh, boundary, f"changed.{boundary}")
    elif boundary == "profile":
        fresh.profile = "static"
    elif boundary == "authorization_digest":
        fresh.authorization_digest = "2" * 64
    else:
        fresh.dependency_scope_universe = ("geometry", "scene")

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
    )

    assert outcome.disposition is NavigationWorldRevalidationDisposition.REJECTED
    assert outcome.code is NavigationWorldRevalidationCode.SOURCE_MISMATCH


@pytest.mark.parametrize(
    ("boundary", "expected_code"),
    (
        ("run", NavigationWorldRevalidationCode.RUN_MISMATCH),
        ("plan", NavigationWorldRevalidationCode.PLAN_MISMATCH),
        ("generation", NavigationWorldRevalidationCode.GENERATION_MISMATCH),
        ("catalog", NavigationWorldRevalidationCode.CATALOG_MISMATCH),
        ("goal", NavigationWorldRevalidationCode.GOAL_CHANGED),
    ),
)
def test_revalidate_rejects_reset_catalog_and_goal_boundaries(boundary: str, expected_code) -> None:
    builder, world, planned, robot, near, far = _built_inline_revalidation_world()
    fresh = _advance_planning_envelope(
        _planning(
            (
                (robot, _pose(0.0, 0.0, 0.3)),
                (near, _pose(1.0, 0.0, 0.25)),
                (far, _pose(100.0, 100.0, 0.25)),
            )
        )
    )
    if boundary == "run":
        fresh.run_id = "run-navigation-world-changed"
        fresh.geometry_catalog.run_id = fresh.run_id
        fresh.geometry_transforms.run_id = fresh.run_id
        fresh.scene_state.run_id = fresh.run_id
    elif boundary == "plan":
        fresh.plan_digest = "3" * 64
        fresh.geometry_catalog.plan_digest = fresh.plan_digest
    elif boundary == "generation":
        fresh.generation += 1
        fresh.geometry_catalog.generation += 1
        fresh.geometry_transforms.generation += 1
        fresh.scene_state.generation += 1
    elif boundary == "catalog":
        fresh.geometry_catalog.catalog_revision += 1
        fresh.geometry_transforms.catalog_revision += 1

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.1 if boundary == "goal" else 2.0, 0.0, 0.0),
    )

    assert outcome.disposition is NavigationWorldRevalidationDisposition.REJECTED
    assert outcome.code is expected_code


def test_revalidate_rejects_collision_descriptor_changes() -> None:
    builder, world, planned, robot, near, far = _built_inline_revalidation_world()
    changed_near = replace(near, scale_xyz=(1.01, 1.0, 1.0))
    fresh = _advance_planning_envelope(
        _planning(
            (
                (robot, _pose(0.0, 0.0, 0.3)),
                (changed_near, _pose(1.0, 0.0, 0.25)),
                (far, _pose(100.0, 100.0, 0.25)),
            )
        )
    )
    fresh.geometry_catalog.geometry_revision += 1
    fresh.geometry_transforms.geometry_revision += 1
    fresh.geometry_catalog.content_sha256 = "4" * 64
    fresh.geometry_transforms.catalog_content_sha256 = "4" * 64

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
    )

    assert outcome.disposition is NavigationWorldRevalidationDisposition.REJECTED
    assert outcome.code is NavigationWorldRevalidationCode.CATALOG_MISMATCH


def test_revalidate_ignores_changed_obstacle_inside_map_but_outside_swept_path_corridor() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter)
    side = _inline_entry("geometry.obstacle.side", "objects.side", InlineSphere(0.1), world_filter)
    planned = _planning(((robot, _pose(0.0, 0.0, 0.3)), (side, _pose(1.0, 1.0, 0.2))))
    builder = NavigationWorldBuilder()
    world = asyncio.run(
        builder.build(
            _Capture(planned),
            planned,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=973,
        )
    )
    fresh = _advance_planning_envelope(_planning(((robot, _pose(0.0, 0.0, 0.3)), (side, _pose(1.2, 1.0, 0.2)))))

    async def must_not_validate(_request: NavigationPathValidationRequest) -> NavigationPathValidationResult:
        raise AssertionError("corridor-disjoint obstacles must not invoke the validator")

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
        validate_path=must_not_validate,
    )

    assert outcome.is_current


def test_revalidate_validates_fresh_inline_delta_map_and_accepts_path_free_result() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter)
    side = _inline_entry("geometry.obstacle.side", "objects.side", InlineSphere(0.05), world_filter)
    planned = _planning(((robot, _pose(0.0, 0.0, 0.3)), (side, _pose(1.0, 0.8, 0.2))))
    builder = NavigationWorldBuilder()
    world = asyncio.run(
        builder.build(
            _Capture(planned),
            planned,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=974,
        )
    )
    fresh = _advance_planning_envelope(_planning(((robot, _pose(0.0, 0.0, 0.3)), (side, _pose(1.0, 0.4, 0.2)))))
    requests: list[NavigationPathValidationRequest] = []

    async def path_free(request: NavigationPathValidationRequest) -> NavigationPathValidationResult:
        requests.append(request)
        return NavigationPathValidationResult(False, False, 0, request.costmap.revision)

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
        validate_path=path_free,
    )

    assert outcome.is_current
    assert len(requests) == 1
    delta = requests[0].costmap
    assert (
        delta.frame_id,
        delta.origin_x,
        delta.origin_y,
        delta.resolution,
        delta.revision,
    ) == (
        world.costmap.frame_id,
        world.costmap.origin_x,
        world.costmap.origin_y,
        world.costmap.resolution,
        world.costmap.revision,
    )
    assert len(delta.cells) == len(world.costmap.cells)
    assert len(delta.cells[0]) == len(world.costmap.cells[0])
    assert any(value == 254 for row in delta.cells for value in row)


@pytest.mark.parametrize(("collision", "outside_map"), ((True, False), (False, True)))
def test_revalidate_fails_stale_when_fresh_delta_invalidates_path(collision: bool, outside_map: bool) -> None:
    builder, world, planned, robot, near, far = _built_inline_revalidation_world()
    fresh = _advance_planning_envelope(
        _planning(
            (
                (robot, _pose(0.0, 0.0, 0.3)),
                (near, _pose(1.1, 0.0, 0.25)),
                (far, _pose(100.0, 100.0, 0.25)),
            )
        )
    )

    async def invalidated(request: NavigationPathValidationRequest) -> NavigationPathValidationResult:
        return NavigationPathValidationResult(collision, outside_map, 254, request.costmap.revision)

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
        validate_path=invalidated,
    )

    assert outcome.disposition is NavigationWorldRevalidationDisposition.STALE
    assert outcome.code is NavigationWorldRevalidationCode.OBSTACLE_GEOMETRY_CHANGED


@pytest.mark.parametrize("failure", ("revision", "exception"))
def test_revalidate_rejects_path_validator_contract_failures(failure: str) -> None:
    builder, world, planned, robot, near, far = _built_inline_revalidation_world()
    fresh = _advance_planning_envelope(
        _planning(
            (
                (robot, _pose(0.0, 0.0, 0.3)),
                (near, _pose(1.1, 0.0, 0.25)),
                (far, _pose(100.0, 100.0, 0.25)),
            )
        )
    )

    async def invalid(request: NavigationPathValidationRequest) -> NavigationPathValidationResult:
        if failure == "exception":
            raise RuntimeError("validator unavailable")
        return NavigationPathValidationResult(False, False, 0, request.costmap.revision + 1)

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
        validate_path=invalid,
    )

    assert outcome.disposition is NavigationWorldRevalidationDisposition.REJECTED
    assert outcome.code is NavigationWorldRevalidationCode.PATH_VALIDATION_FAILED


def test_revalidate_resource_corridor_broad_phase_avoids_unneeded_resolve() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter)
    obstacle, obstacle_ref, obstacle_resource = _mesh_entry(
        "geometry.resource.side",
        "objects.resource.side",
        ((-0.2, -0.2, 0.0), (0.2, -0.2, 0.5), (0.0, 0.2, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    planned = _planning(
        ((robot, _pose(0.0, 0.0, 0.3)), (obstacle, _pose(100.0, 100.0, 0.0))),
        refs=(obstacle_ref,),
    )
    builder = NavigationWorldBuilder()
    world = asyncio.run(
        builder.build(
            _Capture(planned, {obstacle.geometry_id: obstacle_resource}),
            planned,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=975,
        )
    )
    build_read_calls = tuple(obstacle_resource.read_calls)
    fresh = _advance_planning_envelope(
        _planning(
            ((robot, _pose(0.0, 0.0, 0.3)), (obstacle, _pose(1.0, 1.5, 0.0))),
            refs=(obstacle_ref,),
        )
    )

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
        resources={obstacle.geometry_id: obstacle_resource},
    )

    assert outcome.is_current
    assert tuple(obstacle_resource.read_calls) == build_read_calls
    assert obstacle_resource.closed


@pytest.mark.parametrize("corrupt_payload", (False, True))
def test_revalidate_reuses_verified_immutable_payload_without_reopening_provider(corrupt_payload: bool) -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter)
    obstacle, obstacle_ref, obstacle_resource = _mesh_entry(
        "geometry.resource.corridor",
        "objects.resource.corridor",
        ((-0.2, -0.2, 0.0), (0.2, -0.2, 0.5), (0.0, 0.2, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    planned = _planning(
        ((robot, _pose(0.0, 0.0, 0.3)), (obstacle, _pose(100.0, 100.0, 0.0))),
        refs=(obstacle_ref,),
    )
    builder = NavigationWorldBuilder()
    world = asyncio.run(
        builder.build(
            _Capture(planned, {obstacle.geometry_id: obstacle_resource}),
            planned,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=976,
        )
    )
    fresh = _advance_planning_envelope(
        _planning(
            ((robot, _pose(0.0, 0.0, 0.3)), (obstacle, _pose(1.0, 0.35, 0.0))),
            refs=(obstacle_ref,),
        )
    )
    if corrupt_payload:
        obstacle_resource.payload = obstacle_resource.payload[:-1] + bytes([obstacle_resource.payload[-1] ^ 0xFF])
    build_read_calls = tuple(obstacle_resource.read_calls)

    async def path_free(request: NavigationPathValidationRequest) -> NavigationPathValidationResult:
        return NavigationPathValidationResult(False, False, 0, request.costmap.revision)

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
        validate_path=path_free,
        resources={obstacle.geometry_id: obstacle_resource},
    )

    assert tuple(obstacle_resource.read_calls) == build_read_calls
    assert obstacle_resource.closed
    assert outcome.is_current


def test_revalidate_bad_fresh_source_is_typed_rejection_not_handler_failure() -> None:
    builder, world, planned, _robot, _near, _far = _built_inline_revalidation_world()

    async def path_free(request: NavigationPathValidationRequest) -> NavigationPathValidationResult:
        return NavigationPathValidationResult(False, False, 0, request.costmap.revision)

    outcome = asyncio.run(
        builder.revalidate(
            world,
            planned,
            SimpleNamespace(),
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            path=_revalidation_path(world),
            validate_path=path_free,
        )
    )

    assert outcome.disposition is NavigationWorldRevalidationDisposition.REJECTED
    assert outcome.code is NavigationWorldRevalidationCode.SOURCE_MISMATCH


def test_revalidate_cancellation_drains_fresh_resource_worker_and_releases_builder(monkeypatch) -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter)
    obstacle, obstacle_ref, obstacle_resource = _mesh_entry(
        "geometry.resource.cancel.revalidation",
        "objects.resource.cancel.revalidation",
        ((-0.2, -0.2, 0.0), (0.2, -0.2, 0.5), (0.0, 0.2, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    planned = _planning(
        ((robot, _pose(0.0, 0.0, 0.3)), (obstacle, _pose(100.0, 100.0, 0.0))),
        refs=(obstacle_ref,),
    )
    builder = NavigationWorldBuilder()
    world = asyncio.run(
        builder.build(
            _Capture(planned, {obstacle.geometry_id: obstacle_resource}),
            planned,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=977,
        )
    )
    fresh = _advance_planning_envelope(
        _planning(
            ((robot, _pose(0.0, 0.0, 0.3)), (obstacle, _pose(1.0, 0.0, 0.0))),
            refs=(obstacle_ref,),
        )
    )
    decode_started = Event()

    def cancellable_decode(*_args, cancellation, **_kwargs):
        decode_started.set()
        if not cancellation.event.wait(timeout=1.0):
            raise AssertionError("revalidation cancellation was not delivered to the CPU worker")
        cancellation.check()

    monkeypatch.setattr(navigation_world_module, "_obstacle_polygons", cancellable_decode)

    async def scenario() -> None:
        async def path_free(request: NavigationPathValidationRequest) -> NavigationPathValidationResult:
            return NavigationPathValidationResult(False, False, 0, request.costmap.revision)

        task = asyncio.create_task(
            builder.revalidate(
                world,
                planned,
                _Capture(fresh, {obstacle.geometry_id: obstacle_resource}),
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(2.0, 0.0, 0.0),
                path=_revalidation_path(world),
                validate_path=path_free,
            )
        )
        heartbeat = 0
        while not decode_started.is_set():
            heartbeat += 1
            await asyncio.sleep(0)
        assert heartbeat > 0
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(asyncio.wait_for(scenario(), timeout=2.0))

    assert obstacle_resource.closed
    assert builder._busy is False


def test_revalidate_and_build_share_one_busy_lifecycle() -> None:
    builder, world, planned, robot, near, far = _built_inline_revalidation_world()
    fresh = _advance_planning_envelope(
        _planning(
            (
                (robot, _pose(0.0, 0.0, 0.3)),
                (near, _pose(1.1, 0.0, 0.25)),
                (far, _pose(100.0, 100.0, 0.25)),
            )
        )
    )

    async def scenario() -> tuple:
        validation_started = asyncio.Event()
        release_validation = asyncio.Event()

        async def path_free(request: NavigationPathValidationRequest) -> NavigationPathValidationResult:
            validation_started.set()
            await release_validation.wait()
            return NavigationPathValidationResult(False, False, 0, request.costmap.revision)

        first_task = asyncio.create_task(
            builder.revalidate(
                world,
                planned,
                _Capture(fresh),
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(2.0, 0.0, 0.0),
                path=_revalidation_path(world),
                validate_path=path_free,
            )
        )
        await validation_started.wait()
        concurrent = await builder.revalidate(
            world,
            planned,
            _Capture(fresh),
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            path=_revalidation_path(world),
            validate_path=path_free,
        )
        release_validation.set()
        return await first_task, concurrent

    first, concurrent = asyncio.run(scenario())

    assert first.is_current
    assert concurrent.disposition is NavigationWorldRevalidationDisposition.REJECTED
    assert concurrent.code is NavigationWorldRevalidationCode.PATH_VALIDATION_FAILED
    assert builder._busy is False


def test_revalidate_path_corridor_work_is_strictly_bounded(monkeypatch) -> None:
    builder, world, planned, robot, near, far = _built_inline_revalidation_world()
    fresh = _advance_planning_envelope(
        _planning(
            (
                (robot, _pose(0.0, 0.0, 0.3)),
                (near, _pose(1.1, 0.0, 0.25)),
                (far, _pose(100.0, 100.0, 0.25)),
            )
        )
    )
    monkeypatch.setattr(navigation_world_module, "_MAX_PATH_CORRIDOR_TESTS", 0)

    outcome = _revalidate(
        builder,
        world,
        planned,
        fresh,
        base_world=WorldSE2(0.0, 0.0, 0.0),
        goal_world=WorldSE2(2.0, 0.0, 0.0),
    )

    assert outcome.disposition is NavigationWorldRevalidationDisposition.REJECTED
    assert outcome.code is NavigationWorldRevalidationCode.PATH_VALIDATION_FAILED


def test_mesh_digest_mismatch_closes_resource_and_does_not_commit_revision() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    environment_entry, environment_ref, environment_resource = _mesh_entry(
        "geometry.environment.mesh",
        "objects.obstacle",
        ((0.8, -0.2, 0.0), (1.2, -0.2, 0.0), (1.0, 0.2, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    environment_resource.payload = environment_resource.payload[:-1] + bytes([environment_resource.payload[-1] ^ 0xFF])
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            (environment_entry, _pose(0.0, 0.0, 0.0)),
        ),
        refs=(environment_ref,),
    )
    capture = _Capture(planning, {environment_entry.geometry_id: environment_resource})
    builder = NavigationWorldBuilder()

    with pytest.raises(NavigationWorldError) as raised:
        asyncio.run(
            builder.build(
                capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(1.0, 0.0, 0.0),
                context_revision=5,
            )
        )

    assert raised.value.code is NavigationWorldErrorCode.RESOURCE_INVALID
    assert environment_resource.closed
    assert builder.last_context_revision is None


def test_capture_verified_bounds_cull_thousands_after_bounded_batch_materialization() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter)
    far_meshes = tuple(
        _mesh_entry(
            f"geometry.far.{index:04d}",
            f"objects.far.{index:04d}",
            ((-0.1, -0.1, 0.0), (0.1, -0.1, 0.5), (0.0, 0.1, 0.5)),
            ((0, 1, 2),),
            world_filter,
        )
        for index in range(4_200)
    )
    planning = _planning(
        (
            (robot, _pose(0.0, 0.0, 0.3)),
            *((entry, _pose(100.0 + index, 100.0, 0.0)) for index, (entry, _, _) in enumerate(far_meshes)),
        ),
        refs=tuple(ref for _, ref, _ in far_meshes),
    )
    capture = _Capture(
        planning,
        {entry.geometry_id: resource for entry, _, resource in far_meshes},
    )

    world = asyncio.run(
        NavigationWorldBuilder().build(
            capture,
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(1.0, 0.0, 0.0),
            context_revision=41,
        )
    )

    assert capture.resolve_calls == [entry.geometry_id for entry, _, _ in far_meshes]
    assert [len(batch) for batch in capture.batch_resolve_calls] == [4_096, 104]
    assert all(resource.closed for _, _, resource in far_meshes)
    assert world.provenance.geometry_ids == ("geometry.robot",)
    assert world.provenance.resources == ()


def test_resource_bounds_below_moving_collision_height_are_culled_before_resolution() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    floor_entry, floor_ref, floor_resource = _mesh_entry(
        "geometry.floor.mesh",
        "environment.floor",
        ((-2.0, -2.0, 0.0), (2.0, -2.0, 0.0), (2.0, 2.0, 0.0), (-2.0, 2.0, 0.0)),
        ((0, 1, 2), (0, 2, 3)),
        world_filter,
    )
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            (floor_entry, _pose(0.0, 0.0, 0.0)),
        ),
        refs=(floor_ref,),
    )
    capture = _Capture(planning, {floor_entry.geometry_id: floor_resource})

    world = asyncio.run(
        NavigationWorldBuilder().build(
            capture,
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(1.0, 0.0, 0.0),
            context_revision=42,
        )
    )

    assert capture.resolve_calls == [floor_entry.geometry_id]
    assert floor_resource.closed is True
    assert world.provenance.geometry_ids == ("geometry.robot",)


def test_resource_with_large_bounds_crossing_window_is_resolved_and_projected_exactly() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    obstacle_entry, obstacle_ref, obstacle_resource = _mesh_entry(
        "geometry.obstacle.large",
        "objects.large",
        ((-100.0, -0.2, 0.0), (100.0, -0.2, 1.0), (100.0, 0.2, 1.0)),
        ((0, 1, 2),),
        world_filter,
    )
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            (obstacle_entry, _pose(0.0, 0.0, 0.0)),
        ),
        refs=(obstacle_ref,),
    )
    capture = _Capture(planning, {obstacle_entry.geometry_id: obstacle_resource})

    world = asyncio.run(
        NavigationWorldBuilder().build(
            capture,
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(1.0, 0.0, 0.0),
            context_revision=43,
        )
    )

    assert capture.resolve_calls == ["geometry.obstacle.large"]
    assert obstacle_resource.closed
    assert _cell(world.costmap, 0.0, 0.0) == 254
    assert world.provenance.geometry_ids == ("geometry.obstacle.large", "geometry.robot")


def test_resource_obstacle_bounds_are_derived_from_verified_canonical_bytes() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    obstacle_entry, obstacle_ref, obstacle_resource = _mesh_entry(
        "geometry.obstacle.unbounded",
        "objects.unbounded",
        ((0.8, -0.2, 0.0), (1.2, -0.2, 0.5), (1.0, 0.2, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            (obstacle_entry, _pose(0.0, 0.0, 0.0)),
        ),
        refs=(obstacle_ref,),
    )
    capture = _Capture(planning, {obstacle_entry.geometry_id: obstacle_resource})

    world = asyncio.run(
        NavigationWorldBuilder().build(
            capture,
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(1.0, 0.0, 0.0),
            context_revision=47,
        )
    )

    assert capture.resolve_calls == [obstacle_entry.geometry_id]
    assert obstacle_resource.closed
    assert _cell(world.costmap, 1.0, 0.0) == 254


def test_verified_rigid_payload_is_read_once_then_pose_only_build_reads_nothing() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    obstacle, obstacle_ref, obstacle_resource = _mesh_entry(
        "geometry.obstacle.cached",
        "objects.cached",
        ((0.8, -0.2, 0.0), (1.2, -0.2, 0.5), (1.0, 0.2, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            (obstacle, _pose(0.0, 0.0, 0.0)),
        ),
        refs=(obstacle_ref,),
    )
    builder = NavigationWorldBuilder()
    first = _Capture(planning, {obstacle.geometry_id: obstacle_resource})
    asyncio.run(
        builder.build(
            first,
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(1.0, 0.0, 0.0),
            context_revision=48,
        )
    )
    first_read_calls = tuple(obstacle_resource.read_calls)
    moved_planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            (obstacle, _pose(0.2, 0.0, 0.0)),
        ),
        refs=(obstacle_ref,),
    )
    second = _Capture(moved_planning, {obstacle.geometry_id: obstacle_resource})
    asyncio.run(
        builder.build(
            second,
            moved_planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(1.0, 0.0, 0.0),
            context_revision=49,
        )
    )

    assert first.resolve_calls == [obstacle.geometry_id]
    assert second.resolve_calls == []
    assert tuple(obstacle_resource.read_calls) == first_read_calls
    assert tuple(builder._resource_metadata) == (obstacle.resolution_key,)


def test_far_rigid_resource_reuses_metadata_without_decode_or_provider_read(monkeypatch) -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    obstacle, obstacle_ref, obstacle_resource = _mesh_entry(
        "geometry.obstacle.far.cached",
        "objects.far.cached",
        ((-0.2, -0.2, 0.0), (0.2, -0.2, 0.5), (0.0, 0.2, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter)
    first_planning = _planning(
        ((robot, _pose(0.0, 0.0, 0.3)), (obstacle, _pose(100.0, 100.0, 0.0))),
        refs=(obstacle_ref,),
    )
    builder = NavigationWorldBuilder()
    asyncio.run(
        builder.build(
            _Capture(first_planning, {obstacle.geometry_id: obstacle_resource}),
            first_planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(1.0, 0.0, 0.0),
            context_revision=478,
        )
    )
    decode_calls: list[str] = []
    real_decode = navigation_world_module._decode_mesh

    def recording_decode(payload, schema, convention, entry, cancellation):
        decode_calls.append(entry.geometry_id)
        return real_decode(payload, schema, convention, entry, cancellation)

    monkeypatch.setattr(navigation_world_module, "_decode_mesh", recording_decode)
    moved_planning = _planning(
        ((robot, _pose(0.0, 0.0, 0.3)), (obstacle, _pose(101.0, 100.0, 0.0))),
        refs=(obstacle_ref,),
    )
    moved_capture = _Capture(moved_planning, {obstacle.geometry_id: obstacle_resource})

    asyncio.run(
        builder.build(
            moved_capture,
            moved_planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(1.0, 0.0, 0.0),
            context_revision=479,
        )
    )

    assert moved_capture.resolve_calls == []
    assert decode_calls == []


def test_changed_resource_digest_is_a_cache_miss_and_is_verified_again() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    first, first_ref, first_resource = _mesh_entry(
        "geometry.obstacle.digest",
        "objects.digest",
        ((0.8, -0.2, 0.0), (1.2, -0.2, 0.5), (1.0, 0.2, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    changed, changed_ref, changed_resource = _mesh_entry(
        "geometry.obstacle.digest",
        "objects.digest",
        ((0.8, -0.3, 0.0), (1.3, -0.3, 0.5), (1.0, 0.3, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    assert first.resolution_key != changed.resolution_key
    builder = NavigationWorldBuilder()
    for revision, entry, ref, resource in (
        (480, first, first_ref, first_resource),
        (481, changed, changed_ref, changed_resource),
    ):
        planning = _planning(
            (
                (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
                (entry, _pose(0.0, 0.0, 0.0)),
            ),
            refs=(ref,),
        )
        capture = _Capture(planning, {entry.geometry_id: resource})
        asyncio.run(
            builder.build(
                capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(1.0, 0.0, 0.0),
                context_revision=revision,
            )
        )
        assert capture.resolve_calls == [entry.geometry_id]
        assert resource.read_calls

    assert len(builder._resource_payloads) == 2


@pytest.mark.parametrize("limit_kind", ("entries", "bytes"))
def test_raw_payload_cache_lru_is_bounded_by_entries_and_bytes(monkeypatch, limit_kind: str) -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    first = _mesh_entry(
        "geometry.obstacle.lru.first",
        "objects.lru.first",
        ((-0.2, -0.2, 0.0), (0.2, -0.2, 0.5), (0.0, 0.2, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    second = _mesh_entry(
        "geometry.obstacle.lru.second",
        "objects.lru.second",
        ((-0.2, -0.2, 0.0), (0.2, -0.2, 0.6), (0.0, 0.2, 0.6)),
        ((0, 1, 2),),
        world_filter,
    )
    if limit_kind == "entries":
        monkeypatch.setattr(navigation_world_module, "_RESOURCE_PAYLOAD_CACHE_ENTRY_LIMIT", 1)
    else:
        monkeypatch.setattr(
            navigation_world_module,
            "_RESOURCE_PAYLOAD_CACHE_BYTE_LIMIT",
            first[2].descriptor.byte_size,
        )
    builder = NavigationWorldBuilder()
    captures: list[_Capture] = []
    for revision, resource_tuple in ((490, first), (491, second), (492, first)):
        entry, ref, resource = resource_tuple
        planning = _planning(
            (
                (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
                (entry, _pose(1.0, 0.0, 0.0)),
            ),
            refs=(ref,),
        )
        capture = _Capture(planning, {entry.geometry_id: resource})
        captures.append(capture)
        asyncio.run(
            builder.build(
                capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(2.0, 0.0, 0.0),
                context_revision=revision,
            )
        )

    assert [capture.resolve_calls for capture in captures] == [
        [first[0].geometry_id],
        [second[0].geometry_id],
        [first[0].geometry_id],
    ]
    assert len(builder._resource_payloads) == 1


def test_cached_payload_still_consumes_per_build_resource_budget(monkeypatch) -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    obstacle, obstacle_ref, obstacle_resource = _mesh_entry(
        "geometry.obstacle.cached_budget",
        "objects.cached_budget",
        ((-0.2, -0.2, 0.0), (0.2, -0.2, 0.5), (0.0, 0.2, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            (obstacle, _pose(1.0, 0.0, 0.0)),
        ),
        refs=(obstacle_ref,),
    )
    builder = NavigationWorldBuilder()
    asyncio.run(
        builder.build(
            _Capture(planning, {obstacle.geometry_id: obstacle_resource}),
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=493,
        )
    )
    monkeypatch.setattr(
        navigation_world_module,
        "_MAX_TOTAL_RESOURCE_BYTES",
        obstacle_resource.descriptor.byte_size - 1,
    )
    cached_capture = _Capture(planning, {obstacle.geometry_id: obstacle_resource})

    with pytest.raises(NavigationWorldError) as raised:
        asyncio.run(
            builder.build(
                cached_capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(2.0, 0.0, 0.0),
                context_revision=494,
            )
        )

    assert raised.value.code is NavigationWorldErrorCode.COSTMAP_LIMIT
    assert cached_capture.resolve_calls == []
    assert builder.last_context_revision == 493


def test_resource_geometry_requires_official_batch_capture_extension() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    obstacle, obstacle_ref, obstacle_resource = _mesh_entry(
        "geometry.obstacle.no_batch",
        "objects.no_batch",
        ((0.8, -0.2, 0.0), (1.2, -0.2, 0.5), (1.0, 0.2, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            (obstacle, _pose(0.0, 0.0, 0.0)),
        ),
        refs=(obstacle_ref,),
    )
    capture = _SingleResourceCapture(planning, {obstacle.geometry_id: obstacle_resource})

    with pytest.raises(NavigationWorldError) as raised:
        asyncio.run(
            NavigationWorldBuilder().build(
                capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(1.0, 0.0, 0.0),
                context_revision=50,
            )
        )

    assert raised.value.code is NavigationWorldErrorCode.CAPTURE_INCOMPLETE
    assert capture.resolve_calls == []
    assert not obstacle_resource.closed


def test_resource_bounds_apply_nonuniform_scale_and_world_rotation_before_culling() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    obstacle_entry, obstacle_ref, obstacle_resource = _mesh_entry(
        "geometry.obstacle.rotated",
        "objects.rotated",
        ((4.0, -0.2, 0.0), (5.0, -0.2, 0.5), (5.0, 0.2, 0.5)),
        ((0, 1, 2),),
        world_filter,
        scale_xyz=(2.0, 1.0, 1.0),
    )
    half_sqrt_two = math.sqrt(0.5)
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            (
                obstacle_entry,
                _pose(0.0, -9.0, 0.0, (0.0, 0.0, half_sqrt_two, half_sqrt_two)),
            ),
        ),
        refs=(obstacle_ref,),
    )
    capture = _Capture(planning, {obstacle_entry.geometry_id: obstacle_resource})

    world = asyncio.run(
        NavigationWorldBuilder().build(
            capture,
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(1.0, 0.0, 0.0),
            context_revision=53,
        )
    )

    assert capture.resolve_calls == ["geometry.obstacle.rotated"]
    assert obstacle_resource.closed
    assert _cell(world.costmap, 0.0, 0.0) == 254


def test_resource_batches_close_and_materialize_one_mesh_at_a_time(monkeypatch) -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    repeated_triangles = tuple((0, 1, 2) for _ in range(8))
    obstacles = tuple(
        _mesh_entry(
            f"geometry.obstacle.{index:02d}",
            f"objects.obstacle.{index:02d}",
            ((-0.15, -0.15, 0.0), (0.15, -0.15, 0.5), (0.0, 0.15, 0.5)),
            repeated_triangles,
            world_filter,
        )
        for index in range(9)
    )
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            *((entry, _pose(0.8 + index * 0.1, 0.0, 0.0)) for index, (entry, _, _) in enumerate(obstacles)),
        ),
        refs=tuple(ref for _, ref, _ in obstacles),
    )
    resources = {entry.geometry_id: resource for entry, _, resource in obstacles}
    active_materializations = 0
    maximum_active_materializations = 0
    materialized_geometry_ids: list[str] = []
    progress_events: list[tuple[str, int, int]] = []
    real_decode_mesh = navigation_world_module._decode_mesh

    def recording_decode_mesh(payload, schema, convention, entry, cancellation):
        nonlocal active_materializations, maximum_active_materializations
        active_materializations += 1
        maximum_active_materializations = max(
            maximum_active_materializations,
            active_materializations,
        )
        materialized_geometry_ids.append(entry.geometry_id)
        try:
            return real_decode_mesh(payload, schema, convention, entry, cancellation)
        finally:
            active_materializations -= 1

    monkeypatch.setattr(navigation_world_module, "_decode_mesh", recording_decode_mesh)

    capture = _Capture(planning, resources)
    world = asyncio.run(
        NavigationWorldBuilder().build(
            capture,
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=59,
            progress=lambda phase, processed, total: progress_events.append((phase, processed, total)),
        )
    )

    expected_ids = [entry.geometry_id for entry, _, _ in obstacles]
    assert capture.resolve_calls == expected_ids
    assert capture.batch_resolve_calls == [tuple(expected_ids)]
    assert maximum_active_materializations == 1
    assert materialized_geometry_ids == expected_ids[:1]
    assert all(resource.closed for resource in resources.values())
    assert [item.geometry_id for item in world.provenance.resources] == expected_ids
    assert progress_events == [
        ("moving_resources", 0, 0),
        ("obstacle_resource_metadata", 0, len(obstacles)),
        ("obstacle_resource_metadata", len(obstacles), len(obstacles)),
        ("obstacle_selection", 0, len(obstacles)),
        ("obstacle_selection", len(obstacles), len(obstacles)),
        ("inline_obstacles", 0, 0),
        ("obstacle_resources", 0, 0),
        ("raster_polygons", len(obstacles) * len(repeated_triangles), 500_000),
    ]


def test_resource_failure_closes_entire_resolved_batch() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    obstacles = tuple(
        _mesh_entry(
            f"geometry.obstacle.failure.{index:02d}",
            f"objects.obstacle.failure.{index:02d}",
            ((-0.15, -0.15, 0.0), (0.15, -0.15, 0.5), (0.0, 0.15, 0.5)),
            ((0, 1, 2),),
            world_filter,
        )
        for index in range(6)
    )
    first_resource = obstacles[0][2]
    first_resource.payload = first_resource.payload[:-1] + bytes([first_resource.payload[-1] ^ 0xFF])
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            *((entry, _pose(0.8 + index * 0.1, 0.0, 0.0)) for index, (entry, _, _) in enumerate(obstacles)),
        ),
        refs=tuple(ref for _, ref, _ in obstacles),
    )
    capture = _Capture(
        planning,
        {entry.geometry_id: resource for entry, _, resource in obstacles},
    )

    with pytest.raises(NavigationWorldError) as raised:
        asyncio.run(
            NavigationWorldBuilder().build(
                capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(2.0, 0.0, 0.0),
                context_revision=60,
            )
        )

    expected_prefetch = [entry.geometry_id for entry, _, _ in obstacles]
    assert raised.value.code is NavigationWorldErrorCode.RESOURCE_INVALID
    assert capture.resolve_calls == expected_prefetch
    assert all(resource.closed for entry, _, resource in obstacles if entry.geometry_id in capture.resolve_calls)


def test_cancellation_drains_cpu_worker_and_closes_batch_while_event_loop_progresses(monkeypatch) -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    obstacles = tuple(
        _mesh_entry(
            f"geometry.obstacle.cancel.{index:02d}",
            f"objects.obstacle.cancel.{index:02d}",
            ((-0.15, -0.15, 0.0), (0.15, -0.15, 0.5), (0.0, 0.15, 0.5)),
            ((0, 1, 2),),
            world_filter,
        )
        for index in range(6)
    )
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            *((entry, _pose(0.8 + index * 0.1, 0.0, 0.0)) for index, (entry, _, _) in enumerate(obstacles)),
        ),
        refs=tuple(ref for _, ref, _ in obstacles),
    )
    capture = _Capture(
        planning,
        {entry.geometry_id: resource for entry, _, resource in obstacles},
    )
    decode_started = Event()
    cancellation_seen = Event()
    release_decode = Event()

    def cancellable_decode(_payload, _schema, _convention, _entry, cancellation):
        decode_started.set()
        if not cancellation.event.wait(timeout=1.0):
            raise AssertionError("test cancellation was not delivered to the CPU worker")
        cancellation_seen.set()
        if not release_decode.wait(timeout=1.0):
            raise AssertionError("test did not release the cancelled CPU worker")
        cancellation.check()

    monkeypatch.setattr(navigation_world_module, "_decode_mesh", cancellable_decode)

    async def forbidden_to_thread(*_args, **_kwargs):
        raise AssertionError("navigation CPU work must not use asyncio's default executor")

    monkeypatch.setattr(asyncio, "to_thread", forbidden_to_thread)

    async def scenario() -> None:
        building = asyncio.create_task(
            NavigationWorldBuilder().build(
                capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(2.0, 0.0, 0.0),
                context_revision=62,
            )
        )
        assert await asyncio.wait_for(_wait_for_thread_event(decode_started), timeout=1.0)
        event_loop_progressed = False

        async def heartbeat() -> None:
            nonlocal event_loop_progressed
            event_loop_progressed = True

        await asyncio.create_task(heartbeat())
        assert event_loop_progressed
        assert not building.done()
        building.cancel()
        assert await asyncio.wait_for(_wait_for_thread_event(cancellation_seen), timeout=1.0)
        building.cancel()
        release_decode.set()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(building, timeout=1.0)

    asyncio.run(scenario())

    expected_prefetch = [entry.geometry_id for entry, _, _ in obstacles]
    assert capture.resolve_calls == expected_prefetch
    assert all(resource.closed for entry, _, resource in obstacles if entry.geometry_id in capture.resolve_calls)


def test_raw_resource_budget_is_shared_and_reserved_before_reading_next_obstacle(monkeypatch) -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    robot_entry, robot_ref, robot_resource = _mesh_entry(
        "geometry.robot.mesh",
        _ROBOT,
        ((-0.2, -0.2, 0.1), (0.2, -0.2, 0.1), (0.0, 0.2, 0.1)),
        ((0, 1, 2),),
        robot_filter,
    )
    first_entry, first_ref, first_resource = _mesh_entry(
        "geometry.obstacle.first",
        "objects.first",
        ((-0.1, -0.1, 0.0), (0.1, -0.1, 0.5), (0.0, 0.1, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    second_entry, second_ref, second_resource = _mesh_entry(
        "geometry.obstacle.second",
        "objects.second",
        ((-0.1, -0.1, 0.0), (0.1, -0.1, 0.5), (0.0, 0.1, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    assert robot_resource.descriptor.byte_size == first_resource.descriptor.byte_size == 48
    assert second_resource.descriptor.byte_size == 48
    monkeypatch.setattr(navigation_world_module, "_MAX_TOTAL_RESOURCE_BYTES", 100)
    planning = _planning(
        (
            (robot_entry, _pose(0.0, 0.0, 0.0)),
            (first_entry, _pose(0.8, 0.0, 0.0)),
            (second_entry, _pose(1.2, 0.0, 0.0)),
        ),
        refs=(robot_ref, first_ref, second_ref),
    )
    capture = _Capture(
        planning,
        {
            robot_entry.geometry_id: robot_resource,
            first_entry.geometry_id: first_resource,
            second_entry.geometry_id: second_resource,
        },
    )
    builder = NavigationWorldBuilder()

    with pytest.raises(NavigationWorldError) as raised:
        asyncio.run(
            builder.build(
                capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(2.0, 0.0, 0.0),
                context_revision=61,
            )
        )

    assert raised.value.code is NavigationWorldErrorCode.COSTMAP_LIMIT
    assert raised.value.geometry_id == second_entry.geometry_id
    assert capture.resolve_calls == [robot_entry.geometry_id, first_entry.geometry_id, second_entry.geometry_id]
    assert robot_resource.read_calls and first_resource.read_calls
    assert second_resource.read_calls == []
    assert robot_resource.closed and first_resource.closed and second_resource.closed
    assert builder.last_context_revision is None


def test_planning_proxy_is_not_used_as_real_collision_geometry() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            (
                _inline_entry(
                    "geometry.proxy",
                    "objects.proxy",
                    InlineBox((0.5, 0.5, 0.5)),
                    world_filter,
                    purpose=GeometryPurpose.PLANNING_PROXY,
                ),
                _pose(1.0, 0.0, 0.25),
            ),
        )
    )
    capture = _Capture(planning)

    world = asyncio.run(
        NavigationWorldBuilder().build(
            capture,
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(2.0, 0.0, 0.0),
            context_revision=67,
        )
    )

    assert _cell(world.costmap, 1.0, 0.0) == 0
    assert world.provenance.geometry_ids == ("geometry.robot",)


@pytest.mark.parametrize(
    "mismatch",
    ("catalog_world", "sim_tick", "sim_time", "sequence", "captured_ns", "publication_tick"),
)
def test_capture_dynamic_envelope_mismatch_fails_closed(mismatch: str) -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    planning = _planning(
        ((_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),)
    )
    if mismatch == "catalog_world":
        planning.geometry_catalog.world_revision += 1
    elif mismatch == "sim_tick":
        planning.geometry_transforms.sim_tick += 1
    elif mismatch == "sim_time":
        planning.geometry_transforms.sim_time_s += 0.01
    elif mismatch == "sequence":
        planning.geometry_transforms.sequence += 1
    elif mismatch == "captured_ns":
        planning.geometry_transforms.captured_monotonic_ns += 1
    else:
        planning.publication.sim_tick += 1
    capture = _Capture(planning)

    with pytest.raises(NavigationWorldError) as raised:
        asyncio.run(
            NavigationWorldBuilder().build(
                capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(1.0, 0.0, 0.0),
                context_revision=71,
            )
        )

    assert raised.value.code is NavigationWorldErrorCode.CAPTURE_MISMATCH
    assert capture.resolve_calls == []


@pytest.mark.parametrize("failure_stage", ("resource_id", "read_span", "read", "close"))
def test_resource_descriptor_and_provider_failures_are_typed_and_close(failure_stage: str) -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    obstacle_entry, obstacle_ref, obstacle_resource = _mesh_entry(
        "geometry.obstacle.failure",
        "objects.failure",
        ((-0.1, -0.1, 0.0), (0.1, -0.1, 0.5), (0.0, 0.1, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    if failure_stage == "resource_id":
        obstacle_resource.descriptor.resource_id = "resource.wrong"
    elif failure_stage == "read_span":

        def fail_read_span(_offset: int) -> tuple[int, int]:
            raise RuntimeError("read span failed")

        obstacle_resource.descriptor.read_span = fail_read_span
    elif failure_stage == "read":

        def fail_read(_offset: int, _length: int) -> bytes:
            raise RuntimeError("read failed")

        obstacle_resource.read = fail_read
    else:

        def fail_close() -> None:
            obstacle_resource.closed = True
            raise RuntimeError("close failed")

        obstacle_resource.close = fail_close
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            (obstacle_entry, _pose(1.0, 0.0, 0.0)),
        ),
        refs=(obstacle_ref,),
    )
    capture = _Capture(planning, {obstacle_entry.geometry_id: obstacle_resource})

    with pytest.raises(NavigationWorldError) as raised:
        asyncio.run(
            NavigationWorldBuilder().build(
                capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(2.0, 0.0, 0.0),
                context_revision=73,
            )
        )

    assert raised.value.code is NavigationWorldErrorCode.RESOURCE_INVALID
    assert obstacle_resource.closed


def test_resolve_provider_exception_is_typed() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    obstacle_entry, obstacle_ref, _ = _mesh_entry(
        "geometry.obstacle.resolve_failure",
        "objects.resolve_failure",
        ((-0.1, -0.1, 0.0), (0.1, -0.1, 0.5), (0.0, 0.1, 0.5)),
        ((0, 1, 2),),
        world_filter,
    )
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            (obstacle_entry, _pose(1.0, 0.0, 0.0)),
        ),
        refs=(obstacle_ref,),
    )
    capture = _Capture(planning)

    with pytest.raises(NavigationWorldError) as raised:
        asyncio.run(
            NavigationWorldBuilder().build(
                capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(2.0, 0.0, 0.0),
                context_revision=79,
            )
        )

    assert raised.value.code is NavigationWorldErrorCode.RESOURCE_INVALID
    assert capture.resolve_calls == [obstacle_entry.geometry_id]


@pytest.mark.parametrize(
    "polygon",
    (
        ((-0.17, -0.11), (0.23, -0.04), (-0.02, 0.24)),
        ((-0.19, 0.02), (-0.04, -0.17), (0.21, -0.02), (0.07, 0.22)),
        ((-0.2, 0.0), (0.2, 0.0), (0.0, 0.0)),
    ),
)
def test_row_slab_raster_matches_exact_cell_intersection_reference(polygon) -> None:
    window = navigation_world_module._MapWindow(-0.25, -0.25, 12, 12)
    actual = [bytearray(window.width) for _ in range(window.height)]
    expected = [bytearray(window.width) for _ in range(window.height)]

    navigation_world_module._rasterize(
        actual,
        window,
        polygon,
        navigation_world_module._RasterBudget(),
    )
    first_column = max(
        0,
        math.floor((min(point[0] for point in polygon) - window.origin_x) / navigation_world_module._RESOLUTION_M),
    )
    last_column = min(
        window.width - 1,
        math.floor((max(point[0] for point in polygon) - window.origin_x) / navigation_world_module._RESOLUTION_M),
    )
    first_row = max(
        0,
        math.floor((min(point[1] for point in polygon) - window.origin_y) / navigation_world_module._RESOLUTION_M),
    )
    last_row = min(
        window.height - 1,
        math.floor((max(point[1] for point in polygon) - window.origin_y) / navigation_world_module._RESOLUTION_M),
    )
    for row in range(first_row, last_row + 1):
        minimum_y = window.origin_y + row * navigation_world_module._RESOLUTION_M
        for column in range(first_column, last_column + 1):
            minimum_x = window.origin_x + column * navigation_world_module._RESOLUTION_M
            bounds = (
                minimum_x,
                minimum_y,
                minimum_x + navigation_world_module._RESOLUTION_M,
                minimum_y + navigation_world_module._RESOLUTION_M,
            )
            if navigation_world_module._polygon_intersects_cell(polygon, bounds):
                expected[row][column] = 254

    assert actual == expected


def test_raster_cell_work_is_bounded_before_large_polygon_scan(monkeypatch) -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    monkeypatch.setattr(navigation_world_module, "_MAX_RASTER_CELL_TESTS", 1)
    planning = _planning(
        (
            (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
            (
                _inline_entry("geometry.large", "objects.large", InlineBox((10.0, 10.0, 1.0)), world_filter),
                _pose(1.0, 0.0, 0.5),
            ),
        )
    )
    capture = _Capture(planning)

    with pytest.raises(NavigationWorldError) as raised:
        asyncio.run(
            NavigationWorldBuilder().build(
                capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(2.0, 0.0, 0.0),
                context_revision=83,
            )
        )

    assert raised.value.code is NavigationWorldErrorCode.COSTMAP_LIMIT


@pytest.mark.parametrize("limit_kind", ("components", "vertices"))
def test_footprint_component_and_vertex_work_is_bounded(monkeypatch, limit_kind: str) -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    entries = [(_inline_entry("geometry.robot.first", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3))]
    if limit_kind == "components":
        monkeypatch.setattr(navigation_world_module, "_MAX_FOOTPRINT_COMPONENTS", 1)
        entries.append(
            (_inline_entry("geometry.robot.second", _ROBOT, InlineSphere(0.2), robot_filter), _pose(0.4, 0.0, 0.2))
        )
    else:
        monkeypatch.setattr(navigation_world_module, "_MAX_FOOTPRINT_VERTICES", 3)
    planning = _planning(tuple(entries))
    capture = _Capture(planning)

    with pytest.raises(NavigationWorldError) as raised:
        asyncio.run(
            NavigationWorldBuilder().build(
                capture,
                planning,
                robot_entity_id=_ROBOT,
                base_world=WorldSE2(0.0, 0.0, 0.0),
                goal_world=WorldSE2(1.0, 0.0, 0.0),
                context_revision=89,
            )
        )

    assert raised.value.code is NavigationWorldErrorCode.COSTMAP_LIMIT


def test_object_raster_cache_matches_rebuild_for_moves_removal_and_overlap():
    import random

    import fastsim_plugin_mission.navigation_world as world_module

    cache = world_module._ObstacleRasterCache()
    window = world_module._MapWindow(-1.0, -1.0, 80, 80)
    envelope = world_module._VerticalEnvelope(0.01, 1.0)
    cancellation = world_module._WorkCancellation(world_module.Event())
    rng = random.Random(19)
    entries = tuple(
        _inline_entry(f"box-{index}", "obstacle", InlineBox((0.3, 0.3, 0.3)), _filter("scene", "robot"))
        for index in range(6)
    )
    poses = {entry.geometry_id: _pose(0.5, 0.5, 0.3) for entry in entries}
    for iteration in range(20):
        active = entries[:rng.randint(0, len(entries))] if iteration else entries
        if active:
            poses[active[-1].geometry_id] = _pose(rng.uniform(0.0, 1.0), rng.uniform(0.0, 1.0), 0.3)
        cache.begin(window, ("generation-1",))
        for entry in active:
            cache.rasterize(entry, poses[entry.geometry_id], None, envelope, window,
                            world_module._RasterBudget(), cancellation)
        actual = cache.finish()
        reference = [bytearray(window.width) for _ in range(window.height)]
        world_module._select_and_rasterize_inline_obstacles(
            active, poses, envelope, reference, window, world_module._RasterBudget(), cancellation,
        )
        assert actual == reference
    assert cache.hits > 0
    cache.begin(window, ("generation-2",))
    assert not cache.entries and not any(any(row) for row in cache.finish())


def test_object_raster_cache_reuses_height_classification_but_updates_at_boundary():
    module = navigation_world_module
    cache = module._ObstacleRasterCache()
    window = module._MapWindow(-1.0, -1.0, 80, 80)
    cancellation = module._WorkCancellation(module.Event())
    entry = _inline_entry("box", "obstacle", InlineBox((0.3, 0.3, 0.4)), _filter("scene", "robot"))
    pose = _pose(0.5, 0.5, 0.5)
    for lower in (0.01, 0.02, 0.71, 0.72, 0.01):
        envelope = module._VerticalEnvelope(lower, 1.0)
        cache.begin(window, ("generation-1",))
        cache.rasterize(entry, pose, None, envelope, window, module._RasterBudget(), cancellation)
        actual = cache.finish()
        reference = [bytearray(window.width) for _ in range(window.height)]
        module._select_and_rasterize_inline_obstacles(
            (entry,), {entry.geometry_id: pose}, envelope, reference, window,
            module._RasterBudget(), cancellation,
        )
        assert actual == reference
    assert cache.hits == 2
    assert cache.updates == 3


def test_all_5017_relevant_meshes_are_admitted_without_larger_read_batches() -> None:
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter)
    far_meshes = tuple(
        _mesh_entry(
            f"geometry.far.{index:04d}",
            f"objects.far.{index:04d}",
            ((-0.1, -0.1, 0.0), (0.1, -0.1, 0.5), (0.0, 0.1, 0.5)),
            ((0, 1, 2),),
            world_filter,
        )
        for index in range(5_017)
    )
    planning = _planning(
        (
            (robot, _pose(0.0, 0.0, 0.3)),
            *((entry, _pose(1.0, 0.7, 0.0)) for index, (entry, _, _) in enumerate(far_meshes)),
        ),
        refs=tuple(ref for _, ref, _ in far_meshes),
    )
    capture = _Capture(
        planning,
        {entry.geometry_id: resource for entry, _, resource in far_meshes},
    )

    world = asyncio.run(
        NavigationWorldBuilder().build(
            capture,
            planning,
            robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0),
            goal_world=WorldSE2(1.0, 0.0, 0.0),
            context_revision=41,
        )
    )

    assert capture.resolve_calls == [entry.geometry_id for entry, _, _ in far_meshes]
    assert [len(batch) for batch in capture.batch_resolve_calls] == [4_096, 921]
    assert all(resource.closed for _, _, resource in far_meshes)
    assert len(world.provenance.geometry_ids) == 5_018
    assert len(world.provenance.resources) == 5_017


def _dense_room_capture(entry_count: int):
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(0.2), _filter("robot", "world"))
    entries = [(robot, _pose(0.0, 0.0, 0.35))]
    for index in range(entry_count - 1):
        obstacle = _inline_entry(
            f"geometry.static.{index:05d}", "environment.room", InlineBox((0.05, 0.05, 0.05)),
            _filter("world", "robot"),
        )
        entries.append((obstacle, _pose(1.0, 0.5, 0.35)))
    planning = _planning(tuple(entries))
    return planning, tuple(entry.geometry_id for entry, _ in entries)


@pytest.mark.parametrize("entry_count", (9003, 19528, 65536))
def test_dense_room_geometry_budget_retains_every_relevant_obstacle(entry_count: int) -> None:
    planning, geometry_ids = _dense_room_capture(entry_count)
    world = asyncio.run(NavigationWorldBuilder().build(
        _Capture(planning), planning, robot_entity_id=_ROBOT,
        base_world=WorldSE2(0.0, 0.0, 0.0), goal_world=WorldSE2(2.0, 0.0, 0.0), context_revision=31,
    ))
    assert len(world.provenance.geometry_ids) == entry_count
    assert set(world.provenance.geometry_ids) == set(geometry_ids)
    assert _cell(world.costmap, 1.0, 0.5) == 254


def test_dense_room_geometry_budget_still_rejects_above_fixed_capacity() -> None:
    planning, _ = _dense_room_capture(65537)
    with pytest.raises(NavigationWorldError, match="geometry count 65537 exceeds the limit 65536") as failure:
        asyncio.run(NavigationWorldBuilder().build(
            _Capture(planning), planning, robot_entity_id=_ROBOT,
            base_world=WorldSE2(0.0, 0.0, 0.0), goal_world=WorldSE2(2.0, 0.0, 0.0), context_revision=31,
        ))
    assert failure.value.code == NavigationWorldErrorCode.COSTMAP_LIMIT


@pytest.mark.parametrize("scale", ((1.0, 1.0, 1.0), (0.001, 1.7, 6.0)))
@pytest.mark.parametrize("translation", ((0.0, 0.0, 0.0), (-1234.5, 99.9, 7.25)))
@pytest.mark.parametrize("quaternion", (
    (0.0, 0.0, 0.0, 1.0),
    (0.0, 0.0, math.sin(0.37), math.cos(0.37)),
    (math.sqrt(0.5), 0.5, 0.5, 0.0),
))
def test_mesh_vertex_transform_preserves_canonical_point_bits(scale, translation, quaternion) -> None:
    entry = replace(
        _inline_entry("geometry.mesh.transform", "environment.room", InlineSphere(0.1),
                      _filter("world", "robot")),
        scale_xyz=scale,
    )
    pose = Pose("world", translation, quaternion)
    points = ((0.0, -0.0, 0.0), (1e-200, -1e-200, 2e-200),
              (1e100, -1e100, 0.125), (-1.25, 2.75, -3.125), (0.1, 0.2, 0.3))
    mesh = navigation_world_module._Mesh(points, ())
    expected = tuple(navigation_world_module._transform_point(pose, (
        point[0] * scale[0], point[1] * scale[1], point[2] * scale[2],
    )) for point in points)
    actual = navigation_world_module._mesh_world_vertices(entry, pose, mesh)
    assert tuple(struct.pack("!ddd", *point) for point in actual) == tuple(
        struct.pack("!ddd", *point) for point in expected)


@pytest.mark.parametrize("count", (0, 1, 4095, 4096, 4097, 8192, 8193))
def test_mesh_vertex_transform_retains_cancellation_check_boundaries(count) -> None:
    class RecordingCancellation(navigation_world_module._WorkCancellation):
        def __init__(self):
            super().__init__(Event())
            self.checks = 0

        def check(self):
            self.checks += 1
            super().check()

    entry = _inline_entry("geometry.mesh.cancel", "environment.room", InlineSphere(0.1),
                          _filter("world", "robot"))
    mesh = navigation_world_module._Mesh(((1.0, 2.0, 3.0),) * count, ())
    cancellation = RecordingCancellation()
    result = navigation_world_module._mesh_world_vertices(entry, _pose(0.0, 0.0, 0.0), mesh, cancellation)
    assert len(result) == count
    assert cancellation.checks == (count + 4095) // 4096


def test_mesh_vertex_transform_propagates_mid_mesh_cancellation() -> None:
    class CancellingAfterFirstBlock(navigation_world_module._WorkCancellation):
        def __init__(self):
            super().__init__(Event())
            self.checks = 0

        def check(self):
            self.checks += 1
            if self.checks == 2:
                self.event.set()
            super().check()

    entry = _inline_entry("geometry.mesh.cancel", "environment.room", InlineSphere(0.1),
                          _filter("world", "robot"))
    mesh = navigation_world_module._Mesh(((1.0, 2.0, 3.0),) * 8193, ())
    cancellation = CancellingAfterFirstBlock()
    with pytest.raises(navigation_world_module._WorkerCancelled):
        navigation_world_module._mesh_world_vertices(entry, _pose(0.0, 0.0, 0.0), mesh, cancellation)
    assert cancellation.checks == 2
