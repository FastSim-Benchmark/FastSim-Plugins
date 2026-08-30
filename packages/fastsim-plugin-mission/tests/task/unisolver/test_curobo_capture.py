from __future__ import annotations

import asyncio
import hashlib
import struct
from dataclasses import replace
from threading import Event, get_ident
from types import SimpleNamespace

import pytest
from fastsim.api.geometry import (
    CollisionFilterMetadata,
    GeometryAttachmentRecord,
    GeometryAxis,
    GeometryAxisConvention,
    GeometryCatalogEntry,
    GeometryContentProfile,
    GeometryDType,
    GeometryLocalPose,
    GeometryLocatorScheme,
    GeometryMotionClass,
    GeometryPurpose,
    GeometryRepresentation,
    GeometryResourceLeaseDescriptor,
    GeometryResourceReadResult,
    GeometryStorageKind,
    GeometryTransform,
    InlineBox,
    InlineCompound,
    InlineCompoundPart,
    InlineCylinder,
    InlineHalfspace,
    MeshResourceSchema,
    ScopedResourceLocator,
    SignedGeometryAxis,
)
from fastsim.api.planning import PlanningGeometryResourceRef
from fastsim.api.scene import ArticulationState, EntityState, LinkState, Pose, Twist

from fastsim_plugin_mission.navigation_scale import NavigationEntityScales
from fastsim_plugin_mission.task.unisolver.arm.model import (
    ArmSolverModelDescriptor,
    ArmSolverReferenceLink,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo import capture as capture_module
from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    CollisionSphereTemplate,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
    CuroboCaptureError,
    DirectoryMeshArtifactStore,
    RobotAlignmentSource,
    alignment_source_from_model_descriptor,
    capture_curobo_projection,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.world import (
    CuroboWorldMaterializer,
)
from fastsim_plugin_mission.task.unisolver.core.geometry import Cuboid, TriangleMesh
from fastsim_plugin_mission.task.unisolver.core.models import Transform

RUN = "run.capture"
PLAN = "a" * 64
CATALOG = "b" * 64
MODEL = "c" * 64
LAYOUT = "d" * 64
WORLD = "frame.world"
ROBOT = "robots.g2"
LINK = "robots.g2/base_link"
CARRIER_LINK = "robots.g2/base_x_link"
ROOT_LINK = "mobile_base_link"
JOINT_ID = "robots.g2/joints/arm_1"
JOINT_NAME = "arm_1_joint"
CARRIER_JOINT_ID = "robots.g2/joints/carrier_x"
CARRIER_JOINT_NAME = "carrier_x_joint"


def _pose(x: float, y: float, z: float, *, frame: str = WORLD) -> Pose:
    return Pose(frame, (x, y, z), (0.0, 0.0, 0.0, 1.0))


def _twist() -> Twist:
    return Twist(WORLD, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))


def _filter(layer: str, *collides_with: str) -> CollisionFilterMetadata:
    return CollisionFilterMetadata(layer, tuple(sorted(collides_with)))


@pytest.mark.parametrize(
    ("axis", "axial_index"),
    ((GeometryAxis.X, 0), (GeometryAxis.Y, 1), (GeometryAxis.Z, 2)),
)
def test_inline_cylinder_axis_is_preserved_in_shape_pose_and_mesh(
    axis: GeometryAxis,
    axial_index: int,
) -> None:
    primitive = InlineCylinder(0.1, 0.4, axis)
    shape = capture_module._primitive_shape(primitive, (1.0, 1.0, 1.0))
    pose = capture_module._primitive_axis_pose(primitive)
    mesh = capture_module._transform_mesh(
        capture_module._primitive_mesh(shape),
        pose,
    )
    bounds = tuple(
        (
            min(vertex[index] for vertex in mesh.vertices),
            max(vertex[index] for vertex in mesh.vertices),
        )
        for index in range(3)
    )

    assert bounds[axial_index] == pytest.approx((-0.2, 0.2))
    for radial_index in {0, 1, 2} - {axial_index}:
        assert bounds[radial_index][0] < -0.1
        assert bounds[radial_index][1] > 0.1


def _inline(
    geometry_id: str,
    entity_id: str,
    shape: InlineBox | InlineCompound | InlineHalfspace,
    collision_filter: CollisionFilterMetadata,
    *,
    purpose: GeometryPurpose = GeometryPurpose.COLLISION,
    link_id: str | None = None,
    local_x: float = 0.0,
) -> GeometryCatalogEntry:
    representation = GeometryRepresentation.HALFSPACE if type(shape) is InlineHalfspace else shape.representation
    return GeometryCatalogEntry(
        geometry_id=geometry_id,
        entity_id=entity_id,
        link_id=link_id,
        purpose=purpose,
        representation=representation,
        local_pose=_pose(local_x, 0.0, 0.0, frame=f"frame.{entity_id}"),
        scale_xyz=(1.0, 1.0, 1.0),
        motion_class=GeometryMotionClass.KINEMATIC,
        collision_filter=collision_filter,
        provenance_sha256="e" * 64,
        inline=shape,
    )


def _mesh(
    geometry_id: str,
    entity_id: str,
    collision_filter: CollisionFilterMetadata,
) -> tuple[GeometryCatalogEntry, PlanningGeometryResourceRef, bytes, MeshResourceSchema]:
    vertices = ((0.0, 0.0, 0.0), (0.2, 0.0, 0.0), (0.0, 0.2, 0.0))
    triangles = ((0, 1, 2),)
    payload = b"".join(struct.pack("<3f", *vertex) for vertex in vertices)
    payload += b"".join(struct.pack("<3I", *triangle) for triangle in triangles)
    digest = hashlib.sha256(payload).hexdigest()
    entry = GeometryCatalogEntry(
        geometry_id=geometry_id,
        entity_id=entity_id,
        link_id=None,
        purpose=GeometryPurpose.COLLISION,
        representation=GeometryRepresentation.TRIANGLE_MESH,
        local_pose=_pose(0.0, 0.0, 0.0, frame=f"frame.{entity_id}"),
        scale_xyz=(1.0, 1.0, 1.0),
        motion_class=GeometryMotionClass.STATIC,
        collision_filter=collision_filter,
        provenance_sha256="f" * 64,
        resource_id=f"resource.{geometry_id}",
        sha256=digest,
        content_profile=GeometryContentProfile.MESH_RAW_LE_V1,
    )
    ref = PlanningGeometryResourceRef(
        f"ref.{geometry_id}",
        geometry_id,
        GeometryRepresentation.TRIANGLE_MESH,
        GeometryContentProfile.MESH_RAW_LE_V1,
        digest,
        5,
        7,
    )
    schema = MeshResourceSchema(GeometryDType.FLOAT32, (3, 3), GeometryDType.UINT32, (1, 3))
    return entry, ref, payload, schema


class _Batch:
    def __init__(self, descriptors, payloads) -> None:
        self.descriptors = descriptors
        self._payloads = payloads
        self.closed = False

    def read(self, geometry_id, offset=0, length=None):
        payload = self._payloads[geometry_id]
        return payload[offset:] if length is None else payload[offset : offset + length]

    def read_many(self, requests, *, max_total_bytes):
        assert sum(request.length or 0 for request in requests) <= max_total_bytes
        return tuple(
            GeometryResourceReadResult(request, self.read(request.geometry_id, request.offset, request.length))
            for request in requests
        )

    def close(self) -> None:
        self.closed = True


class _Resolver:
    def __init__(self, descriptors=(), payloads=None) -> None:
        self.descriptors = descriptors
        self.payloads = {} if payloads is None else payloads
        self.calls = []
        self.batch = None

    async def resolve_many(self, refs=None, *, timeout=None):
        self.calls.append(tuple(ref.geometry_id for ref in refs or ()))
        self.batch = _Batch(self.descriptors, self.payloads)
        return self.batch


def _descriptor(ref: PlanningGeometryResourceRef, payload: bytes, schema: MeshResourceSchema):
    return GeometryResourceLeaseDescriptor(
        run_id=RUN,
        plan_digest=PLAN,
        generation=3,
        catalog_revision=5,
        geometry_revision=7,
        catalog_content_sha256=CATALOG,
        lease_token="lease-mesh",
        resource_id=f"resource.{ref.geometry_id}",
        geometry_id=ref.geometry_id,
        representation=ref.representation,
        storage_kind=GeometryStorageKind.PROVIDER_STREAM,
        locator=ScopedResourceLocator(GeometryLocatorScheme.PROVIDER_STREAM, "mesh-stream"),
        format=ref.content_profile,
        units="m",
        axis_convention=GeometryAxisConvention(
            SignedGeometryAxis.POSITIVE_Z,
            SignedGeometryAxis.POSITIVE_X,
        ),
        schema=schema,
        byte_size=len(payload),
        sha256=ref.sha256,
    )


def _planning(*, halfspace: bool = False, missing_ref: bool = False):
    robot_filter = _filter("robot", "world")
    world_filter = _filter("world", "robot")
    entries = [
        _inline("geometry.robot", ROBOT, InlineBox((0.5, 0.4, 0.3)), robot_filter, link_id=LINK),
        _inline("geometry.payload-a", "objects.payload-a", InlineBox((0.1, 0.1, 0.1)), robot_filter),
        _inline("geometry.payload-b", "objects.payload-b", InlineBox((0.1, 0.1, 0.1)), robot_filter),
        _inline("geometry.scaled-box", "objects.scaled-box", InlineBox((1.0, 0.5, 0.2)), world_filter, local_x=0.5),
        _inline("geometry.one-way", "objects.one-way", InlineBox((1.0, 1.0, 1.0)), _filter("world")),
        _inline(
            "geometry.visual",
            "objects.visual",
            InlineBox((1.0, 1.0, 1.0)),
            world_filter,
            purpose=GeometryPurpose.VISUAL,
        ),
    ]
    if halfspace:
        entries.append(_inline("geometry.ground", "objects.ground", InlineHalfspace(), world_filter))
        ref = None
        payload = None
        schema = None
    else:
        mesh_entry, ref, payload, schema = _mesh("geometry.far-mesh", "objects.far-mesh", world_filter)
        entries.append(mesh_entry)
    entries.sort(key=lambda item: item.geometry_id)
    poses = {
        "geometry.robot": _pose(0.0, 0.0, 0.0),
        "geometry.payload-a": _pose(0.2, 0.0, 0.0),
        "geometry.payload-b": _pose(0.4, 0.0, 0.0),
        "geometry.scaled-box": _pose(10.5, 0.0, 0.0),
        "geometry.one-way": _pose(2.0, 0.0, 0.0),
        "geometry.visual": _pose(1.0, 0.0, 0.0),
        "geometry.ground": _pose(0.0, 0.0, 0.0),
        "geometry.far-mesh": _pose(25.0, 0.0, 0.0),
    }
    geometry_transforms = SimpleNamespace(
        catalog_revision=5,
        geometry_revision=7,
        catalog_content_sha256=CATALOG,
        world_revision=11,
        world_frame_id=WORLD,
        sequence=17,
        sim_time_s=0.2,
        attachment_revision=13,
        transforms=tuple(GeometryTransform(entry.geometry_id, poses[entry.geometry_id]) for entry in entries),
        attachments=(
            GeometryAttachmentRecord(
                "attachment-a",
                ROBOT,
                "objects.payload-a",
                f"frame.{LINK}",
                "frame.objects.payload-a",
                _pose(0.2, 0.0, 0.0, frame=f"frame.{LINK}"),
                ("geometry.payload-a",),
                parent_link_id=LINK,
            ),
            GeometryAttachmentRecord(
                "attachment-b",
                "objects.payload-a",
                "objects.payload-b",
                "frame.objects.payload-a",
                "frame.objects.payload-b",
                _pose(0.2, 0.0, 0.0, frame="frame.objects.payload-a"),
                ("geometry.payload-b",),
            ),
        ),
    )
    entity_ids = (
        ROBOT,
        "objects.payload-a",
        "objects.payload-b",
        "objects.scaled-box",
        "objects.one-way",
        "objects.visual",
    )
    if halfspace:
        entity_ids += ("objects.ground",)
    else:
        entity_ids += ("objects.far-mesh",)
    entity_positions = {
        ROBOT: 0.0,
        "objects.payload-a": 0.2,
        "objects.payload-b": 0.4,
        "objects.scaled-box": 10.0,
        "objects.one-way": 2.0,
        "objects.visual": 1.0,
        "objects.ground": 0.0,
        "objects.far-mesh": 25.0,
    }
    scene_state = SimpleNamespace(
        entity_states=tuple(
            EntityState(entity_id, _pose(entity_positions[entity_id], 0.0, 0.0), _twist()) for entity_id in entity_ids
        ),
        link_states=(
            LinkState(LINK, _pose(0.3, 0.0, 0.0), _twist()),
            LinkState(CARRIER_LINK, _pose(0.1, 0.0, 0.0), _twist()),
        ),
        articulation_states=(
            ArticulationState(
                ROBOT,
                (CARRIER_JOINT_ID, JOINT_ID),
                (4.2, 0.25),
                (0.0, 0.0),
                ("m", "rad"),
                ("m/s", "rad/s"),
            ),
        ),
    )
    planning = SimpleNamespace(
        profile="collision-aware",
        run_id=RUN,
        plan_digest=PLAN,
        generation=3,
        geometry_catalog=SimpleNamespace(
            entries=tuple(entries),
            catalog_revision=5,
            geometry_revision=7,
            content_sha256=CATALOG,
            world_revision=11,
        ),
        geometry_transforms=geometry_transforms,
        geometry_resources=() if missing_ref or ref is None else (ref,),
        scene_state=scene_state,
        scene_catalog=SimpleNamespace(
            links=(
                SimpleNamespace(
                    entity_id=ROBOT,
                    link_id=LINK,
                    authored_name=ROOT_LINK,
                ),
                SimpleNamespace(
                    entity_id=ROBOT,
                    link_id=CARRIER_LINK,
                    authored_name="base_x_link",
                ),
            ),
            articulations=(
                SimpleNamespace(
                    entity_id=ROBOT,
                    joints=(
                        SimpleNamespace(
                            joint_id=CARRIER_JOINT_ID,
                            authored_name=CARRIER_JOINT_NAME,
                        ),
                        SimpleNamespace(
                            joint_id=JOINT_ID,
                            authored_name=JOINT_NAME,
                        ),
                    ),
                ),
            ),
        ),
        frame_catalog=SimpleNamespace(),
        frame_transforms=(
            SimpleNamespace(
                target_frame=WORLD,
                source_frame="frame.objects.scaled-box",
                target_T_source=_pose(10.0, 0.0, 0.0),
            ),
        ),
    )
    return planning, ref, payload, schema


def _source() -> RobotAlignmentSource:
    return RobotAlignmentSource(
        MODEL,
        LAYOUT,
        ROOT_LINK,
        (JOINT_NAME,),
        (CollisionSphereTemplate("sphere-0", ROOT_LINK, (0.0, 0.0, 0.0), 0.2),),
    )


def test_alignment_source_factory_preserves_backend_model_and_joint_order() -> None:
    descriptor = ArmSolverModelDescriptor(
        "curobo:g2",
        MODEL,
        ROOT_LINK,
        (JOINT_NAME, "arm_2_joint"),
        (ArmSolverReferenceLink(ROOT_LINK, Transform()),),
    )
    spheres = (CollisionSphereTemplate("sphere-0", ROOT_LINK, (0.0, 0.0, 0.0), 0.2),)

    source = alignment_source_from_model_descriptor(descriptor, spheres)

    assert source.model_sha256 == MODEL
    assert source.root_link == ROOT_LINK
    assert source.joint_ids == descriptor.joint_names
    assert len(source.joint_layout_sha256) == 64
    assert source.sphere_templates is spheres


def test_capture_projects_all_filtered_obstacles_without_repeating_three_metre_filter(tmp_path) -> None:
    planning, ref, payload, schema = _planning()
    assert ref is not None and payload is not None and schema is not None
    descriptor = _descriptor(ref, payload, schema)
    resolver = _Resolver((descriptor,), {ref.geometry_id: payload})

    result = asyncio.run(
        capture_curobo_projection(
            planning,
            resolver,
            NavigationEntityScales({"objects.scaled-box": 2.0}),
            robot_entity_id=ROBOT,
            alignment_source=_source(),
            mesh_store=DirectoryMeshArtifactStore(tmp_path),
        )
    )

    assert {item.object_id for item in result.collision_world.objects} == {
        "objects.scaled-box",
        "objects.far-mesh",
    }
    assert result.excluded_payload_entity_ids == ("objects.payload-a", "objects.payload-b")
    assert {item.object_id for item in result.attachments.attachments} == {
        "objects.payload-a",
        "objects.payload-b",
    }
    assert {item.robot_link for item in result.attachments.attachments} == {LINK}
    assert result.robot_root.pose.position == (0.3, 0.0, 0.0)
    assert result.simulator_alignment.solver_root_world_pose.position_m == (0.3, 0.0, 0.0)
    assert tuple(item.link_id for item in result.simulator_alignment.link_world_poses) == (ROOT_LINK,)
    assert result.simulator_alignment.expected_obstacle_ids == (
        "geometry.far-mesh",
        "geometry.scaled-box",
    )
    assert result.simulator_alignment.identity.model_sha256 == MODEL
    box_object = next(item for item in result.collision_world.objects if item.object_id == "objects.scaled-box")
    box = box_object.links[0].collisions[0]
    assert isinstance(box.geometry, Cuboid)
    assert box.geometry.size == (2.0, 1.0, 0.4)
    assert box.local_pose.position == (1.0, 0.0, 0.0)
    mesh_object = next(item for item in result.collision_world.objects if item.object_id == "objects.far-mesh")
    mesh = mesh_object.links[0].collisions[0].geometry
    assert isinstance(mesh, TriangleMesh)
    assert mesh.bounding_radius == pytest.approx(0.2)
    assert (tmp_path / f"{ref.sha256}.obj").is_file()
    assert resolver.calls == [("geometry.far-mesh",)]
    assert resolver.batch is not None and resolver.batch.closed


@pytest.mark.parametrize("scale", (0.1, 0.12))
def test_scaled_mesh_bound_is_applied_once_at_three_metre_filter_boundary(
    tmp_path,
    scale: float,
) -> None:
    planning, ref, payload, schema = _planning()
    assert ref is not None and payload is not None and schema is not None
    planning.geometry_catalog.entries = tuple(
        replace(entry, scale_xyz=(scale, scale, scale)) if entry.geometry_id == "geometry.far-mesh" else entry
        for entry in planning.geometry_catalog.entries
    )
    boundary_x = 0.3 + 3.0 + 0.2 * scale
    planning.geometry_transforms.transforms = tuple(
        replace(transform, world_pose=_pose(boundary_x, 0.0, 0.0))
        if transform.geometry_id == "geometry.far-mesh"
        else transform
        for transform in planning.geometry_transforms.transforms
    )
    planning.scene_state.entity_states = tuple(
        replace(state, pose=_pose(boundary_x, 0.0, 0.0)) if state.entity_id == "objects.far-mesh" else state
        for state in planning.scene_state.entity_states
    )
    resolver = _Resolver((_descriptor(ref, payload, schema),), {ref.geometry_id: payload})

    result = asyncio.run(
        capture_curobo_projection(
            planning,
            resolver,
            NavigationEntityScales({}),
            robot_entity_id=ROBOT,
            alignment_source=_source(),
            mesh_store=DirectoryMeshArtifactStore(tmp_path),
        )
    )

    mesh_object = next(item for item in result.collision_world.objects if item.object_id == "objects.far-mesh")
    mesh = mesh_object.links[0].collisions[0].geometry
    assert isinstance(mesh, TriangleMesh)
    assert mesh.scale == (scale, scale, scale)
    assert mesh.bounding_radius == pytest.approx(0.2)

    class _NativeWorldConfig:
        @classmethod
        def from_dict(cls, value):
            return value

    materialized = CuroboWorldMaterializer(_NativeWorldConfig).materialize_with_facts(
        result.collision_world,
        result.robot_root,
        filter_radius=3.0,
    )
    assert "geometry.far-mesh" in {item.collision_id for item in materialized.geometries}


def test_capture_keeps_event_loop_responsive_during_blocking_resource_work(
    monkeypatch,
    tmp_path,
) -> None:
    planning, ref, payload, schema = _planning()
    assert ref is not None and payload is not None and schema is not None
    entered = Event()
    release = Event()
    read_thread_ids: list[int] = []
    decode_thread_ids: list[int] = []
    materialize_thread_ids: list[int] = []
    transform_thread_ids: list[int] = []

    class BlockingBatch(_Batch):
        def read_many(self, requests, *, max_total_bytes):
            read_thread_ids.append(get_ident())
            entered.set()
            if not release.wait(timeout=1.0):
                raise AssertionError("event-loop heartbeat did not run during resource read")
            return super().read_many(requests, max_total_bytes=max_total_bytes)

    class BlockingResolver(_Resolver):
        async def resolve_many(self, refs=None, *, timeout=None):
            self.calls.append(tuple(ref.geometry_id for ref in refs or ()))
            self.batch = BlockingBatch(self.descriptors, self.payloads)
            return self.batch

    class RecordingStore:
        def __init__(self) -> None:
            self._delegate = DirectoryMeshArtifactStore(tmp_path)

        def materialize_obj(self, mesh_sha256, vertices_m, triangles):
            materialize_thread_ids.append(get_ident())
            return self._delegate.materialize_obj(mesh_sha256, vertices_m, triangles)

    original_decode = capture_module._decode_mesh
    original_transform = capture_module._transform_mesh

    def recording_decode(data, descriptor):
        decode_thread_ids.append(get_ident())
        return original_decode(data, descriptor)

    def recording_transform(mesh, transform):
        transform_thread_ids.append(get_ident())
        return original_transform(mesh, transform)

    monkeypatch.setattr(capture_module, "_decode_mesh", recording_decode)
    monkeypatch.setattr(capture_module, "_transform_mesh", recording_transform)

    async def forbidden_to_thread(*_args, **_kwargs):
        raise AssertionError("cuRobo capture work must not use asyncio's default executor")

    monkeypatch.setattr(asyncio, "to_thread", forbidden_to_thread)
    resolver = BlockingResolver((_descriptor(ref, payload, schema),), {ref.geometry_id: payload})

    async def scenario() -> tuple[int, int]:
        event_loop_thread_id = get_ident()
        heartbeat_count = 0

        async def heartbeat() -> None:
            nonlocal heartbeat_count
            while not entered.is_set():
                await asyncio.sleep(0)
            heartbeat_count += 1
            release.set()

        heartbeat_task = asyncio.create_task(heartbeat())
        await capture_curobo_projection(
            planning,
            resolver,
            NavigationEntityScales({}),
            robot_entity_id=ROBOT,
            alignment_source=_source(),
            mesh_store=RecordingStore(),
        )
        await heartbeat_task
        return event_loop_thread_id, heartbeat_count

    event_loop_thread_id, heartbeat_count = asyncio.run(scenario())

    assert heartbeat_count == 1
    assert read_thread_ids and event_loop_thread_id not in read_thread_ids
    assert decode_thread_ids and event_loop_thread_id not in decode_thread_ids
    assert materialize_thread_ids and event_loop_thread_id not in materialize_thread_ids
    assert transform_thread_ids and event_loop_thread_id not in transform_thread_ids
    assert resolver.batch is not None and resolver.batch.closed


def test_capture_cancellation_drains_resource_worker_and_closes_batch(monkeypatch, tmp_path) -> None:
    planning, ref, payload, schema = _planning()
    assert ref is not None and payload is not None and schema is not None
    entered = Event()
    release = Event()

    class BlockingBatch(_Batch):
        def read_many(self, requests, *, max_total_bytes):
            entered.set()
            if not release.wait(timeout=1.0):
                raise AssertionError("test did not release resource worker")
            return super().read_many(requests, max_total_bytes=max_total_bytes)

    class BlockingResolver(_Resolver):
        async def resolve_many(self, refs=None, *, timeout=None):
            self.calls.append(tuple(ref.geometry_id for ref in refs or ()))
            self.batch = BlockingBatch(self.descriptors, self.payloads)
            return self.batch

    resolver = BlockingResolver((_descriptor(ref, payload, schema),), {ref.geometry_id: payload})

    async def forbidden_to_thread(*_args, **_kwargs):
        raise AssertionError("cuRobo capture work must not use asyncio's default executor")

    monkeypatch.setattr(asyncio, "to_thread", forbidden_to_thread)

    async def scenario() -> None:
        capture = asyncio.create_task(
            capture_curobo_projection(
                planning,
                resolver,
                NavigationEntityScales({}),
                robot_entity_id=ROBOT,
                alignment_source=_source(),
                mesh_store=DirectoryMeshArtifactStore(tmp_path),
            )
        )
        while not entered.is_set():
            await asyncio.sleep(0)
        capture.cancel()
        await asyncio.sleep(0)
        assert not capture.done()
        capture.cancel()
        await asyncio.sleep(0)
        assert not capture.done()
        release.set()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(capture, timeout=1.0)

    asyncio.run(scenario())

    assert resolver.batch is not None and resolver.batch.closed


def test_capture_cancellation_drains_projection_assembly_worker(tmp_path) -> None:
    planning, ref, payload, schema = _planning()
    assert ref is not None and payload is not None and schema is not None
    entered = Event()
    release = Event()

    class BlockingStore:
        def __init__(self) -> None:
            self._delegate = DirectoryMeshArtifactStore(tmp_path)

        def materialize_obj(self, mesh_sha256, vertices_m, triangles):
            entered.set()
            if not release.wait(timeout=1.0):
                raise AssertionError("test did not release projection worker")
            return self._delegate.materialize_obj(mesh_sha256, vertices_m, triangles)

    resolver = _Resolver((_descriptor(ref, payload, schema),), {ref.geometry_id: payload})

    async def scenario() -> None:
        capture = asyncio.create_task(
            capture_curobo_projection(
                planning,
                resolver,
                NavigationEntityScales({}),
                robot_entity_id=ROBOT,
                alignment_source=_source(),
                mesh_store=BlockingStore(),
            )
        )
        while not entered.is_set():
            await asyncio.sleep(0)
        capture.cancel()
        await asyncio.sleep(0)
        assert not capture.done()
        release.set()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(capture, timeout=1.0)

    asyncio.run(scenario())

    assert (tmp_path / f"{ref.sha256}.obj").is_file()


def test_compound_collision_parts_keep_exact_ids_through_radius_materialization(
    tmp_path,
) -> None:
    planning, ref, payload, schema = _planning()
    assert ref is not None and payload is not None and schema is not None
    entries = tuple(
        replace(
            entry,
            representation=GeometryRepresentation.COMPOUND,
            inline=InlineCompound(
                (
                    InlineCompoundPart(
                        "far-part",
                        GeometryLocalPose(
                            (-4.0, 0.0, 0.0),
                            (0.0, 0.0, 0.0, 1.0),
                        ),
                        (1.0, 1.0, 1.0),
                        InlineBox((0.2, 0.2, 0.2)),
                    ),
                    InlineCompoundPart(
                        "near-part",
                        GeometryLocalPose(
                            (-8.5, 0.0, 0.0),
                            (0.0, 0.0, 0.0, 1.0),
                        ),
                        (1.0, 1.0, 1.0),
                        InlineBox((0.2, 0.2, 0.2)),
                    ),
                )
            ),
        )
        if entry.geometry_id == "geometry.scaled-box"
        else entry
        for entry in planning.geometry_catalog.entries
    )
    planning.geometry_catalog.entries = entries
    resolver = _Resolver(
        (_descriptor(ref, payload, schema),),
        {ref.geometry_id: payload},
    )

    result = asyncio.run(
        capture_curobo_projection(
            planning,
            resolver,
            NavigationEntityScales({}),
            robot_entity_id=ROBOT,
            alignment_source=_source(),
            mesh_store=DirectoryMeshArtifactStore(tmp_path),
        )
    )

    expected_ids = (
        "geometry.far-mesh",
        "geometry.scaled-box/far-part",
        "geometry.scaled-box/near-part",
    )
    assert result.simulator_alignment.expected_obstacle_ids == expected_ids
    assert tuple(item.geometry_id for item in result.simulator_alignment.obstacle_meshes) == expected_ids

    class _NativeWorldConfig:
        @classmethod
        def from_dict(cls, value):
            return value

    materialized = CuroboWorldMaterializer(_NativeWorldConfig).materialize_with_facts(
        result.collision_world,
        result.robot_root,
        filter_radius=3.0,
    )
    admitted_ids = tuple(sorted(item.collision_id for item in materialized.geometries))

    assert admitted_ids == ("geometry.scaled-box/near-part",)
    assert set(admitted_ids) | (set(expected_ids) - set(admitted_ids)) == set(expected_ids)


def test_missing_resource_ref_fails_closed_without_resolver_call(tmp_path) -> None:
    planning, _, _, _ = _planning(missing_ref=True)
    resolver = _Resolver()

    with pytest.raises(CuroboCaptureError, match="no captured ref"):
        asyncio.run(
            capture_curobo_projection(
                planning,
                resolver,
                NavigationEntityScales({}),
                robot_entity_id=ROBOT,
                alignment_source=_source(),
                mesh_store=DirectoryMeshArtifactStore(tmp_path),
            )
        )


def test_corrupt_resource_digest_fails_closed_and_closes_batch(tmp_path) -> None:
    planning, ref, payload, schema = _planning()
    assert ref is not None and payload is not None and schema is not None
    resolver = _Resolver((_descriptor(ref, payload, schema),), {ref.geometry_id: payload[:-1] + b"x"})

    with pytest.raises(CuroboCaptureError, match="failed verification"):
        asyncio.run(
            capture_curobo_projection(
                planning,
                resolver,
                NavigationEntityScales({}),
                robot_entity_id=ROBOT,
                alignment_source=_source(),
                mesh_store=DirectoryMeshArtifactStore(tmp_path),
            )
        )
    assert resolver.batch is not None and resolver.batch.closed


def test_halfspace_is_rejected_instead_of_silently_approximated(tmp_path) -> None:
    planning, _, _, _ = _planning(halfspace=True)

    with pytest.raises(CuroboCaptureError, match="halfspace"):
        asyncio.run(
            capture_curobo_projection(
                planning,
                _Resolver(),
                NavigationEntityScales({}),
                robot_entity_id=ROBOT,
                alignment_source=_source(),
                mesh_store=DirectoryMeshArtifactStore(tmp_path),
            )
        )


def test_attachment_collision_coverage_is_required(tmp_path) -> None:
    planning, ref, payload, schema = _planning()
    assert ref is not None and payload is not None and schema is not None
    attachment = planning.geometry_transforms.attachments[0]
    planning.geometry_transforms.attachments = (
        replace(attachment, geometry_ids=("geometry.robot",)),
        planning.geometry_transforms.attachments[1],
    )

    with pytest.raises(CuroboCaptureError, match="do not cover payload"):
        asyncio.run(
            capture_curobo_projection(
                planning,
                _Resolver((_descriptor(ref, payload, schema),), {ref.geometry_id: payload}),
                NavigationEntityScales({}),
                robot_entity_id=ROBOT,
                alignment_source=_source(),
                mesh_store=DirectoryMeshArtifactStore(tmp_path),
            )
        )


def test_captured_joint_order_must_match_digest_pinned_solver_layout(tmp_path) -> None:
    planning, ref, payload, schema = _planning()
    assert ref is not None and payload is not None and schema is not None
    wrong_source = RobotAlignmentSource(
        MODEL,
        LAYOUT,
        ROOT_LINK,
        ("different-joint",),
        (CollisionSphereTemplate("sphere-0", ROOT_LINK, (0.0, 0.0, 0.0), 0.2),),
    )

    with pytest.raises(CuroboCaptureError, match="solver joint names"):
        asyncio.run(
            capture_curobo_projection(
                planning,
                _Resolver((_descriptor(ref, payload, schema),), {ref.geometry_id: payload}),
                NavigationEntityScales({}),
                robot_entity_id=ROBOT,
                alignment_source=wrong_source,
                mesh_store=DirectoryMeshArtifactStore(tmp_path),
            )
        )
