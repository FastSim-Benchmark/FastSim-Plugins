"""Public Scene/Frame/Geometry contracts, real raw-LE leases, no native handles."""

import hashlib
import math
from dataclasses import FrozenInstanceError, replace

import numpy as np
import pytest

from fastsim.api.frames import FrameCatalogSnapshot, FrameDescriptor, FrameKind
from fastsim.api.geometry import (
    CollisionFilterMetadata, GeometryAxisConvention, GeometryCapabilities,
    GeometryCatalogEntry, GeometryCatalogSnapshot, GeometryContentProfile,
    GeometryDType, GeometryLocatorScheme, GeometryMotionClass, GeometryPurpose,
    GeometryRepresentation, GeometryResourceLeaseDescriptor, GeometryStorageKind,
    GeometryTransform, GeometryTransformSnapshot, InlineBox, InlineCylinder,
    MeshResourceSchema, ScopedResourceLocator,
)
from fastsim.api.scene import EntityDescriptor, EntityState, Pose, SceneCatalogSnapshot, SceneStateSnapshot, Twist

from fastsim_plugin_mission.evaluation.place_surface import (
    PlaceSurfaceEvidence, PlaceSurfaceReader, SurfaceStamp, _box_triangles, _rotation, _ray_heights, _triangle_pair,
)


def atom():
    return dict(id="place", kind="place", object_entity_id="objects.cup", goal_xyz_m=[0., 0., .2],
        support_surface=dict(support_entity_id="objects.table", binding_source="source_goal_reference"))


class PublicGeometryFixture:
    """Only canonical public values and closed, immutable provider lease bytes."""

    def __init__(self, *, mesh=False, upper=False, support_purpose=GeometryPurpose.COLLISION):
        self.reads, self.leases = [], []
        self.payloads, self.schemas = {}, {}
        self.corrupt_bytes = False
        self.capabilities = GeometryCapabilities(
            tuple(sorted((GeometryRepresentation.BOX, GeometryRepresentation.CYLINDER,
             GeometryRepresentation.TRIANGLE_MESH, GeometryRepresentation.CONVEX_MESH))),
            (GeometryStorageKind.PROVIDER_STREAM,), (GeometryContentProfile.MESH_RAW_LE_V1,),
            100, 16, 1024*1024, 1024*1024, True, True,
        )
        entries = []
        for identity, owner, size, local_z, purpose in (
            ("g.cup", "objects.cup", (.1, .1, .1), 0., GeometryPurpose.COLLISION),
            ("g.table", "objects.table", (1., 1., .1), 0., support_purpose),
            *(([("g.upper", "objects.table", (1., 1., .1), .3, GeometryPurpose.COLLISION)]) if upper else []),
        ):
            keywords = dict(inline=InlineBox(size))
            representation = GeometryRepresentation.BOX
            if mesh:
                triangles = _box_triangles(size).astype("<f4")
                vertices = triangles.reshape(-1, 3)
                indices = np.arange(len(vertices), dtype="<u4").reshape(-1, 3)
                payload = vertices.tobytes()+indices.tobytes()
                self.payloads[identity] = payload
                self.schemas[identity] = MeshResourceSchema(GeometryDType.FLOAT32, vertices.shape,
                    GeometryDType.UINT32, indices.shape)
                keywords = dict(resource_id="resource."+identity, sha256=hashlib.sha256(payload).hexdigest(),
                    content_profile=GeometryContentProfile.MESH_RAW_LE_V1)
                representation = GeometryRepresentation.TRIANGLE_MESH
            entries.append(GeometryCatalogEntry(identity, owner, None, purpose, representation,
                Pose("base."+owner, (0., 0., local_z), (0., 0., 0., 1.)), (1., 1., 1.),
                GeometryMotionClass.DYNAMIC, CollisionFilterMetadata("default", ("default",)),
                "d"*64, **keywords))
        self.geometry = GeometryCatalogSnapshot("run-surface", "a"*64, 1, 1, 1, 1, "c"*64,
                                                tuple(sorted(entries, key=lambda e: e.geometry_id)))
        self.scene = SceneCatalogSnapshot("run-surface", "a"*64, 1, 1, "b"*64,
            tuple(EntityDescriptor(owner, owner, "rigid_object", True, "object://test/"+owner.split(".")[-1],
                "1.0.0", frame_ids=("base."+owner,), geometry_ids=tuple(e.geometry_id for e in self.geometry.entries
                if e.entity_id == owner)) for owner in ("objects.cup", "objects.table")), (), ())
        frames = [FrameDescriptor("world", FrameKind.WORLD, None)]
        frames += [FrameDescriptor("base."+x.entity_id, FrameKind.BASE, "world", x.entity_id)
                   for x in self.scene.entities]
        self.frames = FrameCatalogSnapshot("run-surface", "a"*64, 1, 1, "e"*64,
                                           tuple(sorted(frames, key=lambda f: f.frame_id)))
        self.set_poses((0., 0., .104))

    def set_poses(self, cup, table=(0., 0., 0.), table_quat=(0., 0., 0., 1.), tick=0):
        root_poses = {"objects.cup": Pose("world", cup, (0., 0., 0., 1.)),
                      "objects.table": Pose("world", table, table_quat)}
        self.state = SceneStateSnapshot("run-surface", 1, tick, tick/60, tick+1, tick+1000, tick+1,
            1, "b"*64, 1, tuple(EntityState(e.entity_id, root_poses[e.entity_id],
                Twist("world", (0., 0., 0.), (0., 0., 0.))) for e in self.scene.entities), (), (), ())
        transforms = []
        for entry in self.geometry.entries:
            root = root_poses[entry.entity_id]
            # Fixture offsets are along table local Z; this covers the exact
            # root/geometry projection used by the Core public validator.
            from fastsim_plugin_mission.evaluation.place_surface import _rotation
            xyz = np.asarray(root.xyz_m)+_rotation(root.quat_xyzw) @ np.asarray(entry.local_pose.xyz_m)
            transforms.append(GeometryTransform(entry.geometry_id, Pose("world", tuple(map(float, xyz)), root.quat_xyzw)))
        self.dynamic = GeometryTransformSnapshot("run-surface", 1, tick, tick/60, tick+1, tick+1000,
            tick+1, 1, 1, "c"*64, tick+1, 1, "world", tuple(transforms), ())

    def _projection(self, query):
        # Exercise the actual Core public query projection, including its scoped
        # hashes, rather than inventing an equivalent-looking fixture envelope.
        from types import SimpleNamespace
        from fastsim.application._planning_provider import _filter_geometry
        return _filter_geometry(SimpleNamespace(geometry_catalog=self.geometry, geometry_transforms=self.dynamic,
            scene_entity_ids=frozenset(e.entity_id for e in self.scene.entities)), query)

    def catalog(self, query=None):
        return self._projection(query)[0]

    def transforms(self, query=None):
        return self._projection(query)[1]

    async def resolve(self, identity, representation):
        self.reads.append((identity, representation))
        entry = next(e for e in self.geometry.entries if e.geometry_id == identity)
        descriptor = GeometryResourceLeaseDescriptor("run-surface", "a"*64, 1, 1, 1, "c"*64,
            "lease-token", entry.resource_id, identity, representation, GeometryStorageKind.PROVIDER_STREAM,
            ScopedResourceLocator(GeometryLocatorScheme.PROVIDER_STREAM, "opaque-resource"),
            GeometryContentProfile.MESH_RAW_LE_V1, "m", GeometryAxisConvention("+z", "+x"), self.schemas[identity],
            len(self.payloads[identity]), entry.sha256)
        service = self
        class Lease:
            closed = False

            def read(self, offset=0, length=None):
                assert not self.closed
                payload = service.payloads[identity]
                if service.corrupt_bytes:
                    payload = bytes([payload[0] ^ 1])+payload[1:]
                return payload[offset:] if length is None else payload[offset:offset+length]

            def close(self):
                self.closed = True
        lease = Lease()
        lease.descriptor = descriptor
        self.leases.append(lease)
        return lease


async def reader(fixture, a=None):
    service = PlaceSurfaceReader(fixture, [a or atom()], expected_run_id="run-surface", expected_plan_digest="a"*64)
    await service.prepare()
    return service


def read(service, fixture):
    return service.read(fixture.scene, fixture.state, fixture.frames)[0]


@pytest.mark.asyncio
@pytest.mark.parametrize("gap,expected", [(.0049, True), (.005, True), (.0051, False), (.04, False)])
async def test_actual_box_faces_determine_five_mm_boundary(gap, expected):
    fixture = PublicGeometryFixture()
    fixture.set_poses((0., 0., .1+gap))
    result = read(await reader(fixture), fixture)
    assert result.validity == "valid", result.reason
    assert result.gap_m == pytest.approx(gap, abs=1e-10)
    assert result.passed is expected
    assert result.source == "geometry_surface_proximity" and result.contact_force_measured is False
    assert result.stamp.sim_tick == fixture.state.sim_tick


@pytest.mark.asyncio
async def test_real_raw_le_mesh_lease_is_hashed_closed_and_idempotent():
    fixture = PublicGeometryFixture(mesh=True)
    service = await reader(fixture)
    await service.prepare()
    assert len(fixture.reads) == 2 and all(lease.closed for lease in fixture.leases)
    result = read(service, fixture)
    assert result.validity == "valid" and result.passed, result.reason
    assert result.gap_m == pytest.approx(.004, abs=1e-8)
    assert all(len(digest) == 64 for _, digest in result.geometry_id_sha256)


@pytest.mark.asyncio
async def test_mesh_payload_corruption_remains_unknown_not_zero_gap():
    fixture = PublicGeometryFixture(mesh=True)
    fixture.corrupt_bytes = True
    result = read(await reader(fixture), fixture)
    assert result.validity == "unavailable" and result.gap_m is None and result.passed is None
    assert "incomplete_collision_representation" in result.reason
    assert all(lease.closed for lease in fixture.leases)


@pytest.mark.asyncio
async def test_world_goal_without_declared_support_never_resolves_or_guesses_nearest():
    fixture = PublicGeometryFixture(mesh=True)
    a = atom(); a.pop("support_surface")
    service = await reader(fixture, a)
    assert fixture.reads == []
    result = read(service, fixture)
    assert result.passed is None and result.gap_m is None
    assert result.reason == "source_support_binding_unavailable"


@pytest.mark.asyncio
async def test_visual_only_surface_cannot_replace_collision():
    fixture = PublicGeometryFixture(support_purpose=GeometryPurpose.VISUAL)
    result = read(await reader(fixture), fixture)
    assert result.passed is None and "collision_surface_missing" in result.reason


@pytest.mark.asyncio
@pytest.mark.parametrize("position", [(.553, 0., 0.), (0., 0., -.104), (0., 0., .05)])
async def test_near_sidewall_underside_or_deep_penetration_does_not_count_as_support(position):
    fixture = PublicGeometryFixture()
    fixture.set_poses(position)
    result = read(await reader(fixture), fixture)
    assert result.validity == "valid", result.reason
    assert not result.passed
    if position[2] == .05:
        assert result.gap_m < 1e-10 and result.penetration_m > .005
    if position[0] > .5:
        assert result.gap_m < .005 and "projection_outside" in result.reason


@pytest.mark.asyncio
async def test_patch_is_selected_from_source_goal_and_never_switches_to_predicted_object():
    fixture = PublicGeometryFixture(upper=True)
    service = await reader(fixture)
    initial = read(service, fixture)
    assert initial.passed
    fixture.set_poses((0., 0., .404), tick=1)
    later = read(service, fixture)
    assert later.surface_id == initial.surface_id
    assert later.gap_m > .3 and not later.passed
    assert later.stamp.sim_tick == 1


@pytest.mark.asyncio
async def test_different_source_candidates_cannot_silently_choose_a_different_surface():
    fixture = PublicGeometryFixture(upper=True)
    a = atom(); a["goal_candidates"] = [dict(xyz_m=[0., 0., .2]), dict(xyz_m=[0., 0., .5])]
    result = read(await reader(fixture, a), fixture)
    assert result.passed is None and result.reason == "source_goal_candidates_select_different_support_surfaces"


@pytest.mark.asyncio
async def test_source_reference_and_current_collision_transforms_use_same_world_pose():
    fixture = PublicGeometryFixture()
    fixture.set_poses((2., 3., 1.104), table=(2., 3., 1.), tick=12)
    a = atom(); a["goal_reference_entity_id"] = "objects.table"
    result = read(await reader(fixture, a), fixture)
    assert result.passed and result.gap_m == pytest.approx(.004)
    assert result.support_point_m[2] == pytest.approx(1.05)


@pytest.mark.asyncio
@pytest.mark.parametrize("field,value", [("sim_tick", 9), ("sim_time_s", .2), ("run_id", "foreign"),
                                        ("generation", 2), ("world_revision", 9)])
async def test_each_foreign_native_stamp_is_rejected(field, value):
    fixture = PublicGeometryFixture()
    service = await reader(fixture)
    fixture.dynamic = replace(fixture.dynamic, **{field: value})
    result = read(service, fixture)
    assert result.validity == "unavailable" and result.passed is None and result.gap_m is None
    assert result.reason.startswith("surface_projection_unavailable:")


@pytest.mark.asyncio
async def test_fixed_patch_turning_into_a_wall_is_unknown_and_never_reselected():
    fixture = PublicGeometryFixture()
    service = await reader(fixture)
    assert read(service, fixture).passed
    fixture.set_poses((0., 0., .104), table_quat=(2**-.5, 0., 0., 2**-.5), tick=1)
    result = read(service, fixture)
    assert result.passed is None and result.reason == "fixed_support_surface_no_longer_upward"


@pytest.mark.asyncio
async def test_unimplemented_curved_collision_is_explicit_unknown_not_its_bbox():
    fixture = PublicGeometryFixture()
    entries = tuple(replace(e, representation=GeometryRepresentation.CYLINDER,
        inline=InlineCylinder(.5, .1, "z")) if e.entity_id == "objects.table" else e
        for e in fixture.geometry.entries)
    fixture.geometry = replace(fixture.geometry, entries=entries)
    result = read(await reader(fixture), fixture)
    assert result.passed is None and "incomplete_collision_representation" in result.reason


@pytest.mark.asyncio
async def test_evidence_is_immutable_and_cannot_claim_contact_or_empty_identity():
    fixture = PublicGeometryFixture()
    result = read(await reader(fixture), fixture)
    with pytest.raises(FrozenInstanceError):
        result.gap_m = 0.
    for changes in (dict(source="physics_contact"), dict(contact_force_measured=True),
                    dict(geometry_id_sha256=()), dict(support_entity_id=None), dict(stamp=None),
                    dict(gap_m=float("nan")), dict(surface_id="not-a-sha"), dict(penetration_m=-1)):
        with pytest.raises(ValueError):
            replace(result, **changes)
    with pytest.raises(ValueError):
        replace(result.stamp, generation=True)
    with pytest.raises(ValueError):
        replace(result, gap_m=.02)


@pytest.mark.asyncio
async def test_prepare_rejects_noncanonical_public_geometry_values():
    from types import SimpleNamespace

    fixture = PublicGeometryFixture()
    canonical = fixture.geometry
    fixture.geometry = SimpleNamespace(**{name: getattr(canonical, name)
        for name in ("run_id", "plan_digest", "generation", "content_sha256", "entries")})
    with pytest.raises(TypeError, match="exact public"):
        await reader(fixture)


@pytest.mark.asyncio
async def test_source_support_binding_is_copied_instead_of_mutated_by_caller():
    fixture = PublicGeometryFixture()
    source = atom()
    service = await reader(fixture, source)
    source["support_surface"]["support_entity_id"] = "objects.other"
    result = read(service, fixture)
    assert result.passed and result.support_entity_id == "objects.table"


def test_exact_surface_distance_handles_crossing_triangle_interiors_without_close_vertices():
    first = np.asarray([[-1., -1., 0.], [1., -1., 0.], [0., 1., 0.]])
    second = np.asarray([[0., 0., -1.], [0., 0., 1.], [2., 0., 1.]])
    distance, first_point, second_point = _triangle_pair(first, second)
    assert distance == 0 and np.linalg.norm(first_point-second_point) == 0


@pytest.mark.asyncio
async def test_sloped_closed_box_face_penetration_is_exact_even_with_all_vertices_outside_patch():
    fixture = PublicGeometryFixture()
    size, angle = (3., .1, .1), .2
    fixture.geometry = replace(fixture.geometry, entries=tuple(
        replace(e, inline=InlineBox(size)) if e.entity_id == "objects.cup" else e
        for e in fixture.geometry.entries))
    fixture.set_poses((0., 0., .05))
    quaternion = (0., math.sin(angle/2), 0., math.cos(angle/2))
    cup_pose = Pose("world", (0., 0., .05), quaternion)
    fixture.state = replace(fixture.state, entity_states=tuple(
        replace(e, pose=cup_pose) if e.entity_id == "objects.cup" else e
        for e in fixture.state.entity_states))
    fixture.dynamic = replace(fixture.dynamic, transforms=tuple(
        replace(t, world_pose=cup_pose) if t.geometry_id == "g.cup" else t
        for t in fixture.dynamic.transforms))
    triangles = _box_triangles(size) @ _rotation(quaternion).T+np.asarray([0., 0., .05])
    assert np.all(np.abs(triangles.reshape(-1, 3)[:, 0]) > .5)
    true_interior_depth = .05-float(np.nanmin(_ray_heights(triangles, (.4, 0.))))
    assert true_interior_depth > .13
    result = read(await reader(fixture), fixture)
    assert result.validity == "valid" and not result.passed
    assert result.gap_m == pytest.approx(0., abs=1e-10)
    # The exact extremum is on the support boundary x=.5, not an authored
    # body vertex or a sampled point such as x=.4.
    expected_deepest = .5*math.tan(angle)+.05/math.cos(angle)
    assert result.penetration_m == pytest.approx(expected_deepest, abs=1e-10)
    assert result.reason == "object_below_support_surface"


@pytest.mark.asyncio
async def test_penetrating_second_body_collider_cannot_hide_behind_a_near_first_collider():
    fixture = PublicGeometryFixture()
    cup = fixture.geometry.entries[0]
    below = replace(cup, geometry_id="g.cup.below", local_pose=Pose(
        "base.objects.cup", (0., 0., -.2), (0., 0., 0., 1.)))
    fixture.geometry = replace(fixture.geometry, entries=tuple(sorted(
        (*fixture.geometry.entries, below), key=lambda e: e.geometry_id)))
    fixture.scene = replace(fixture.scene, entities=tuple(replace(e,
        geometry_ids=("g.cup", "g.cup.below")) if e.entity_id == "objects.cup" else e
        for e in fixture.scene.entities))
    fixture.set_poses((0., 0., .104))
    result = read(await reader(fixture), fixture)
    assert result.gap_m == pytest.approx(.004)
    assert result.penetration_m == pytest.approx(.196)
    assert not result.passed
