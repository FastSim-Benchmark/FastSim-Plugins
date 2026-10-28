"""Root/link fast path uses real Core scoped projections and full resource SHA."""

from dataclasses import replace

import pytest
from fastsim.api.frames import FrameDescriptor, FrameKind
from fastsim.api.geometry import GeometryQuery
from fastsim.api.scene import EntityDescriptor, EntityState, Pose, Twist

from test_place_surface import PublicGeometryFixture, atom
from test_place_surface_source import source
from fastsim_plugin_mission.evaluation.place_surface import PlaceSurfaceReader


def with_unrelated_named_robot(f):
    robot = EntityDescriptor("robots.unrelated", "unrelated", "robot", True, "robot://test/unrelated", "1.0.0",
        frame_ids=("base.robots.unrelated", "sensor.unrelated"))
    f.scene = replace(f.scene, entities=tuple(sorted((*f.scene.entities, robot), key=lambda e: e.entity_id)))
    f.state = replace(f.state, entity_states=tuple(sorted((*f.state.entity_states, EntityState(robot.entity_id,
        Pose("world", (10., 0., 0.), (0., 0., 0., 1.)), Twist("world", (0., 0., 0.), (0., 0., 0.)))),
        key=lambda e: e.entity_id)))
    f.frames = replace(f.frames, frames=tuple(sorted((*f.frames.frames,
        FrameDescriptor("base.robots.unrelated", FrameKind.BASE, "world", robot.entity_id),
        FrameDescriptor("sensor.unrelated", FrameKind.SENSOR, "base.robots.unrelated", robot.entity_id, name="camera")),
        key=lambda e: e.frame_id)))
    return f


@pytest.mark.asyncio
async def test_rigid_scope_excludes_robot_named_frames_and_equals_full_numerical_score():
    f = with_unrelated_named_robot(PublicGeometryFixture(mesh=True))
    wrapper, frames = source(f)
    await wrapper.prepare()
    compact, = (await wrapper.snapshot()).surface_evidence
    assert compact.validity == "valid" and compact.passed, compact.reason
    assert frames.calls == []
    full_frames = tuple(frames.lookup("world", item.frame_id, generation=1) for item in f.frames.frames)
    full, = wrapper.reader.read(f.scene, f.state, f.frames, full_frames)
    assert full.validity == "valid" and full.passed, full.reason
    assert compact.gap_m == pytest.approx(full.gap_m, abs=1e-12)
    assert compact.penetration_m == pytest.approx(full.penetration_m, abs=1e-12)
    assert compact.object_point_m == pytest.approx(full.object_point_m)
    assert compact.support_point_m == pytest.approx(full.support_point_m)
    assert compact.geometry_id_sha256 == full.geometry_id_sha256
    # Real Core scoped catalog hashes differ even if the selected geometry
    # happens to be the entire geometry inventory. Mesh admission remains full.
    assert compact.stamp.catalog_content_sha256 != full.stamp.catalog_content_sha256
    assert f.reads and all(lease.closed for lease in f.leases)


@pytest.mark.asyncio
async def test_scoped_scene_same_tick_but_wrong_object_pose_is_not_joined():
    f = PublicGeometryFixture()
    wrapper, _ = source(f)
    await wrapper.prepare()
    original = wrapper.scene.state
    def bad_state(query=None):
        value = original(query)
        if query is not None:
            value = replace(value, entity_states=tuple(replace(e, pose=replace(e.pose, xyz_m=(9., 9., 9.)))
                if e.entity_id == "objects.cup" else e for e in value.entity_states))
        return value
    wrapper.scene.state = bad_state
    fact, = (await wrapper.snapshot()).surface_evidence
    assert fact.validity == "unavailable" and fact.reason == "surface_scoped_score_snapshot_mismatch"


@pytest.mark.asyncio
async def test_scoped_geometry_bad_hash_and_new_tick_remain_unknown():
    f = PublicGeometryFixture()
    wrapper, _ = source(f)
    await wrapper.prepare()
    original = f.transforms
    for change in ({"catalog_content_sha256": "f"*64}, {"sim_tick": 1, "sim_time_s": 1/60, "sequence": 2}):
        f.transforms = lambda query=None, change=change: replace(original(query), **change)
        fact, = (await wrapper.snapshot()).surface_evidence
        assert fact.validity == "unavailable" and fact.passed is None
    f.transforms = original
    assert (await wrapper.snapshot()).surface_evidence[0].passed


@pytest.mark.asyncio
async def test_wrong_scope_cannot_omit_a_required_support():
    f = PublicGeometryFixture()
    r = PlaceSurfaceReader(f, [atom()])
    await r.prepare()
    fact, = r.read(f.scene, f.state, f.frames, geometry_query=GeometryQuery(entity_ids=("objects.cup",)))
    assert fact.validity == "unavailable" and "scope_mismatch" in fact.reason


@pytest.mark.asyncio
async def test_changed_scoped_geometry_entry_cannot_escape_full_admission():
    f = PublicGeometryFixture()
    wrapper, _ = source(f)
    await wrapper.prepare()
    original = f.catalog
    def bad_catalog(query=None):
        value = original(query)
        return replace(value, entries=tuple(replace(e, scale_xyz=(2., 2., 2.)) if e.entity_id == "objects.cup"
                                            else e for e in value.entries)) if query is not None else value
    f.catalog = bad_catalog
    fact, = (await wrapper.snapshot()).surface_evidence
    assert fact.validity == "unavailable" and "differs_from_admitted_catalog" in fact.reason
