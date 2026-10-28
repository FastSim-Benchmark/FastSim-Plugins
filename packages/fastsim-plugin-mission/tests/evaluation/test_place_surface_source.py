"""The scoring cut and the complete public frame/geometry cut must agree."""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.api.frames import FrameDescriptor, FrameKind, TransformStamped
from fastsim.api.scene import Pose
from test_place_surface import PublicGeometryFixture, atom

from fastsim_plugin_mission.evaluation.place_surface_source import PlaceSurfaceSnapshotSource
from fastsim_plugin_mission.evaluation_scene import SceneQueryEvaluationSource


class Frames:
    def __init__(self, fixture):
        self.f = fixture
        self.calls = []

    def catalog(self, query=None):
        from fastsim.application._planning_provider import _filter_frames
        return _filter_frames(self.f.frames, query)

    def lookup(self, target, source, *, generation):
        self.calls.append(source)
        assert target == "world" and generation == self.f.state.generation
        f, s = self.f, self.f.state
        frame = next(v for v in f.frames.frames if v.frame_id == source)
        pose = (Pose("world", (0., 0., 0.), (0., 0., 0., 1.)) if frame.kind is FrameKind.WORLD else
                next(v.pose for v in s.entity_states if v.entity_id == frame.owner_entity_id))
        return TransformStamped(s.run_id, s.generation, s.sim_tick, s.sim_time_s, s.sequence,
            s.captured_monotonic_ns, s.world_revision, s.catalog_revision, f.frames.content_sha256,
            s.world_revision, target, source, pose)


def source(f, *, frames=True, geometry=True):
    from fastsim.application._planning_provider import _filter_scene
    scene = SimpleNamespace(catalog=lambda query=None: _filter_scene(f.scene, f.state, query)[0],
                            state=lambda query=None: _filter_scene(f.scene, f.state, query)[1])
    base = SceneQueryEvaluationSource(scene, clock_ns=lambda: f.state.captured_monotonic_ns)
    service = Frames(f) if frames else None
    wrapper = PlaceSurfaceSnapshotSource(base, scene, service, f if geometry else None, [atom()],
        run_id=f.scene.run_id, plan_digest=f.scene.plan_digest)
    return wrapper, service


@pytest.mark.asyncio
async def test_complete_named_frame_closure_and_real_public_geometry_produce_surface_fact():
    f = PublicGeometryFixture(mesh=True)
    named = FrameDescriptor("reference.cup-tip", FrameKind.REFERENCE, "base.objects.cup", "objects.cup", name="cup-tip")
    f.frames = replace(f.frames, frames=tuple(sorted((*f.frames.frames, named), key=lambda x: x.frame_id)))
    f.scene = replace(f.scene, entities=tuple(replace(e, frame_ids=tuple(sorted((*e.frame_ids, named.frame_id))))
        if e.entity_id == "objects.cup" else e for e in f.scene.entities))
    wrapper, frames = source(f)
    await wrapper.prepare()
    result = await wrapper.snapshot()
    reading, = result.surface_evidence
    assert reading.validity == "valid" and reading.passed, reading.reason
    assert reading.gap_m == pytest.approx(.004, abs=1e-8)
    assert frames.calls == [x.frame_id for x in f.frames.frames]
    assert reading.stamp.sim_tick == result.evidence.sim_tick


@pytest.mark.asyncio
@pytest.mark.parametrize("missing", ["frames", "geometry"])
async def test_missing_optional_public_service_preserves_other_facts_and_unknown_surface(missing):
    f = PublicGeometryFixture()
    wrapper, _ = source(f, frames=missing != "frames", geometry=missing != "geometry")
    await wrapper.prepare()
    result = await wrapper.snapshot()
    assert len(result.poses) == 2
    reading, = result.surface_evidence
    assert reading.validity == "unavailable" and reading.gap_m is None and reading.passed is None


@pytest.mark.asyncio
async def test_scene_advancing_between_base_and_geometry_never_joins_two_ticks():
    f = PublicGeometryFixture()
    wrapper, _ = source(f)
    original = wrapper.base

    class Advance:
        async def snapshot(self):
            value = await original.snapshot()
            f.set_poses((0., 0., .104), tick=1)
            return value

    wrapper.base = Advance()
    await wrapper.prepare()
    value = await wrapper.snapshot()
    assert value.evidence.sim_tick == 0
    assert value.surface_evidence[0].reason == "surface_and_score_snapshot_mismatch"
    assert value.surface_evidence[0].gap_m is None


@pytest.mark.asyncio
async def test_temporary_geometry_unavailability_can_recover_without_poisoning_other_atoms():
    f = PublicGeometryFixture()
    wrapper, _ = source(f)
    await wrapper.prepare()
    good = f.dynamic
    f.dynamic = replace(good, sim_tick=1, sim_time_s=1/60, sequence=2)
    assert (await wrapper.snapshot()).surface_evidence[0].validity == "unavailable"
    f.dynamic = good
    assert (await wrapper.snapshot()).surface_evidence[0].passed


@pytest.mark.asyncio
async def test_paused_same_cut_reuses_verified_geometry_but_new_tick_recomputes():
    f = PublicGeometryFixture()
    wrapper, frames = source(f)
    await wrapper.prepare()
    first = await wrapper.snapshot()
    calls = len(frames.calls)
    for _ in range(20):
        assert (await wrapper.snapshot()).surface_evidence == first.surface_evidence
    assert len(frames.calls) == calls
    f.set_poses((0., 0., .14), tick=1)
    latest = await wrapper.snapshot()
    assert not latest.surface_evidence[0].passed
    assert latest.surface_evidence[0].stamp.sim_tick == 1
    assert calls == len(frames.calls) == 0  # rigid root/link fast path has no lookup


@pytest.mark.asyncio
async def test_initial_transient_catalog_failure_recovers_with_bounded_retry(monkeypatch):
    from fastsim_plugin_mission.evaluation import place_surface_source

    clock = [0.]
    monkeypatch.setattr(place_surface_source.time, "monotonic", lambda: clock[0])
    f = PublicGeometryFixture()
    wrapper, _ = source(f)
    original, calls = f.catalog, []

    def catalog(query=None):
        calls.append(1)
        if len(calls) == 1:
            raise RuntimeError("geometry service not yet available")
        return original(query)

    f.catalog = catalog
    await wrapper.prepare()
    assert (await wrapper.snapshot()).surface_evidence[0].validity == "unavailable"
    assert len(calls) == 1
    clock[0] = 1.01
    assert (await wrapper.snapshot()).surface_evidence[0].passed
    assert wrapper.prepare_error is None
