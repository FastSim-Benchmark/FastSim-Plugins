from __future__ import annotations

import asyncio
from dataclasses import replace
from pathlib import Path

import pytest

from fastsim_plugin_mission.navigation_scale import NavigationEntityScales
from fastsim_plugin_mission.task.unisolver.backends.curobo import capture as module

from .test_curobo_capture import ROBOT, GeometryTransform, _pose, _source
from .test_curobo_resource_cache import _fixture


def _projector(tmp_path, *, budget=256 * 1024 * 1024, entries=4096):
    planning, ref, resolver = _fixture()
    resources = module._ResourceMeshCache()
    projections = module._GeometryProjectionCache(max_bytes=budget, max_entries=entries)
    store = module.DirectoryMeshArtifactStore(tmp_path)

    def project(*, cached=True, selected=None):
        return asyncio.run(module.capture_curobo_projection(
            planning, resolver, NavigationEntityScales({}), robot_entity_id=ROBOT,
            alignment_source=_source(), mesh_store=store, attachment_selections=selected,
            resource_cache=resources if cached else None, projection_cache=projections if cached else None,
        ))

    return planning, ref, resolver, projections, project


def _count_work(monkeypatch):
    calls = {"shapes": [], "obj": [], "world_mesh": []}
    for attribute, kind in (
        ("_entry_shapes_and_mesh", "shapes"), ("_obj_payload", "obj"), ("WorldMeshProjection", "world_mesh"),
    ):
        original = getattr(module, attribute)

        def counted(*args, _original=original, _kind=kind, **kwargs):
            calls[_kind].append(args[0].entry.geometry_id if _kind == "shapes" else args[0])
            return _original(*args, **kwargs)

        monkeypatch.setattr(module, attribute, counted)
    return calls


def test_new_tick_reuses_shapes_obj_and_world_meshes_but_publishes_current_evidence(tmp_path, monkeypatch):
    planning, _, resolver, _, project = _projector(tmp_path)
    cold = project()
    calls = _count_work(monkeypatch)
    planning.geometry_transforms.sequence += 1
    planning.geometry_transforms.sim_time_s += 0.1
    warm = project()
    assert calls == {"shapes": [], "obj": [], "world_mesh": []}
    assert resolver.batches[-1].read_calls == [] and resolver.batches[-1].closed
    assert warm.collision_world.revision == planning.geometry_transforms.sequence
    assert warm.robot_root.timestamp_s == planning.geometry_transforms.sim_time_s
    assert warm.robot_root.revision != cold.robot_root.revision
    assert all(a is b for a, b in zip(
        cold.simulator_alignment.obstacle_meshes, warm.simulator_alignment.obstacle_meshes, strict=True,
    ))
    assert warm == project(cached=False)


@pytest.mark.parametrize("changed_ids", [("geometry.scaled-box",), ("geometry.scaled-box", "geometry.far-mesh")])
def test_only_moved_obstacles_reproject_without_rebuilding_their_shapes(tmp_path, monkeypatch, changed_ids):
    planning, ref, _, _, project = _projector(tmp_path)
    changed_ids = tuple(ref.geometry_id if value == "geometry.far-mesh" else value for value in changed_ids)
    project()
    calls = _count_work(monkeypatch)
    planning.geometry_transforms.transforms = tuple(
        GeometryTransform(item.geometry_id, _pose(2.0, 1.0, 0.5)) if item.geometry_id in changed_ids else item
        for item in planning.geometry_transforms.transforms
    )
    warm = project()
    assert calls["shapes"] == calls["obj"] == []
    assert set(calls["world_mesh"]) == set(changed_ids)
    assert warm == project(cached=False)


def test_robot_root_move_and_attachment_selection_do_not_reproject_static_room(tmp_path, monkeypatch):
    planning, _, _, _, project = _projector(tmp_path)
    project()
    calls = _count_work(monkeypatch)
    planning.scene_state.link_states = tuple(
        replace(item, pose=_pose(0.6, 0.0, 0.0)) if item.link_id.endswith("base_link") else item
        for item in planning.scene_state.link_states
    )
    warm = project(selected=())
    assert calls["obj"] == calls["shapes"] == []
    # Previously excluded payloads become obstacles; unchanged room meshes do not.
    assert set(calls["world_mesh"]) <= {"geometry.payload-a", "geometry.payload-b"}
    assert warm == project(cached=False, selected=())


def test_shape_change_rebuilds_only_affected_geometry(tmp_path, monkeypatch):
    planning, _, _, _, project = _projector(tmp_path)
    project()
    calls = _count_work(monkeypatch)
    planning.geometry_catalog.entries = tuple(
        replace(entry, scale_xyz=(2.0, 2.0, 2.0)) if entry.geometry_id == "geometry.scaled-box" else entry
        for entry in planning.geometry_catalog.entries
    )
    warm = project()
    assert calls["shapes"] == calls["world_mesh"] == ["geometry.scaled-box"]
    assert calls["obj"] == []
    assert warm == project(cached=False)


def test_derived_cache_cannot_mask_resource_revocation_or_a_modified_obj(tmp_path):
    _, ref, resolver, _, project = _projector(tmp_path)
    project()
    original = resolver.descriptors
    resolver.descriptors = (replace(original[0], sha256="1" * 64),)
    with pytest.raises(module.CuroboCaptureError, match="differs from the capture"):
        project()
    resolver.descriptors = original
    path = tmp_path / f"{ref.sha256}.obj"
    path.write_text("changed OBJ content", encoding="ascii")
    with pytest.raises(module.CuroboCaptureError, match="conflicts with verified mesh content"):
        project()


def test_deleted_obj_is_rematerialized_instead_of_returning_a_dead_path(tmp_path, monkeypatch):
    _, ref, _, _, project = _projector(tmp_path)
    cold = project()
    path = tmp_path / f"{ref.sha256}.obj"
    path.unlink()
    calls = _count_work(monkeypatch)
    warm = project()
    assert calls["shapes"] == [ref.geometry_id]
    assert len(calls["obj"]) == 1 and path.is_file()
    assert warm == cold


def test_generation_change_cannot_reuse_old_derived_geometry(tmp_path, monkeypatch):
    planning, _, resolver, _, project = _projector(tmp_path)
    project()
    calls = _count_work(monkeypatch)
    planning.generation += 1
    resolver.descriptors = (replace(resolver.descriptors[0], generation=planning.generation),)
    warm = project()
    assert calls["shapes"] and calls["obj"]
    assert resolver.batches[-1].read_calls
    assert warm == project(cached=False)


@pytest.mark.parametrize("budget,entries", [(1, 4096), (256 * 1024 * 1024, 1)])
def test_projection_cache_eviction_and_clear_preserve_results(tmp_path, budget, entries):
    _, _, _, cache, project = _projector(tmp_path, budget=budget, entries=entries)
    cold = project()
    assert project() == cold
    assert cache._retained_bytes <= budget and len(cache._entries) <= entries
    cache.clear()
    assert cache._retained_bytes == 0 and not cache._entries
    assert project() == cold


def test_a_scene_larger_than_the_cache_reuses_every_retained_entry_before_eviction(tmp_path, monkeypatch):
    _, _, _, cache, project = _projector(tmp_path, entries=2)
    cold = project()
    retained_ids = {key[-1] for key in cache._entries}
    assert len(retained_ids) == 2
    calls = _count_work(monkeypatch)

    warm = project()

    assert warm == cold
    assert retained_ids.isdisjoint(calls["shapes"])
    assert retained_ids.isdisjoint(calls["world_mesh"])
    assert len(cache._entries) <= 2
    assert cache._retained_bytes <= cache._max_bytes


def test_mesh_file_stamp_tracks_replacement_and_missing_files(tmp_path):
    path: Path = tmp_path / "mesh.obj"
    assert module._mesh_file_identity(path) is None
    path.write_text("first", encoding="ascii")
    first = module._mesh_file_identity(path)
    replacement = tmp_path / "replacement.obj"
    replacement.write_text("other", encoding="ascii")
    replacement.replace(path)
    assert module._mesh_file_identity(path) != first
