from __future__ import annotations

import pytest
import torch
from tests.task.unisolver.test_curobo_readback import FakeWarp, _cpu_checker

from fastsim_plugin_mission.task.unisolver.backends.curobo.readback import (
    CuroboReadbackCache,
    CuroboReadbackError,
    read_collision_checker_snapshot,
)


def _read(checker, cache):
    return read_collision_checker_snapshot(checker, torch_module=torch, warp_module=FakeWarp, cache=cache)


def test_unchanged_content_reuses_frozen_geometry_but_reads_current_pose() -> None:
    checker, _, meshes, _, _ = _cpu_checker()
    cache = CuroboReadbackCache()
    first = _read(checker, cache).meshes[0]
    meshes.inv_pose[0, 0, 0] = -8.0
    second = _read(checker, cache).meshes[0]
    assert second.vertices is first.vertices
    assert second.faces is first.faces
    assert second.pose[0] == pytest.approx(8.0)
    assert first.pose[0] == pytest.approx(-1.0)


def test_in_place_geometry_changes_cannot_hide_behind_cached_mesh_id() -> None:
    checker, _, _, points, indices = _cpu_checker()
    cache = CuroboReadbackCache()
    first = _read(checker, cache).meshes[0]
    points[:, 0].add_(0.25)
    indices.copy_(torch.tensor([0, 2, 1], dtype=indices.dtype))
    second = _read(checker, cache).meshes[0]
    assert first.mesh_id == second.mesh_id
    assert second.vertices[0] == (0.25, 0.0, 0.0)
    assert second.faces == ((0, 2, 1),)
    assert first.vertices[0] == (0.0, 0.0, 0.0)
    assert first.faces == ((0, 1, 2),)


@pytest.mark.parametrize(
    ('corrupt', 'message'),
    [
        (lambda meshes, points, indices: points.fill_(float('nan')), 'non-finite'),
        (lambda meshes, points, indices: indices.fill_(99), 'out-of-range'),
        (lambda meshes, points, indices: meshes.dims[0, 0, 0].fill_(99), 'dimensions'),
        (lambda meshes, points, indices: meshes.enable[0, 0].fill_(2), 'enable flag'),
        (lambda meshes, points, indices: meshes.mesh_ids[0, 0].fill_(99), 'slot ID'),
        (lambda meshes, points, indices: meshes.inv_pose[0, 0, 0].fill_(float('inf')), 'finite'),
        (lambda meshes, points, indices: setattr(meshes.wp_cache['mesh'].mesh, 'indices', indices.reshape(1, 3)),
         'indices buffer'),
    ],
)
def test_populated_cache_never_suppresses_current_corruption(corrupt, message: str) -> None:
    checker, _, meshes, points, indices = _cpu_checker()
    cache = CuroboReadbackCache()
    _read(checker, cache)
    corrupt(meshes, points, indices)
    with pytest.raises(CuroboReadbackError, match=message):
        _read(checker, cache)


def test_dtype_changes_and_explicit_clear_require_new_frozen_content() -> None:
    checker, _, meshes, points, _ = _cpu_checker()
    cache = CuroboReadbackCache()
    first = _read(checker, cache).meshes[0]
    meshes.wp_cache['mesh'].mesh.points = points.to(torch.float64)
    second = _read(checker, cache).meshes[0]
    assert second.vertices == first.vertices
    assert second.vertices is not first.vertices
    cache.clear()
    third = _read(checker, cache).meshes[0]
    assert third.vertices == second.vertices
    assert third.vertices is not second.vertices


def test_metadata_failure_does_not_commit_new_geometry() -> None:
    checker, _, meshes, points, _ = _cpu_checker()
    cache = CuroboReadbackCache()
    original = _read(checker, cache).meshes[0]
    points[:, 0].add_(0.25)
    meshes.dims[0, 0, 0] = 99
    with pytest.raises(CuroboReadbackError, match='dimensions'):
        _read(checker, cache)
    assert cache._pending is None
    points[:, 0].sub_(0.25)
    meshes.dims[0, 0, 0] = 1
    repaired = _read(checker, cache).meshes[0]
    assert repaired.vertices is original.vertices


def test_disable_then_reenable_reads_all_mesh_content_again() -> None:
    checker, _, meshes, points, _ = _cpu_checker()
    cache = CuroboReadbackCache()
    original = _read(checker, cache).meshes[0]
    meshes.enable[0, 0] = 0
    assert not _read(checker, cache).meshes
    points[:, 0].add_(0.25)
    meshes.enable[0, 0] = 1
    current = _read(checker, cache).meshes[0]
    assert current.vertices[0] == (0.25, 0.0, 0.0)
    assert current.vertices != original.vertices


def test_valid_buffer_resize_rebuilds_geometry() -> None:
    checker, _, meshes, points, _ = _cpu_checker()
    cache = CuroboReadbackCache()
    original = _read(checker, cache).meshes[0]
    meshes.wp_cache['mesh'].mesh.points = torch.cat((points, torch.tensor([[0.5, 0.5, 0.0]])))
    resized = _read(checker, cache).meshes[0]
    assert len(original.vertices) == 3
    assert len(resized.vertices) == 4
    assert resized.vertices[-1] == (0.5, 0.5, 0.0)


def test_environment_switch_does_not_reuse_other_environment_cache() -> None:
    checker, cuboids, meshes, _, _ = _cpu_checker()
    checker.data.num_envs = 2
    for store in (cuboids, meshes):
        store.num_envs = 2
        store.names.append(list(store.names[0]))
        for name in ('count', 'enable', 'dims', 'inv_pose', 'mesh_ids'):
            value = getattr(store, name, None)
            if value is not None:
                setattr(store, name, torch.cat((value, value), dim=0))
    meshes.inv_pose[1, 0, 0] = -9.0
    cache = CuroboReadbackCache()
    first = _read(checker, cache).meshes[0]
    other = read_collision_checker_snapshot(
        checker, torch_module=torch, warp_module=FakeWarp, env_idx=1, cache=cache,
    ).meshes[0]
    assert other.vertices == first.vertices
    assert other.vertices is not first.vertices
    assert other.pose[0] == pytest.approx(9.0)


@pytest.mark.skipif(not torch.cuda.is_available(), reason='CUDA required')
def test_cuda_cache_observes_custom_stream_content_changes() -> None:
    checker, cuboids, meshes, _, _ = _cpu_checker()
    for store in (cuboids, meshes):
        for name in ('count', 'enable', 'dims', 'inv_pose', 'mesh_ids'):
            value = getattr(store, name, None)
            if value is not None:
                setattr(store, name, value.cuda())
    for item in meshes.wp_cache.values():
        item.mesh.points = item.mesh.points.cuda()
        item.mesh.indices = item.mesh.indices.cuda()
    cache = CuroboReadbackCache()
    first = _read(checker, cache).meshes[0]
    assert _read(checker, cache).meshes[0].vertices is first.vertices
    producer = torch.cuda.Stream()
    with torch.cuda.stream(producer):
        meshes.wp_cache['mesh'].mesh.points[:, 0].add_(0.25)
        meshes.wp_cache['mesh'].mesh.indices.copy_(torch.tensor([0, 2, 1], device='cuda', dtype=torch.int32))
        meshes.inv_pose[0, 0, 0] = -8.0
    second = _read(checker, cache).meshes[0]
    assert second.vertices[0] == (0.25, 0.0, 0.0)
    assert second.faces == ((0, 2, 1),)
    assert second.pose[0] == pytest.approx(8.0)
    assert first.vertices[0] == (0.0, 0.0, 0.0)
    with torch.cuda.stream(producer):
        meshes.wp_cache['mesh'].mesh.indices.fill_(99)
    with pytest.raises(CuroboReadbackError, match='out-of-range'):
        _read(checker, cache)
