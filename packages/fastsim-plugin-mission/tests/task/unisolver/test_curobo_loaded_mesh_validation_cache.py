from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace

import pytest
import torch

from fastsim_plugin_mission.task.unisolver.backends.curobo import backend as module
from fastsim_plugin_mission.task.unisolver.backends.curobo.readback import (
    CuroboMeshReadback,
    CuroboReadbackCache,
    CuroboSceneReadback,
    read_collision_checker_snapshot,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.world import (
    CuroboMaterializedGeometry,
    CuroboWorldMaterialization,
)
from fastsim_plugin_mission.task.unisolver.core import FrameId, RobotRootState, Sphere, Transform
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError

from .test_curobo_readback import FakeWarp, _cpu_checker
from .test_curobo_world_reuse import _backend

VERTICES = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
FACES = ((0, 1, 2),)


class TupleSubclass(tuple):
    pass


class FloatSubclass(float):
    pass


class IntSubclass(int):
    pass


def test_only_the_same_validated_immutable_trees_reuse_the_result(monkeypatch):
    cache = module._LoadedMeshValidationCache()
    expected = (module._loaded_vertices(VERTICES, "mesh"), module._loaded_faces(FACES, 3, "mesh"))
    first = cache.validate(VERTICES, FACES, "first mesh")
    assert first == expected
    entry = cache._entries[(id(VERTICES), id(FACES))]
    assert entry.source_vertices is VERTICES and entry.source_faces is FACES

    def unexpected(*args, **kwargs):
        pytest.fail("the same immutable trees were validated again")

    monkeypatch.setattr(module, "_loaded_vertices", unexpected)
    monkeypatch.setattr(module, "_loaded_faces", unexpected)
    assert cache.validate(VERTICES, FACES, "another name") is first


@pytest.mark.parametrize("field", ["vertices", "faces"])
def test_fresh_equal_trees_require_validation(field, monkeypatch):
    cache = module._LoadedMeshValidationCache()
    first = cache.validate(VERTICES, FACES, "original")
    vertices, faces = VERTICES, FACES
    if field == "vertices":
        vertices = tuple(tuple(float(v) for v in row) for row in VERTICES)
    else:
        faces = tuple(tuple(int(v) for v in row) for row in FACES)
    calls = []
    original = module._loaded_vertices

    def observed(value, label):
        calls.append((value, label))
        return original(value, label)

    monkeypatch.setattr(module, "_loaded_vertices", observed)
    current = cache.validate(vertices, faces, "fresh")
    assert current == first and current is not first
    assert len(calls) == 1 and calls[0][1] == "fresh"


@pytest.mark.parametrize("vertices,faces", [
    ([], FACES),
    ((), FACES),
    (list(VERTICES), FACES),
    (TupleSubclass(VERTICES), FACES),
    ((list(VERTICES[0]), *VERTICES[1:]), FACES),
    ((TupleSubclass(VERTICES[0]), *VERTICES[1:]), FACES),
    (((0.0, 0.0), *VERTICES[1:]), FACES),
    (((float("nan"), 0.0, 0.0), *VERTICES[1:]), FACES),
    (((float("inf"), 0.0, 0.0), *VERTICES[1:]), FACES),
    (((True, 0.0, 0.0), *VERTICES[1:]), FACES),
    (((FloatSubclass(0.0), 0.0, 0.0), *VERTICES[1:]), FACES),
    (((IntSubclass(0), 0.0, 0.0), *VERTICES[1:]), FACES),
    (VERTICES, ()),
    (VERTICES, list(FACES)),
    (VERTICES, TupleSubclass(FACES)),
    (VERTICES, ([0, 1, 2],)),
    (VERTICES, (TupleSubclass((0, 1, 2)),)),
    (VERTICES, ((0, 1),)),
    (VERTICES, ((0.0, 1, 2),)),
    (VERTICES, ((True, 1, 2),)),
    (VERTICES, ((IntSubclass(0), 1, 2),)),
    (VERTICES, ((-1, 1, 2),)),
    (VERTICES, ((0, 1, 3),)),
    (VERTICES[:2], FACES),
])
def test_populated_cache_still_rejects_invalid_new_content(vertices, faces):
    cache = module._LoadedMeshValidationCache()
    first = cache.validate(VERTICES, FACES, "original")
    for _ in range(2):
        with pytest.raises(ConfigurationError, match="invalid new mesh"):
            cache.validate(vertices, faces, "invalid new mesh")
    assert len(cache._entries) == 1
    assert cache.validate(VERTICES, FACES, "original") is first


@pytest.mark.parametrize("max_bytes,max_entries", [(1, 5), (2048, 5), (100000, 1)])
def test_capacity_eviction_recomputes_without_changing_results(max_bytes, max_entries):
    cache = module._LoadedMeshValidationCache(max_bytes=max_bytes, max_entries=max_entries)
    first = cache.validate(VERTICES, FACES, "original")
    other_vertices = tuple(tuple(v + 0.5 for v in row) for row in VERTICES)
    cache.validate(other_vertices, FACES, "other")
    assert cache._retained_bytes <= max_bytes
    assert len(cache._entries) <= max_entries
    current = cache.validate(VERTICES, FACES, "original")
    assert current == first and current is not first


@pytest.mark.parametrize("max_bytes,max_entries", [(0, 1), (1, 0), (True, 1), (1, True), (1.0, 1)])
def test_invalid_cache_budgets_are_rejected(max_bytes, max_entries):
    with pytest.raises(ValueError, match="positive exact integers"):
        module._LoadedMeshValidationCache(max_bytes=max_bytes, max_entries=max_entries)


def test_clear_drops_strong_references_and_requires_revalidation():
    cache = module._LoadedMeshValidationCache()
    first = cache.validate(VERTICES, FACES, "original")
    cache.clear()
    assert not cache._entries and cache._retained_bytes == 0
    assert cache.validate(VERTICES, FACES, "original") is not first


def test_live_readback_changes_cannot_hide_behind_reused_slots_or_cpu_cache():
    checker, _, _, points, indices = _cpu_checker()
    readback_cache = CuroboReadbackCache()
    validation_cache = module._LoadedMeshValidationCache()

    def read():
        snapshot = read_collision_checker_snapshot(
            checker, torch_module=torch, warp_module=FakeWarp, cache=readback_cache,
        )
        mesh = snapshot.meshes[0]
        return mesh, validation_cache.validate(mesh.vertices, mesh.faces, mesh.name)

    first_mesh, first = read()
    assert read()[1] is first
    points[:, 0].add_(0.25)
    indices.copy_(torch.tensor([0, 2, 1], dtype=indices.dtype))
    second_mesh, second = read()
    assert second_mesh.mesh_id == first_mesh.mesh_id
    assert second[0][0] == (0.25, 0.0, 0.0) and second[1] == ((0, 2, 1),)
    assert second is not first and read()[1] is second
    assert first[0][0] == (0.0, 0.0, 0.0) and first[1] == FACES


@pytest.mark.parametrize("corruption", [
    "environment", "container", "type", "duplicate", "mesh_id", "scale", "vertices", "faces", "pose",
])
def test_loaded_attestation_rejects_invalid_fresh_snapshot_after_cache_hit(monkeypatch, corruption):
    backend = _backend()
    root = RobotRootState.identity("robot", FrameId.world())
    mesh = CuroboMeshReadback("mesh", (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0), VERTICES, FACES, 41)
    snapshot = CuroboSceneReadback(0, (), (mesh,))
    geometry = CuroboMaterializedGeometry(
        "mesh", Transform((0.0, 0.0, 0.0)), Sphere(1.0), VERTICES, FACES, "a" * 64,
    )
    materialized = CuroboWorldMaterialization(None, (geometry,), ("mesh",), 0, 1, (("mesh", "b" * 64),), "c" * 64)
    bindings = SimpleNamespace(torch=None, warp=object())
    solver = SimpleNamespace(scene_collision_checker=object())
    current = snapshot
    monkeypatch.setattr(module, "read_collision_checker_snapshot", lambda *args, **kwargs: current)

    def capture():
        return backend._loaded_alignment_obstacles(bindings, solver, materialized, root)

    try:
        first = capture()
        assert capture() == first and backend._loaded_mesh_validation_cache._entries
        if corruption == "environment":
            current = replace(snapshot, env_idx=1)
        elif corruption == "container":
            current = replace(snapshot, meshes=[mesh])
        elif corruption == "type":
            current = replace(snapshot, meshes=(object(),))
        elif corruption == "duplicate":
            current = replace(snapshot, meshes=(mesh, mesh))
        else:
            changes = {
                "mesh_id": {"mesh_id": -1},
                "scale": {"scale_baked": False},
                "vertices": {"vertices": ((float("nan"), 0.0, 0.0), *VERTICES[1:])},
                "faces": {"faces": ((0, 2, 1),)},
                "pose": {"pose": (0.1, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)},
            }
            current = replace(snapshot, meshes=(replace(mesh, **changes[corruption]),))
        with pytest.raises(ConfigurationError):
            capture()
        current = snapshot
        assert capture() == first
    finally:
        backend.close()
