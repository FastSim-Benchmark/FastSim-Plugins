from __future__ import annotations

import gc
import weakref
from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.unisolver.backends.curobo import backend as module
from fastsim_plugin_mission.task.unisolver.backends.curobo.readback import (
    CuroboSceneReadback,
    read_collision_checker_snapshot,
)
from fastsim_plugin_mission.task.unisolver.core import CollisionPolicy, FrameId, RobotRootState

from .test_curobo_backend import _large_native_world
from .test_curobo_pose_batch import _prepared
from .test_curobo_readback import FakeWarp, _cpu_checker
from .test_curobo_world_reuse import _backend, _context


@pytest.mark.parametrize("repeat", [None, True, False])
@pytest.mark.parametrize("already_warm", [False, True])
def test_retired_planner_releases_cyclic_resources_before_replacement(repeat, already_warm):
    backend = _backend()
    if repeat is not None:
        backend.config = replace(backend.config, warmup_on_model_rebuild=repeat)
    else:
        assert backend.config.warmup_on_model_rebuild is True
    backend._motion_warmup_completed = already_warm
    calls = []

    class Resource:
        def __init__(self):
            self.cycle = self

    class Planner:
        def __init__(self):
            self.resource = Resource()

        def reset(self):
            calls.append("reset")

        def destroy(self):
            calls.append("destroy")

    was_enabled = gc.isenabled()
    gc.disable()
    try:
        backend._motion = Planner()
        resource = weakref.ref(backend._motion.resource)
        backend._retire_motion_model()
        assert calls == ["reset", "destroy"]
        assert backend._motion is None
        assert resource() is None
        assert backend._motion_warmup_completed is (already_warm and repeat is False)
    finally:
        backend.close()
        gc.collect()
        if was_enabled:
            gc.enable()


def _populated(backend, bindings):
    checker, *_ = _cpu_checker()

    def read():
        return read_collision_checker_snapshot(
            checker, torch_module=bindings.torch, warp_module=FakeWarp, cache=backend._readback_cache,
        ).meshes[0]

    first = read()
    assert read().vertices is first.vertices
    backend._loaded_mesh_validation_cache.validate(first.vertices, first.faces, first.name)
    assert backend._loaded_mesh_validation_cache._entries
    return read, first


def test_loaded_alignment_passes_the_owned_cache_and_fresh_metadata(monkeypatch):
    backend, bindings, _, _ = _prepared()
    root = RobotRootState.identity("robot", FrameId.world())
    empty = backend._materialized_world(bindings, None, root, CollisionPolicy(), include_geometry_facts=True)
    calls = []

    def snapshot(checker, *, torch_module, warp_module, env_idx, cache):
        calls.append((checker, torch_module, warp_module, env_idx, cache))
        return CuroboSceneReadback(env_idx=env_idx, cuboids=(), meshes=())

    checker = object()
    monkeypatch.setattr(module, "read_collision_checker_snapshot", snapshot)
    try:
        assert backend._loaded_alignment_obstacles(
            bindings, SimpleNamespace(scene_collision_checker=checker), empty, root,
        )[0] == ()
        assert calls == [(checker, bindings.torch, bindings.warp, 0, backend._readback_cache)]
    finally:
        backend.close()


@pytest.mark.parametrize("boundary", ["close", "suspend", "warmup_failure", "attachment_failure", "world_failure"])
def test_native_release_boundaries_discard_owned_gpu_and_cpu_readback_cache(monkeypatch, boundary):
    backend, bindings, materialized, solver = _prepared()
    read, first = _populated(backend, bindings)

    def fail(*args, **kwargs):
        raise RuntimeError("native operation failed")

    try:
        if boundary == "close":
            # Cache resources must be detached even when native cleanup fails.
            monkeypatch.setattr(solver, "destroy", fail)
            with pytest.raises(RuntimeError, match="native operation failed"):
                backend.close()
        elif boundary == "suspend":
            backend._suspend_native()
        elif boundary == "warmup_failure":
            monkeypatch.setattr(backend, "_warmup_motion", fail)
            with pytest.raises(RuntimeError, match="native operation failed"):
                backend.prepare()
        elif boundary == "attachment_failure":
            backend._poison_motion_after_attachment_rollback(solver, RuntimeError("rollback failed"))
        else:
            monkeypatch.setattr(backend, "_sync_world", fail)
            context = _context(2)
            backend._motion_world_key = None
            with pytest.raises(RuntimeError, match="native operation failed"):
                backend._ensure_motion(
                    context.collision_world, context.robot_root, CollisionPolicy(), materialized=materialized,
                )
        assert backend._motion is None
        assert not backend._loaded_mesh_validation_cache._entries
        assert backend._loaded_mesh_validation_cache._retained_bytes == 0
        assert read().vertices is not first.vertices
    finally:
        backend.close()


def test_backend_instances_do_not_share_device_or_cpu_geometry_cache():
    backend, bindings, _, _ = _prepared()
    other = _backend()
    try:
        _, first = _populated(backend, bindings)
        _, second = _populated(other, bindings)
        assert backend._readback_cache is not other._readback_cache
        assert backend._loaded_mesh_validation_cache is not other._loaded_mesh_validation_cache
        assert first.vertices is not second.vertices
    finally:
        backend.close()
        other.close()


def test_capacity_rebuild_discards_cpu_validation_results():
    backend, bindings, _, solver = _prepared()
    _populated(backend, bindings)
    try:
        root = RobotRootState.identity("robot", FrameId.world())
        _, replacement = backend._ensure_motion(
            _large_native_world(2, mesh_count=2), root, CollisionPolicy(),
        )
        assert replacement is not solver
        assert not backend._loaded_mesh_validation_cache._entries
        assert backend._loaded_mesh_validation_cache._retained_bytes == 0
    finally:
        backend.close()
