from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.unisolver.core import CollisionPolicy, Ok, Transform
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError

from .test_curobo_backend import motion_bindings, v2_motion_bindings
from .test_curobo_world_reuse import _backend, _context


def _prepared():
    backend = _backend()
    context = _context(1)
    obstacle = context.collision_world.objects[-1]
    extra = replace(
        obstacle, object_id=obstacle.object_id + "-second",
        pose=replace(obstacle.pose, position=(0.3, 0.2, 0.2)),
        links=tuple(replace(link, collisions=tuple(
            replace(collision, collision_id=collision.collision_id + "-second")
            for collision in link.collisions
        )) for link in obstacle.links),
    )
    context = replace(context, collision_world=replace(
        context.collision_world, objects=(*context.collision_world.objects, extra),
    ))
    bindings = v2_motion_bindings()
    backend._motion_bindings = bindings
    assert backend.apply_arm_planning_context(context) == Ok(None)
    materialized = backend._materialized_world(
        bindings, context.collision_world, context.robot_root, CollisionPolicy(), include_geometry_facts=True,
    )
    _, solver = backend._ensure_motion(
        context.collision_world, context.robot_root, CollisionPolicy(), materialized=materialized,
    )
    return backend, bindings, materialized, solver


def _moved(materialized):
    return replace(materialized, geometries=tuple(
        replace(geometry, robot_root_from_geometry=Transform(
            (geometry.robot_root_from_geometry.position[0] + 0.125,
             *geometry.robot_root_from_geometry.position[1:]),
            geometry.robot_root_from_geometry.quaternion,
        )) for geometry in materialized.geometries
    ))


def test_all_changed_poses_share_two_input_tensors_one_call_and_one_roadmap_reset(monkeypatch):
    backend, bindings, materialized, solver = _prepared()
    moved = _moved(materialized)
    assert len(moved.geometries) > 1
    calls, tensors, resets = [], [], []
    original = solver.scene_collision_checker.update_obstacle_poses
    as_tensor = bindings.torch.as_tensor

    def batch(names, poses, *, env_idx):
        calls.append((names, poses, env_idx))
        original(names, poses, env_idx=env_idx)

    def tensor(*args, **kwargs):
        value = as_tensor(*args, **kwargs)
        tensors.append(value)
        return value

    def forbidden_scalar(*args, **kwargs):
        raise AssertionError("batch updates must not call the scalar native API")

    monkeypatch.setattr(solver.scene_collision_checker, "update_obstacle_poses", batch)
    monkeypatch.setattr(solver.scene_collision_checker, "update_obstacle_pose", forbidden_scalar, raising=False)
    monkeypatch.setattr(bindings.torch, "as_tensor", tensor)
    solver.graph_planner = SimpleNamespace(reset_buffer=lambda: resets.append(True))
    try:
        assert backend._update_motion_poses(bindings, solver, moved, backend._motion_world_key)
        assert len(calls) == 1 and len(tensors) == 2 and resets == [True]
        names, poses, env = calls[0]
        assert names == tuple(sorted(materialized.obstacle_ids)) and env == 0
        assert poses.position.shape == (len(names), 3)
        assert poses.quaternion.shape == (len(names), 4)
        expected = {item.collision_id: item.robot_root_from_geometry for item in moved.geometries}
        for index, name in enumerate(names):
            assert poses.position[index].tolist() == pytest.approx(expected[name].position)
            assert poses.quaternion[index].tolist() == pytest.approx(expected[name].quaternion)
        assert len(solver.worlds) == 1
    finally:
        backend.close()


def test_unchanged_poses_do_not_allocate_or_reset_roadmap(monkeypatch):
    backend, bindings, materialized, solver = _prepared()

    def forbidden(*args, **kwargs):
        raise AssertionError("unchanged poses need no native writes, tensor allocation or roadmap reset")

    monkeypatch.setattr(solver.scene_collision_checker, "update_obstacle_poses", forbidden)
    monkeypatch.setattr(bindings.torch, "as_tensor", forbidden)
    solver.graph_planner = SimpleNamespace(reset_buffer=forbidden)
    try:
        assert backend._update_motion_poses(bindings, solver, materialized, backend._motion_world_key)
    finally:
        backend.close()


def test_missing_v2_batch_capability_is_rejected_before_topology_mutation(monkeypatch):
    backend, bindings, materialized, solver = _prepared()
    geometry = materialized.geometries[-1]
    renamed = replace(geometry, collision_id=geometry.collision_id + "-new")
    changed = replace(materialized, geometries=(*materialized.geometries[:-1], renamed), obstacle_ids=tuple(sorted(
        (*materialized.obstacle_ids[:-1], renamed.collision_id),
    )))
    calls = []
    monkeypatch.setattr(solver.scene_collision_checker, "update_obstacle_poses", None)
    monkeypatch.setattr(
        solver.scene_collision_checker, "apply_obstacle_updates",
        lambda *args, **kwargs: calls.append(args), raising=False,
    )
    try:
        with pytest.raises(ConfigurationError, match="update_obstacle_poses"):
            backend._update_motion_poses(bindings, solver, changed, backend._motion_world_key)
        assert calls == [] and len(solver.worlds) == 1
    finally:
        backend.close()


def test_legacy_motion_gen_keeps_its_existing_world_update_path(monkeypatch):
    backend, _, materialized, solver = _prepared()
    monkeypatch.setattr(solver.scene_collision_checker, "update_obstacle_poses", None)
    try:
        assert not backend._update_motion_poses(motion_bindings(), solver, materialized, backend._motion_world_key)
    finally:
        backend.close()
