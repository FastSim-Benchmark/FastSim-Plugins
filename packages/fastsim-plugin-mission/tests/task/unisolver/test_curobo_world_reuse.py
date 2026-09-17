from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.unisolver.arm import ArmPlanningContext
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.backends.curobo import world as module
from fastsim_plugin_mission.task.unisolver.core import (
    CollisionPolicy,
    Cuboid,
    FrameId,
    Ok,
    Pose,
    RobotAttachmentState,
    RobotRootState,
    TriangleMesh,
)

from .test_curobo_backend import FakeWorldConfig, _floor_cutoff_world, robot_config, v2_motion_bindings


def _context(revision):
    world = _floor_cutoff_world(revision)
    world = replace(world, objects=tuple(replace(
        item, revision=revision, links=tuple(replace(link, revision=revision) for link in item.links),
    ) for item in world.objects))
    return ArmPlanningContext(
        revision, world, RobotRootState.identity("robot", world.frame_id, revision=revision),
        RobotAttachmentState.empty("robot", revision=revision),
    )


def _backend():
    return CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu", collision_cache={"obb": 4, "mesh": 1}),
        motion_bindings_loader=v2_motion_bindings,
    )


def test_new_capture_revision_reuses_materialization_and_loaded_native_world():
    backend = _backend()
    first = _context(1)
    assert backend.apply_arm_planning_context(first) == Ok(None)
    bindings, solver = backend._ensure_motion(first.collision_world, first.robot_root, CollisionPolicy())
    materialized = backend._materialized_world(
        bindings, first.collision_world, first.robot_root, CollisionPolicy(), include_geometry_facts=True,
    )
    new = _context(2)
    assert backend.apply_arm_planning_context(new) == Ok(None)
    assert backend._materialized_world(
        bindings, new.collision_world, new.robot_root, CollisionPolicy(), include_geometry_facts=True,
    ) is materialized
    _, current = backend._ensure_motion(new.collision_world, new.robot_root, CollisionPolicy())
    assert current is solver and len(solver.worlds) == 1
    assert backend.arm_planning_context is new  # New authority metadata is not discarded.
    backend.close()
    assert backend._materialization_cache is backend._world_materializer is None


@pytest.mark.parametrize("change", ["pose", "shape", "remove", "root", "floor", "policy"])
def test_actual_world_changes_never_reuse_stale_native_world(change):
    backend = _backend()
    first = _context(1)
    assert backend.apply_arm_planning_context(first) == Ok(None)
    _, solver = backend._ensure_motion(first.collision_world, first.robot_root, CollisionPolicy())
    new = _context(2)
    world = new.collision_world
    policy = CollisionPolicy()
    if change in {"pose", "shape"}:
        obstacle = world.objects[-1]
        if change == "pose":
            obstacle = replace(obstacle, pose=replace(obstacle.pose, position=(0.5, 0.0, 0.5)))
        else:
            link = obstacle.links[0]
            element = replace(link.collisions[0], geometry=Cuboid((0.1, 0.1, 0.1)))
            obstacle = replace(obstacle, links=(replace(link, collisions=(element,)),))
        new = replace(new, collision_world=replace(world, objects=(*world.objects[:-1], obstacle)))
    elif change == "remove":
        new = replace(new, collision_world=replace(world, objects=world.objects[:-1]))
    elif change == "root":
        new = replace(new, robot_root=replace(new.robot_root, pose=Pose(
            FrameId.world(), (0.5, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0),
        )))
    elif change == "floor":
        new = replace(new, native_filter_root=replace(new.robot_root, pose=Pose(
            FrameId.world(), (0.0, 0.0, -0.15), (1.0, 0.0, 0.0, 0.0),
        )))
    else:
        policy = CollisionPolicy(frozenset({"obstacle/collision/0"}))
    assert backend.apply_arm_planning_context(new) == Ok(None)
    _, current = backend._ensure_motion(new.collision_world, new.robot_root, policy)
    assert current is solver and len(solver.worlds) == 2
    fresh = _backend()
    assert fresh.apply_arm_planning_context(new) == Ok(None)
    _, oracle = fresh._ensure_motion(new.collision_world, new.robot_root, policy)
    assert solver.worlds[-1] == oracle.worlds[-1]
    backend.close()
    fresh.close()


def test_pose_changes_reuse_local_geometry_but_recompute_poses_and_admission(monkeypatch):
    backend = _backend()
    bindings = v2_motion_bindings()
    first = _context(1)
    assert backend.apply_arm_planning_context(first) == Ok(None)
    backend._materialized_world(
        bindings, first.collision_world, first.robot_root, CollisionPolicy(), include_geometry_facts=True,
    )
    original = module._materialized_mesh
    calls = []

    def counted(shape):
        calls.append(shape)
        return original(shape)

    monkeypatch.setattr(module, "_materialized_mesh", counted)
    new = _context(2)
    new = replace(new, robot_root=replace(new.robot_root, pose=Pose(
        FrameId.world(), (0.5, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0),
    )))
    assert backend.apply_arm_planning_context(new) == Ok(None)
    materialized = backend._materialized_world(
        bindings, new.collision_world, new.robot_root, CollisionPolicy(), include_geometry_facts=True,
    )
    assert calls == []
    assert materialized.geometries[0].robot_root_from_geometry.position[0] == -0.5
    backend.close()


def test_local_obj_cache_avoids_reads_until_file_or_scale_changes(tmp_path, monkeypatch):
    path = tmp_path / ("a" * 64 + ".obj")
    path.write_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", encoding="ascii")
    materializer = module.CuroboWorldMaterializer(FakeWorldConfig)
    shape = TriangleMesh(path, (1.0, 1.0, 1.0), 2.0)
    original = module._triangle_mesh
    calls = []

    def counted(value):
        calls.append(value)
        return original(value)

    monkeypatch.setattr(module, "_triangle_mesh", counted)
    first = materializer._local_mesh(shape)
    assert materializer._local_mesh(shape) is first
    assert len(calls) == 1
    scaled = materializer._local_mesh(replace(shape, scale=(2.0, 2.0, 2.0)))
    assert len(calls) == 2 and scaled[0][0] != first[0][0]
    path.write_text("v 0 0 0\nv 2 0 0\nv 0 2 0\nf 1 2 3\n", encoding="ascii")
    changed = materializer._local_mesh(shape)
    assert len(calls) == 3 and changed[0][0] != first[0][0]
    assert materializer._mesh_cache_bytes <= 256 * 1024 * 1024


def test_same_revision_conflict_is_still_rejected_before_cache_reuse():
    backend = _backend()
    current = _context(2)
    assert backend.apply_arm_planning_context(current) == Ok(None)
    conflict = replace(current, robot_root=replace(current.robot_root, pose=Pose(
        FrameId.world(), (1.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0),
    )))
    assert backend.apply_arm_planning_context(conflict).error.code.value == "revision_conflict"
    assert backend.apply_arm_planning_context(_context(1)).error.code.value == "stale_revision"
    assert backend.arm_planning_context is current
    backend.close()


@pytest.mark.parametrize("failure", [False, True])
def test_v2_pose_only_sync_updates_changed_id_without_clearing_world_and_fails_closed(monkeypatch, failure):
    backend = _backend()
    first = _context(1)
    assert backend.apply_arm_planning_context(first) == Ok(None)
    bindings = v2_motion_bindings()
    backend._motion_bindings = bindings
    materialized = backend._materialized_world(
        bindings, first.collision_world, first.robot_root, CollisionPolicy(), include_geometry_facts=True,
    )
    _, solver = backend._ensure_motion(
        first.collision_world, first.robot_root, CollisionPolicy(), materialized=materialized,
    )
    updates, resets = [], []

    def update_poses(names, poses, *, env_idx):
        updates.append((names, poses, env_idx))
        if failure:
            raise RuntimeError("native pose update failed")

    def forbidden_clear():
        raise AssertionError("pose-only update must preserve loaded mesh slots")

    monkeypatch.setattr(solver.scene_collision_checker, "update_obstacle_poses", update_poses)
    monkeypatch.setattr(solver, "clear_scene_cache", forbidden_clear)
    solver.graph_planner = SimpleNamespace(reset_buffer=lambda: resets.append(True))
    new = _context(2)
    obstacle = new.collision_world.objects[-1]
    obstacle = replace(obstacle, pose=replace(obstacle.pose, position=(0.5, 0.0, 0.5)))
    new = replace(new, collision_world=replace(
        new.collision_world, objects=(*new.collision_world.objects[:-1], obstacle),
    ))
    assert backend.apply_arm_planning_context(new) == Ok(None)
    moved = backend._materialized_world(
        bindings, new.collision_world, new.robot_root, CollisionPolicy(), include_geometry_facts=True,
    )
    if failure:
        with pytest.raises(RuntimeError, match="native pose update failed"):
            backend._ensure_motion(new.collision_world, new.robot_root, CollisionPolicy(), materialized=moved)
        assert backend._motion is None and solver.destroy_called
    else:
        _, current = backend._ensure_motion(
            new.collision_world, new.robot_root, CollisionPolicy(), materialized=moved,
        )
        assert current is solver and len(solver.worlds) == 1
        assert resets == [True]
    assert len(updates) == 1
    assert updates[0][0] == ("obstacle/collision/0",) and updates[0][2] == 0
    assert updates[0][1].position.shape == (1, 3)
    assert updates[0][1].position[0].tolist() == pytest.approx([0.5, 0.0, 0.5])
    backend.close()
