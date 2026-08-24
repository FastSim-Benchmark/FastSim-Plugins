from __future__ import annotations

import pytest

from fastsim_plugin_mission.task.unisolver.core import (
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionWorld,
    Cuboid,
    Err,
    FrameId,
    LinkPoseUpdate,
    ObjectPoseUpdate,
    Ok,
    Pose,
    Transform,
    WorldUpdateErrorCode,
    flatten_collision_world,
)
from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    remove_collision_objects,
    replace_collision_world,
    update_link_poses,
    update_object_poses,
    upsert_collision_objects,
)


def collision_world() -> CollisionWorld:
    frame = FrameId.world()
    return CollisionWorld(
        frame_id=frame,
        revision=1,
        objects=(
            CollisionObject(
                object_id="cabinet",
                pose=Pose(frame, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
                revision=1,
                links=(
                    CollisionLink(
                        link_id="door",
                        object_from_link=Transform(position=(0.0, 2.0, 0.0)),
                        collisions=(
                            CollisionElement(
                                collision_id="cabinet/door/collision/0",
                                geometry=Cuboid((1.0, 0.1, 2.0)),
                                local_pose=Transform(position=(0.0, 0.0, 0.5)),
                            ),
                        ),
                    ),
                ),
            ),
        ),
    )


def test_hierarchical_collision_world_resolves_final_pose() -> None:
    flattened = flatten_collision_world(collision_world())

    assert len(flattened) == 1
    assert flattened[0].collision_id == "cabinet/door/collision/0"
    assert flattened[0].pose.position == pytest.approx((1.0, 2.0, 0.5))


def test_object_and_link_pose_updates_are_revisioned_and_atomic() -> None:
    world = collision_world()
    conflicting_object_result = update_object_poses(
        world,
        (
            ObjectPoseUpdate(
                "cabinet",
                Pose(world.frame_id, (2.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
                1,
            ),
        ),
        world_revision=2,
    )
    assert isinstance(conflicting_object_result, Err)
    assert (
        conflicting_object_result.error.code
        is WorldUpdateErrorCode.REVISION_CONFLICT
    )

    object_result = update_object_poses(
        world,
        (
            ObjectPoseUpdate(
                "cabinet",
                Pose(world.frame_id, (2.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
                2,
            ),
        ),
        world_revision=2,
    )
    assert isinstance(object_result, Ok)
    assert object_result.value.objects[0].links is world.objects[0].links
    assert flatten_collision_world(object_result.value)[0].pose.position == pytest.approx(
        (2.0, 2.0, 0.5)
    )

    link_result = update_link_poses(
        world,
        (
            LinkPoseUpdate(
                "cabinet",
                "door",
                Transform(position=(0.0, 3.0, 0.0)),
                1,
            ),
        ),
        world_revision=2,
    )
    assert isinstance(link_result, Ok)
    assert flatten_collision_world(link_result.value)[0].pose.position == pytest.approx(
        (1.0, 3.0, 0.5)
    )
    assert (
        link_result.value.objects[0].links[0].collisions
        is world.objects[0].links[0].collisions
    )


def test_object_upsert_and_removal_change_topology_explicitly() -> None:
    world = collision_world()
    table = CollisionObject(
        "table",
        Pose(world.frame_id, (3.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        (
            CollisionLink(
                "root",
                (CollisionElement("table/collision/0", Cuboid((1.0, 1.0, 1.0))),),
            ),
        ),
        revision=1,
    )

    upserted = upsert_collision_objects(world, (table,), world_revision=2)
    assert isinstance(upserted, Ok)
    assert tuple(item.object_id for item in upserted.value.objects) == (
        "cabinet",
        "table",
    )

    removed = remove_collision_objects(
        upserted.value,
        ("cabinet",),
        world_revision=3,
    )
    assert isinstance(removed, Ok)
    assert tuple(item.object_id for item in removed.value.objects) == ("table",)

    unknown = remove_collision_objects(
        removed.value,
        ("missing",),
        world_revision=4,
    )
    assert isinstance(unknown, Err)
    assert unknown.error.code is WorldUpdateErrorCode.UNKNOWN_OBJECT


def test_link_update_rejects_unknown_link_without_partial_change() -> None:
    world = collision_world()
    result = update_link_poses(
        world,
        (
            LinkPoseUpdate("cabinet", "door", Transform(position=(0.0, 3.0, 0.0)), 1),
            LinkPoseUpdate("cabinet", "missing", Transform(), 1),
        ),
        world_revision=2,
    )

    assert isinstance(result, Err)
    assert result.error.code is WorldUpdateErrorCode.UNKNOWN_LINK
    assert flatten_collision_world(world)[0].pose.position == pytest.approx(
        (1.0, 2.0, 0.5)
    )


def test_world_replacement_rejects_revision_regression() -> None:
    world = collision_world()
    stale = CollisionWorld(world.frame_id, 0, world.objects)

    result = replace_collision_world(world, stale)

    assert isinstance(result, Err)
    assert result.error.code is WorldUpdateErrorCode.STALE_REVISION


def test_transform_inverse_round_trip() -> None:
    transform = Transform(
        position=(1.0, 2.0, 3.0),
        quaternion=(0.7071067811865476, 0.0, 0.0, 0.7071067811865476),
    )
    identity = transform.inverse().compose(transform)

    assert identity.position == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)
    assert identity.quaternion == pytest.approx((1.0, 0.0, 0.0, 0.0))
