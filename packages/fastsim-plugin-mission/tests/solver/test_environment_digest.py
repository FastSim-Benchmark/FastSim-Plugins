from fastsim_plugin_mission.task.solver.environment_digest import planning_environment_digest
from fastsim_plugin_mission.task.unisolver import (
    AttachedObject,
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionWorld,
    Cuboid,
    FrameId,
    Pose,
    RobotAttachmentState,
    Transform,
)


def _object(object_id: str, x: float) -> CollisionObject:
    return CollisionObject(
        object_id=object_id,
        pose=Pose(FrameId("world"), (x, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        links=(
            CollisionLink(
                link_id=f"{object_id}-link",
                collisions=(
                    CollisionElement(
                        collision_id=f"{object_id}-collision",
                        geometry=Cuboid((1.0, 1.0, 1.0)),
                    ),
                ),
            ),
        ),
    )


def test_environment_digest_is_order_stable_and_content_sensitive() -> None:
    frame = FrameId("world")
    first = _object("first", 0.0)
    second = _object("second", 1.0)
    attachments = RobotAttachmentState(
        robot_id="robot",
        revision=7,
        attachments=(
            AttachedObject(
                object_id="second",
                robot_id="robot",
                robot_link="tool",
                link_from_object=Transform(),
            ),
        ),
    )
    ordered = planning_environment_digest(
        7,
        CollisionWorld(frame, 7, (first, second)),
        attachments,
    )
    reordered = planning_environment_digest(
        7,
        CollisionWorld(frame, 7, (second, first)),
        attachments,
    )
    moved = planning_environment_digest(
        7,
        CollisionWorld(frame, 7, (first, _object("second", 1.1))),
        attachments,
    )
    detached = planning_environment_digest(
        7,
        CollisionWorld(frame, 7, (first, second)),
        RobotAttachmentState.empty("robot", revision=7),
    )

    assert ordered == reordered
    assert ordered != moved
    assert ordered != detached


def test_authored_filters_invalidate_world_and_payload_geometry_digest():
    from dataclasses import replace

    from fastsim_plugin_mission.task.solver.environment_digest import collision_world_digest
    from fastsim_plugin_mission.task.unisolver.core.attachments import attached_object_geometry_sha256
    from fastsim_plugin_mission.task.unisolver.core.collision_world import CollisionFilter

    original = _object("plug", 0.0)
    link = original.links[0]
    changed = replace(
        original,
        links=(
            replace(
                link, collisions=(replace(link.collisions[0], collision_filter=CollisionFilter("plug", ("table",))),)
            ),
        ),
    )
    attachment = AttachedObject("plug", "robot", "tool", Transform())
    assert attached_object_geometry_sha256(original, attachment) != attached_object_geometry_sha256(changed, attachment)
    assert collision_world_digest(CollisionWorld(FrameId("world"), 0, (original,))) != collision_world_digest(
        CollisionWorld(FrameId("world"), 0, (changed,))
    )
