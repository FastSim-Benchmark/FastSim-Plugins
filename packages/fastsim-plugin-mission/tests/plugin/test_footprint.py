from __future__ import annotations

import pytest

from fastsim_plugin_mission.runtime import (
    FootprintProjectionErrorCode,
    GeometryAttachment,
    GeometryPlanningSnapshot,
    project_navigation_footprint,
)
from fastsim_plugin_mission.task import Err, Ok
from fastsim_plugin_mission.task.unisolver.core import (
    Capsule,
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionWorld,
    Cuboid,
    Cylinder,
    FrameId,
    Pose,
    Sphere,
    Transform,
    TriangleMesh,
)

FRAME = FrameId.world()


def collision_object(
    entity_id: str,
    x: float,
    geometry,
) -> CollisionObject:
    return CollisionObject(
        object_id=entity_id,
        pose=Pose(FRAME, (x, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        links=(
            CollisionLink(
                link_id="root",
                collisions=(
                    CollisionElement(
                        f"{entity_id}/collision/0",
                        geometry,
                        Transform(),
                    ),
                ),
                revision=4,
            ),
        ),
        revision=4,
    )


def planning_snapshot(
    *objects: CollisionObject,
    attachments: tuple[GeometryAttachment, ...] = (),
) -> GeometryPlanningSnapshot:
    return GeometryPlanningSnapshot(
        observation_id="observation:4",
        generation=0,
        source_revision="world:4",
        sequence=4,
        world=CollisionWorld(FRAME, 4, tuple(objects)),
        model_tokens=(),
        robot_entity_id="robot:main",
        attachments=attachments,
    )


def test_projection_includes_robot_and_attached_payload_in_robot_frame() -> None:
    robot = collision_object("robot:main", 10.0, Cuboid((1.0, 0.6, 0.4)))
    payload = collision_object("entity:payload", 11.0, Cuboid((0.4, 0.2, 0.2)))
    snapshot = planning_snapshot(
        robot,
        payload,
        attachments=(
            GeometryAttachment("entity:payload", "robot:main", "gripper"),
        ),
    )

    projected = project_navigation_footprint(snapshot)

    assert isinstance(projected, Ok)
    footprint = projected.value.navigation_footprint
    assert footprint is not None
    assert footprint.revision == 4
    assert len(footprint.polygons) == 2
    robot_x = tuple(point[0] for point in footprint.polygons[0])
    payload_x = tuple(point[0] for point in footprint.polygons[1])
    assert min(robot_x) == pytest.approx(-0.5)
    assert max(robot_x) == pytest.approx(0.5)
    assert min(payload_x) == pytest.approx(0.8)
    assert max(payload_x) == pytest.approx(1.2)


@pytest.mark.parametrize(
    "geometry",
    [
        Sphere(0.2),
        Cylinder(0.2, 0.5),
        Capsule(0.1, (0.0, 0.0, -0.2), (0.0, 0.0, 0.2)),
        TriangleMesh("robot.obj", scale=(1.0, 2.0, 1.0), bounding_radius=0.3),
    ],
)
def test_projection_conservatively_supports_round_and_bounded_mesh_geometry(
    geometry,
) -> None:
    projected = project_navigation_footprint(
        planning_snapshot(collision_object("robot:main", 0.0, geometry))
    )

    assert isinstance(projected, Ok)
    footprint = projected.value.navigation_footprint
    assert footprint is not None
    assert len(footprint.polygons[0]) >= 4


def test_projection_rejects_mesh_without_conservative_bound() -> None:
    projected = project_navigation_footprint(
        planning_snapshot(
            collision_object(
                "robot:main",
                0.0,
                TriangleMesh("robot.obj"),
            )
        )
    )

    assert isinstance(projected, Err)
    assert projected.error.code is FootprintProjectionErrorCode.MESH_BOUND_MISSING
    assert projected.error.collision_id == "robot:main/collision/0"


def test_projection_rejects_missing_robot_and_payload_geometry() -> None:
    payload = collision_object("entity:payload", 0.0, Cuboid((0.2, 0.2, 0.2)))
    missing_robot = project_navigation_footprint(planning_snapshot(payload))
    robot = collision_object("robot:main", 0.0, Cuboid((0.2, 0.2, 0.2)))
    missing_payload = project_navigation_footprint(
        planning_snapshot(
            robot,
            attachments=(
                GeometryAttachment("entity:payload", "robot:main", "gripper"),
            ),
        )
    )

    assert isinstance(missing_robot, Err)
    assert missing_robot.error.code is FootprintProjectionErrorCode.ROBOT_MISSING
    assert isinstance(missing_payload, Err)
    assert (
        missing_payload.error.code
        is FootprintProjectionErrorCode.ATTACHMENT_MISSING
    )


def test_projection_rejects_robot_without_collision_geometry() -> None:
    robot = CollisionObject(
        object_id="robot:main",
        pose=Pose(FRAME, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        links=(),
        revision=4,
    )

    projected = project_navigation_footprint(planning_snapshot(robot))

    assert isinstance(projected, Err)
    assert projected.error.code is FootprintProjectionErrorCode.GEOMETRY_MISSING
