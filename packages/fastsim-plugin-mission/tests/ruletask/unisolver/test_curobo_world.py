from __future__ import annotations

import pytest

from ruletask.unisolver.backends.curobo.world import CuroboWorldMaterializer
from ruletask.unisolver.core import (
    Capsule,
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionPolicy,
    CollisionWorld,
    Cuboid,
    FrameId,
    Pose,
    RobotRootState,
    TriangleMesh,
)


class WorldConfig:
    @classmethod
    def from_dict(cls, data):
        return data


def test_world_materializer_uses_typed_geometry_and_filters_door_link() -> None:
    frame = FrameId("planning:test")
    source = CollisionWorld(
        frame_id=frame,
        revision=2,
        objects=(
            CollisionObject(
                "fridge",
                Pose(frame, (1.0, 2.0, 3.0), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "door",
                        (
                            CollisionElement(
                                "door",
                                Cuboid((0.8, 0.05, 1.2)),
                            ),
                            CollisionElement(
                                "handle",
                                Capsule(
                                    0.01,
                                    (0.0, 0.0, -0.1),
                                    (0.0, 0.0, 0.1),
                                ),
                            ),
                        ),
                    ),
                ),
            ),
            CollisionObject(
                "counter",
                Pose(frame, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (
                            CollisionElement(
                                "counter",
                                TriangleMesh("counter.obj", (1.0, 2.0, 1.0)),
                            ),
                        ),
                    ),
                ),
            ),
        ),
    )
    world = CuroboWorldMaterializer(WorldConfig).materialize(
        source,
        RobotRootState.identity("robot", frame),
        CollisionPolicy(frozenset({"door"})),
    )
    assert "door" not in world.get("cuboid", {})
    assert world["capsule"]["handle"]["radius"] == 0.01
    assert world["mesh"]["counter"]["scale"] == [1.0, 2.0, 1.0]


def test_world_materializer_moves_world_into_robot_origin_and_filters_by_radius() -> None:
    frame = FrameId.world()
    world = CollisionWorld(
        frame_id=frame,
        revision=1,
        objects=tuple(
            CollisionObject(
                object_id=object_id,
                pose=Pose(frame, position, (1.0, 0.0, 0.0, 0.0)),
                links=(
                    CollisionLink(
                        "root",
                        (
                            CollisionElement(
                                f"{object_id}/collision/0",
                                Cuboid((0.2, 0.2, 0.2)),
                            ),
                        ),
                    ),
                ),
            )
            for object_id, position in (
                ("near", (11.0, 1.0, 0.0)),
                ("far", (20.0, 0.0, 0.0)),
            )
        )
        + (
            CollisionObject(
                "far_mesh",
                Pose(frame, (20.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (
                            CollisionElement(
                                "far_mesh/collision/0",
                                TriangleMesh("far.obj", bounding_radius=0.5),
                            ),
                        ),
                    ),
                ),
            ),
        ),
    )
    root = RobotRootState(
        "robot",
        Pose(frame, (10.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        revision=4,
    )

    native = CuroboWorldMaterializer(WorldConfig).materialize(
        world,
        robot_root=root,
        filter_radius=4.0,
    )

    assert native["cuboid"]["near/collision/0"]["pose"][:3] == pytest.approx(
        (1.0, 1.0, 0.0)
    )
    assert "far/collision/0" not in native["cuboid"]
    assert "mesh" not in native


def test_world_materializer_applies_robot_root_orientation() -> None:
    frame = FrameId.world()
    world = CollisionWorld(
        frame,
        1,
        (
            CollisionObject(
                "box",
                Pose(frame, (10.0, 1.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement("box/collision/0", Cuboid((0.2, 0.2, 0.2))),),
                    ),
                ),
            ),
        ),
    )
    half_sqrt = 0.7071067811865476
    root = RobotRootState(
        "robot",
        Pose(frame, (10.0, 0.0, 0.0), (half_sqrt, 0.0, 0.0, half_sqrt)),
        revision=1,
    )

    native = CuroboWorldMaterializer(WorldConfig).materialize(world, root)

    pose = native["cuboid"]["box/collision/0"]["pose"]
    assert pose[:3] == pytest.approx((1.0, 0.0, 0.0), abs=1e-12)
    assert pose[3:] == pytest.approx(
        (half_sqrt, 0.0, 0.0, -half_sqrt),
        abs=1e-12,
    )
