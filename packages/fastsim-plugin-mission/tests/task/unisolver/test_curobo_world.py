from __future__ import annotations

import math

import pytest

from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
    _primitive_mesh as _capture_primitive_mesh,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.world import (
    CuroboWorldMaterializer,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.world import (
    _primitive_mesh as _native_primitive_mesh,
)
from fastsim_plugin_mission.task.unisolver.core import (
    Capsule,
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionPolicy,
    CollisionWorld,
    Cuboid,
    Cylinder,
    FrameId,
    Pose,
    RobotRootState,
    Sphere,
    TriangleMesh,
)
from fastsim_plugin_mission.task.unisolver.core.errors import UnsupportedCapabilityError


class WorldConfig:
    @classmethod
    def from_dict(cls, data):
        return data


def _face_halfspace_margin(
    shape: Sphere | Cylinder | Capsule,
) -> float:
    vertices, triangles = _native_primitive_mesh(shape)
    if isinstance(shape, Capsule):
        center = tuple(
            (shape.base[index] + shape.tip[index]) * 0.5 for index in range(3)
        )
    else:
        center = (0.0, 0.0, 0.0)
    minimum_margin = math.inf
    for triangle in triangles:
        first, second, third = (vertices[index] for index in triangle)
        edge_a = tuple(second[index] - first[index] for index in range(3))
        edge_b = tuple(third[index] - first[index] for index in range(3))
        normal = (
            edge_a[1] * edge_b[2] - edge_a[2] * edge_b[1],
            edge_a[2] * edge_b[0] - edge_a[0] * edge_b[2],
            edge_a[0] * edge_b[1] - edge_a[1] * edge_b[0],
        )
        centroid = tuple(
            (first[index] + second[index] + third[index]) / 3.0
            for index in range(3)
        )
        if sum(
            normal[index] * (centroid[index] - center[index])
            for index in range(3)
        ) < 0.0:
            normal = tuple(-value for value in normal)
        normal_length = math.sqrt(sum(value * value for value in normal))
        unit = tuple(value / normal_length for value in normal)
        plane_support = sum(unit[index] * first[index] for index in range(3))
        if isinstance(shape, Sphere):
            analytic_support = shape.radius
        elif isinstance(shape, Cylinder):
            analytic_support = shape.radius * math.hypot(unit[0], unit[1]) + (
                shape.height * 0.5 * abs(unit[2])
            )
        else:
            analytic_support = max(
                sum(unit[index] * endpoint[index] for index in range(3))
                for endpoint in (shape.base, shape.tip)
            ) + shape.radius
        minimum_margin = min(
            minimum_margin,
            plane_support - analytic_support,
        )
    return minimum_margin


@pytest.mark.parametrize(
    "shape",
    (
        Sphere(0.2),
        Cylinder(0.1, 0.4),
        Capsule(0.05, (-0.3, 0.1, -0.2), (0.4, 0.2, 0.3)),
    ),
)
def test_analytic_primitive_mesh_is_a_conservative_outer_surface(shape) -> None:
    assert _face_halfspace_margin(shape) >= -1.0e-12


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
        moving_object_ids=frozenset(),
    )
    assert "door" not in world.get("cuboid", {})
    assert "capsule" not in world
    assert set(world["mesh"]["handle"]) == {"pose", "vertices", "faces"}
    assert world["mesh"]["counter"]["scale"] == [1.0, 2.0, 1.0]


def test_analytic_primitives_use_the_same_inline_mesh_as_alignment_facts() -> None:
    frame = FrameId.world()
    geometries = (
        ("sphere", Sphere(0.2)),
        ("cylinder", Cylinder(0.1, 0.4)),
        ("capsule", Capsule(0.05, (-0.3, 0.0, 0.0), (0.3, 0.0, 0.0))),
    )
    source = CollisionWorld(
        frame,
        1,
        tuple(
            CollisionObject(
                collision_id,
                Pose(frame, (0.0, 0.0, 0.2), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement(collision_id, geometry),),
                    ),
                ),
            )
            for collision_id, geometry in geometries
        ),
    )

    materialized = CuroboWorldMaterializer(WorldConfig).materialize_with_facts(
        source,
        RobotRootState.identity("robot", frame),
        moving_object_ids=frozenset(),
    )

    assert set(materialized.native_world) == {"mesh"}
    assert materialized.obstacle_ids == ("capsule", "cylinder", "sphere")
    assert materialized.collision_cache_requirements == {"cuboid": 0, "mesh": 3}
    for fact in materialized.geometries:
        native = materialized.native_world["mesh"][fact.collision_id]
        captured = _capture_primitive_mesh(fact.geometry)
        assert native["vertices"] == [list(vertex) for vertex in fact.vertices_geometry_m]
        assert native["faces"] == [
            index for triangle in fact.triangles for index in triangle
        ]
        assert captured.vertices == fact.vertices_geometry_m
        assert captured.triangles == fact.triangles

    capsule = next(
        fact for fact in materialized.geometries if fact.collision_id == "capsule"
    )
    assert min(vertex[0] for vertex in capsule.vertices_geometry_m) < -0.35
    assert max(vertex[0] for vertex in capsule.vertices_geometry_m) > 0.35
    assert min(vertex[1] for vertex in capsule.vertices_geometry_m) < -0.05
    assert max(vertex[1] for vertex in capsule.vertices_geometry_m) > 0.05
    assert any(
        vertex[0] == pytest.approx(-0.3, abs=1.0e-12)
        and vertex[1] > 0.05
        and vertex[2] == pytest.approx(0.0, abs=1.0e-12)
        for vertex in capsule.vertices_geometry_m
    )
    assert any(
        vertex[0] == pytest.approx(0.3, abs=1.0e-12)
        and vertex[1] > 0.05
        and vertex[2] == pytest.approx(0.0, abs=1.0e-12)
        for vertex in capsule.vertices_geometry_m
    )


def test_native_mesh_signatures_ignore_pose_and_cover_geometry_scale_and_digest() -> None:
    frame = FrameId.world()
    root = RobotRootState.identity("robot", frame)
    materializer = CuroboWorldMaterializer(WorldConfig)

    def snapshot(
        revision: int,
        geometry: Sphere | TriangleMesh,
        *,
        pose_x: float = 0.0,
    ):
        return materializer.materialize_snapshot(
            CollisionWorld(
                frame,
                revision,
                (
                    CollisionObject(
                        "obstacle",
                        Pose(
                            frame,
                            (pose_x, 0.0, 0.0),
                            (1.0, 0.0, 0.0, 0.0),
                        ),
                        (
                            CollisionLink(
                                "root",
                                (CollisionElement("mesh", geometry),),
                            ),
                        ),
                    ),
                ),
            ),
            root,
            moving_object_ids=frozenset(),
        )

    sphere = snapshot(1, Sphere(0.1))
    moved = snapshot(2, Sphere(0.1), pose_x=2.0)
    resized = snapshot(3, Sphere(0.2), pose_x=2.0)
    assert sphere.native_mesh_signatures == moved.native_mesh_signatures
    assert sphere.native_mesh_scene_sha256 == moved.native_mesh_scene_sha256
    assert resized.native_mesh_signatures != sphere.native_mesh_signatures
    assert resized.native_mesh_scene_sha256 != sphere.native_mesh_scene_sha256

    source_a = snapshot(4, TriangleMesh(f"/capture/{'a' * 64}.obj"))
    rescaled_a = snapshot(
        5,
        TriangleMesh(f"/capture/{'a' * 64}.obj", (2.0, 1.0, 1.0)),
    )
    source_b = snapshot(
        6,
        TriangleMesh(f"/capture/{'b' * 64}.obj", (2.0, 1.0, 1.0)),
    )
    assert source_a.native_mesh_signatures != rescaled_a.native_mesh_signatures
    assert rescaled_a.native_mesh_signatures != source_b.native_mesh_signatures


def test_world_materializer_moves_world_into_robot_origin_and_filters_by_radius() -> None:
    frame = FrameId.world()
    world = CollisionWorld(
        frame_id=frame,
        revision=1,
        objects=(
            *(
                CollisionObject(
                    object_id=object_id,
                    pose=Pose(frame, position, (1.0, 0.0, 0.0, 0.0)),
                    links=(
                        CollisionLink(
                            "root",
                            (CollisionElement(f"{object_id}/collision/0", Cuboid((0.2, 0.2, 0.2))),),
                        ),
                    ),
                )
                for object_id, position in (
                    ("near", (11.0, 1.0, 0.2)),
                    ("far", (20.0, 0.0, 0.2)),
                )
            ),
            CollisionObject(
                "far_mesh",
                Pose(frame, (20.0, 0.0, 0.2), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement("far_mesh/collision/0", TriangleMesh("far.obj", bounding_radius=0.5)),),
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
        moving_object_ids=frozenset(),
    )

    assert native["cuboid"]["near/collision/0"]["pose"][:3] == pytest.approx(
        (1.0, 1.0, 0.2)
    )
    assert "far/collision/0" not in native["cuboid"]
    assert "mesh" not in native


def test_radius_filter_root_selects_nearby_objects_without_rebasing_scene_poses() -> None:
    frame = FrameId.world()
    world = CollisionWorld(
        frame,
        1,
        tuple(
            CollisionObject(
                object_id,
                Pose(frame, (x, 0.0, 0.2), (1.0, 0.0, 0.0, 0.0)),
                (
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
            for object_id, x in (("old-nearby", 1.0), ("new-nearby", 11.0))
        ),
    )
    solver_root = RobotRootState.identity("robot", frame, revision=4)
    mobile_base = RobotRootState(
        "robot",
        Pose(frame, (10.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        revision=9,
    )

    native = CuroboWorldMaterializer(WorldConfig).materialize(
        world,
        solver_root,
        radius_filter_root=mobile_base,
        filter_radius=2.0,
        moving_object_ids=frozenset(),
    )

    assert set(native["cuboid"]) == {"new-nearby/collision/0"}
    assert native["cuboid"]["new-nearby/collision/0"]["pose"][:3] == pytest.approx(
        (11.0, 0.0, 0.2)
    )


def test_world_materializer_applies_robot_root_orientation() -> None:
    frame = FrameId.world()
    world = CollisionWorld(
        frame,
        1,
        (
            CollisionObject(
                "box",
                Pose(frame, (10.0, 1.0, 0.2), (1.0, 0.0, 0.0, 0.0)),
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

    native = CuroboWorldMaterializer(WorldConfig).materialize(
        world,
        root,
        moving_object_ids=frozenset(),
    )

    pose = native["cuboid"]["box/collision/0"]["pose"]
    assert pose[:3] == pytest.approx((1.0, 0.0, 0.2), abs=1e-12)
    assert pose[3:] == pytest.approx(
        (half_sqrt, 0.0, 0.0, -half_sqrt),
        abs=1e-12,
    )


def test_world_materializer_uses_scaled_mesh_bound_at_filter_boundary() -> None:
    frame = FrameId.world()
    world = CollisionWorld(
        frame,
        1,
        tuple(
                CollisionObject(
                    object_id,
                    Pose(frame, (x, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (
                            CollisionElement(
                                f"{object_id}/collision/0",
                                TriangleMesh(
                                    f"{object_id}.obj",
                                    scale=(0.5, 2.0, 1.0),
                                    bounding_radius=1.0,
                                ),
                            ),
                        ),
                    ),
                ),
            )
            for object_id, x in (
                ("scaled_inside", 4.5),
                ("scaled_boundary", 5.0),
                ("scaled_outside", 5.001),
            )
        ),
    )

    native = CuroboWorldMaterializer(WorldConfig).materialize(
        world,
        RobotRootState.identity("robot", frame),
        filter_radius=3.0,
        moving_object_ids=frozenset(),
    )

    assert set(native["mesh"]) == {
        "scaled_inside/collision/0",
        "scaled_boundary/collision/0",
    }


def test_world_materializer_rejects_unbounded_mesh_with_finite_filter() -> None:
    frame = FrameId.world()
    world = CollisionWorld(
        frame,
        1,
        (
            CollisionObject(
                "mesh",
                Pose(frame, (10.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (
                            CollisionElement(
                                "mesh/collision/0",
                                TriangleMesh("mesh.obj"),
                            ),
                        ),
                    ),
                ),
            ),
        ),
    )

    with pytest.raises(
        UnsupportedCapabilityError,
        match="requires a conservative geometry bound",
    ):
        CuroboWorldMaterializer(WorldConfig).materialize(
            world,
            RobotRootState.identity("robot", frame),
            filter_radius=3.0,
            moving_object_ids=frozenset(),
        )


def test_world_materializer_requires_and_excludes_explicit_moving_objects() -> None:
    frame = FrameId.world()
    world = CollisionWorld(
        frame,
        1,
        tuple(
            CollisionObject(
                object_id,
                Pose(frame, (x, 0.0, 0.2), (1.0, 0.0, 0.0, 0.0)),
                (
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
            for object_id, x in (
                ("robot", 0.0),
                ("payload", 0.5),
                ("wall", 1.0),
            )
        ),
    )
    root = RobotRootState.identity("robot", frame)
    materializer = CuroboWorldMaterializer(WorldConfig)

    with pytest.raises(
        UnsupportedCapabilityError,
        match="containing the cuRobo robot requires an explicit moving-object",
    ):
        materializer.materialize(world, root, filter_radius=3.0)

    native = materializer.materialize(
        world,
        root,
        filter_radius=3.0,
        moving_object_ids=frozenset({"robot", "payload"}),
    )

    assert set(native["cuboid"]) == {"wall/collision/0"}


@pytest.mark.parametrize(
    ("shape", "boundary_z"),
    (
        (Cuboid((0.02, 0.02, 0.01)), 0.145),
        (Sphere(0.01), 0.14),
        (Cylinder(0.01, 0.02), 0.14),
        (Capsule(0.005, (0.0, 0.0, -0.01), (0.0, 0.0, 0.0)), 0.145),
    ),
)
def test_floor_filter_excludes_primitive_at_boundary_and_retains_crossing_shape(
    shape: Cuboid | Sphere | Cylinder | Capsule,
    boundary_z: float,
) -> None:
    frame = FrameId.world()
    world = CollisionWorld(
        frame,
        1,
        tuple(
            CollisionObject(
                object_id,
                Pose(
                    frame,
                    (0.0, 0.0, boundary_z + offset),
                    (1.0, 0.0, 0.0, 0.0),
                ),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement(object_id, shape),),
                    ),
                ),
            )
            for object_id, offset in (("boundary", 0.0), ("crossing", 1.0e-6))
        ),
    )

    materialized = CuroboWorldMaterializer(WorldConfig).materialize_with_facts(
        world,
        RobotRootState.identity("robot", frame),
        moving_object_ids=frozenset(),
    )

    assert materialized.obstacle_ids == ("crossing",)
    assert tuple(item.collision_id for item in materialized.geometries) == (
        "crossing",
    )


def test_floor_filter_uses_rotated_robot_root_frame() -> None:
    frame = FrameId.world()
    half_sqrt = math.sqrt(0.5)
    root = RobotRootState(
        "robot",
        Pose(frame, (0.0, 0.0, 0.0), (half_sqrt, 0.0, half_sqrt, 0.0)),
    )
    world = CollisionWorld(
        frame,
        1,
        tuple(
            CollisionObject(
                object_id,
                Pose(frame, (world_x, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (
                            CollisionElement(
                                object_id,
                                Cuboid((0.01, 0.02, 0.02)),
                            ),
                        ),
                    ),
                ),
            )
            for object_id, world_x in (
                ("root-z-boundary", 0.145),
                ("root-z-above", 0.145001),
            )
        ),
    )

    native = CuroboWorldMaterializer(WorldConfig).materialize(
        world,
        root,
        moving_object_ids=frozenset(),
    )

    assert set(native["cuboid"]) == {"root-z-above"}
    assert native["cuboid"]["root-z-above"]["pose"][2] == pytest.approx(
        0.145001,
        abs=1.0e-12,
    )


def test_floor_filter_uses_robot_root_translation_at_boundary() -> None:
    frame = FrameId.world()
    root = RobotRootState(
        "robot",
        Pose(frame, (4.0, -3.0, 1.0), (1.0, 0.0, 0.0, 0.0)),
    )
    world = CollisionWorld(
        frame,
        1,
        tuple(
            CollisionObject(
                object_id,
                Pose(
                    frame,
                    (4.0, -3.0, 1.0 + root_z),
                    (1.0, 0.0, 0.0, 0.0),
                ),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement(object_id, Cuboid((0.01, 0.01, 0.01))),),
                    ),
                ),
            )
            for object_id, root_z in (
                ("translated-boundary", 0.145),
                ("translated-above", 0.145001),
            )
        ),
    )

    native = CuroboWorldMaterializer(WorldConfig).materialize(
        world,
        root,
        moving_object_ids=frozenset(),
    )

    assert set(native["cuboid"]) == {"translated-above"}


def test_floor_filter_uses_native_root_but_keeps_solver_relative_scene_poses() -> None:
    frame = FrameId.world()
    solver_root = RobotRootState(
        "robot",
        Pose(frame, (0.0, 0.0, -0.040822), (1.0, 0.0, 0.0, 0.0)),
        revision=7,
    )
    native_root = RobotRootState.identity("robot", frame, revision=7)
    world = CollisionWorld(
        frame,
        7,
        (
            CollisionObject(
                "floor",
                Pose(frame, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement("floor", Cuboid((0.01, 0.01, 0.01))),),
                    ),
                ),
            ),
            CollisionObject(
                "low-platform",
                Pose(
                    frame,
                    (0.0, 0.0, 0.066),
                    (1.0, 0.0, 0.0, 0.0),
                ),
                (
                    CollisionLink(
                        "root",
                        (
                            CollisionElement(
                                "low-platform",
                                Cuboid((1.0, 1.0, 0.132)),
                            ),
                        ),
                    ),
                ),
            ),
            CollisionObject(
                "crossing-cutoff",
                Pose(
                    frame,
                    (0.0, 0.0, 0.149501),
                    (1.0, 0.0, 0.0, 0.0),
                ),
                (
                    CollisionLink(
                        "root",
                        (
                            CollisionElement(
                                "crossing-cutoff",
                                Cuboid((0.001, 0.001, 0.001)),
                            ),
                        ),
                    ),
                ),
            ),
        ),
    )

    materialized = CuroboWorldMaterializer(WorldConfig).materialize_with_facts(
        world,
        solver_root,
        floor_filter_root=native_root,
        moving_object_ids=frozenset(),
    )

    assert materialized.obstacle_ids == ("crossing-cutoff",)
    assert materialized.native_world["cuboid"]["crossing-cutoff"]["pose"][2] == pytest.approx(0.190323)
    assert materialized.geometries[0].robot_root_from_geometry.position[2] == pytest.approx(0.190323)

    solver_root_filtered = CuroboWorldMaterializer(WorldConfig).materialize(
        world,
        solver_root,
        moving_object_ids=frozenset(),
    )
    assert set(solver_root_filtered["cuboid"]) == {
        "crossing-cutoff",
        "low-platform",
    }


@pytest.mark.parametrize(
    "shape",
    (
        Cylinder(0.005, 0.2),
        Capsule(0.005, (0.0, 0.0, -0.1), (0.0, 0.0, 0.1)),
    ),
)
def test_floor_filter_rotates_cylinder_and_capsule_support(
    shape: Cylinder | Capsule,
) -> None:
    frame = FrameId.world()
    half_sqrt = math.sqrt(0.5)
    world = CollisionWorld(
        frame,
        1,
        tuple(
            CollisionObject(
                object_id,
                Pose(
                    frame,
                    (0.0, 0.0, z),
                    (half_sqrt, 0.0, half_sqrt, 0.0),
                ),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement(object_id, shape),),
                    ),
                ),
            )
            for object_id, z in (("rotated-boundary", 0.145), ("rotated-above", 0.145001))
        ),
    )

    materialized = CuroboWorldMaterializer(WorldConfig).materialize_with_facts(
        world,
        RobotRootState.identity("robot", frame),
        moving_object_ids=frozenset(),
    )

    assert materialized.obstacle_ids == ("rotated-above",)


def test_floor_filter_uses_content_addressed_mesh_vertices_not_center_or_radius(
    tmp_path,
) -> None:
    mesh_path = tmp_path / f"{'a' * 64}.obj"
    mesh_path.write_text(
        "\n".join(
            (
                "v -1 0 -0.02",
                "v 1 0 -0.02",
                "v 0 1 0.01",
                "f 1 2 3",
            )
        ),
        encoding="ascii",
    )
    frame = FrameId.world()
    shape = TriangleMesh(str(mesh_path), bounding_radius=100.0)
    world = CollisionWorld(
        frame,
        1,
        tuple(
            CollisionObject(
                object_id,
                Pose(frame, (0.0, 0.0, pose_z), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement(object_id, shape),),
                    ),
                ),
            )
            for object_id, pose_z in (
                ("mesh-boundary", 0.14),
                ("mesh-crossing", 0.140001),
                ("mesh-max-z-0.132", 0.122),
            )
        ),
    )

    materialized = CuroboWorldMaterializer(WorldConfig).materialize_with_facts(
        world,
        RobotRootState.identity("robot", frame),
        moving_object_ids=frozenset(),
    )

    assert materialized.obstacle_ids == ("mesh-crossing",)
    assert tuple(item.collision_id for item in materialized.geometries) == ("mesh-crossing",)
    assert set(materialized.native_world["mesh"]) == {"mesh-crossing"}


def test_floor_filter_falls_back_to_scaled_mesh_bound_and_preserves_unknown_mesh() -> None:
    frame = FrameId.world()
    bounded = TriangleMesh(
        "non-content-addressed.obj",
        scale=(2.0, 1.0, 1.0),
        bounding_radius=0.01,
    )
    world = CollisionWorld(
        frame,
        1,
        (
            CollisionObject(
                "bound-boundary",
                Pose(frame, (0.0, 0.0, 0.13), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement("bound-boundary", bounded),),
                    ),
                ),
            ),
            CollisionObject(
                "bound-above",
                Pose(frame, (0.0, 0.0, 0.130001), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement("bound-above", bounded),),
                    ),
                ),
            ),
            CollisionObject(
                "unknown-bound",
                Pose(frame, (0.0, 0.0, -100.0), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (
                            CollisionElement(
                                "unknown-bound",
                                TriangleMesh("unknown.obj"),
                            ),
                        ),
                    ),
                ),
            ),
        ),
    )

    native = CuroboWorldMaterializer(WorldConfig).materialize(
        world,
        RobotRootState.identity("robot", frame),
        moving_object_ids=frozenset(),
    )

    assert set(native["mesh"]) == {"bound-above", "unknown-bound"}


def test_floor_filter_composes_after_moving_policy_and_radius_filters() -> None:
    frame = FrameId.world()

    def obstacle(object_id: str, collision_id: str, position) -> CollisionObject:
        return CollisionObject(
            object_id,
            Pose(frame, position, (1.0, 0.0, 0.0, 0.0)),
            (
                CollisionLink(
                    "root",
                    (
                        CollisionElement(
                            collision_id,
                            Cuboid((0.01, 0.01, 0.01)),
                        ),
                    ),
                ),
            ),
        )

    world = CollisionWorld(
        frame,
        1,
        (
            obstacle("floor", "floor/collision", (0.0, 0.0, 0.0)),
            obstacle("disabled", "disabled/collision", (0.1, 0.0, 0.1)),
            obstacle("payload", "payload/collision", (0.2, 0.0, 0.1)),
            obstacle("far", "far/collision", (10.0, 0.0, 0.1)),
            obstacle("keep", "keep/collision", (0.3, 0.0, 0.2)),
        ),
    )

    materialized = CuroboWorldMaterializer(WorldConfig).materialize_with_facts(
        world,
        RobotRootState.identity("robot", frame),
        CollisionPolicy(frozenset({"disabled/collision"})),
        filter_radius=1.0,
        moving_object_ids=frozenset({"payload"}),
    )

    assert materialized.obstacle_ids == ("keep/collision",)
    assert tuple(item.collision_id for item in materialized.geometries) == (
        "keep/collision",
    )
    assert materialized.collision_cache_requirements == {"cuboid": 1, "mesh": 0}
    expected_environment_ids = {
        "disabled/collision",
        "far/collision",
        "floor/collision",
        "keep/collision",
    }
    assert expected_environment_ids - set(materialized.obstacle_ids) == {
        "disabled/collision",
        "far/collision",
        "floor/collision",
    }
