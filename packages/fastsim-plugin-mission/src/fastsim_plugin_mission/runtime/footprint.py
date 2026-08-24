"""Conservative robot-and-payload projection for navigation planning."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import StrEnum

from fastsim_plugin_mission.runtime.geometry import GeometryPlanningSnapshot
from fastsim_plugin_mission.task.result import Err, Ok, Result
from fastsim_plugin_mission.task.unisolver.core import (
    Capsule,
    Cuboid,
    Cylinder,
    Sphere,
    Transform,
    TriangleMesh,
    flatten_collision_world,
)
from fastsim_plugin_mission.task.unisolver.core.geometry import CollisionShape
from fastsim_plugin_mission.task.unisolver.core.math import rotate_vector
from fastsim_plugin_mission.task.unisolver.navigation import MultiPolygonFootprint

_ROUND_SHAPE_SIDES = 16


class FootprintProjectionErrorCode(StrEnum):
    ROBOT_MISSING = "robot_missing"
    ATTACHMENT_MISSING = "attachment_missing"
    GEOMETRY_MISSING = "geometry_missing"
    MESH_BOUND_MISSING = "mesh_bound_missing"
    DEGENERATE_PROJECTION = "degenerate_projection"


@dataclass(frozen=True, slots=True)
class FootprintProjectionError:
    code: FootprintProjectionErrorCode
    message: str
    entity_id: str | None = None
    collision_id: str | None = None


def _error(
    code: FootprintProjectionErrorCode,
    message: str,
    *,
    entity_id: str | None = None,
    collision_id: str | None = None,
) -> Err[FootprintProjectionError]:
    return Err(FootprintProjectionError(code, message, entity_id, collision_id))


def _transform_point(
    transform: Transform,
    point: tuple[float, float, float],
) -> tuple[float, float]:
    rotated = rotate_vector(transform.quaternion, point)
    return (
        transform.position[0] + rotated[0],
        transform.position[1] + rotated[1],
    )


def _circle_points(
    center: tuple[float, float],
    radius: float,
) -> tuple[tuple[float, float], ...]:
    conservative_radius = radius / math.cos(math.pi / _ROUND_SHAPE_SIDES)
    return tuple(
        (
            center[0] + conservative_radius * math.cos(angle),
            center[1] + conservative_radius * math.sin(angle),
        )
        for angle in (
            (2.0 * math.pi * index) / _ROUND_SHAPE_SIDES
            for index in range(_ROUND_SHAPE_SIDES)
        )
    )


def _cross(
    origin: tuple[float, float],
    first: tuple[float, float],
    second: tuple[float, float],
) -> float:
    return (
        (first[0] - origin[0]) * (second[1] - origin[1])
        - (first[1] - origin[1]) * (second[0] - origin[0])
    )


def _convex_hull(
    points: tuple[tuple[float, float], ...],
) -> tuple[tuple[float, float], ...]:
    ordered = tuple(sorted(set(points)))
    if len(ordered) < 3:
        return ()
    lower: list[tuple[float, float]] = []
    for point in ordered:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], point) <= 0.0:
            lower.pop()
        lower.append(point)
    upper: list[tuple[float, float]] = []
    for point in reversed(ordered):
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], point) <= 0.0:
            upper.pop()
        upper.append(point)
    return tuple(lower[:-1] + upper[:-1])


def _cuboid_points(
    cuboid: Cuboid,
    transform: Transform,
) -> tuple[tuple[float, float], ...]:
    half_x, half_y, half_z = (value * 0.5 for value in cuboid.size)
    return tuple(
        _transform_point(transform, (x, y, z))
        for x in (-half_x, half_x)
        for y in (-half_y, half_y)
        for z in (-half_z, half_z)
    )


def _cylinder_points(
    cylinder: Cylinder,
    transform: Transform,
) -> tuple[tuple[float, float], ...]:
    conservative_radius = cylinder.radius / math.cos(
        math.pi / _ROUND_SHAPE_SIDES
    )
    half_height = cylinder.height * 0.5
    return tuple(
        _transform_point(
            transform,
            (
                conservative_radius * math.cos(angle),
                conservative_radius * math.sin(angle),
                z,
            ),
        )
        for z in (-half_height, half_height)
        for angle in (
            (2.0 * math.pi * index) / _ROUND_SHAPE_SIDES
            for index in range(_ROUND_SHAPE_SIDES)
        )
    )


def _capsule_points(
    capsule: Capsule,
    transform: Transform,
) -> tuple[tuple[float, float], ...]:
    base = _transform_point(transform, capsule.base)
    tip = _transform_point(transform, capsule.tip)
    return _circle_points(base, capsule.radius) + _circle_points(
        tip,
        capsule.radius,
    )


def _shape_points(
    shape: CollisionShape,
    transform: Transform,
) -> Result[tuple[tuple[float, float], ...], FootprintProjectionError]:
    if isinstance(shape, Cuboid):
        return Ok(_cuboid_points(shape, transform))
    if isinstance(shape, Sphere):
        return Ok(
            _circle_points(
                (transform.position[0], transform.position[1]),
                shape.radius,
            )
        )
    if isinstance(shape, Cylinder):
        return Ok(_cylinder_points(shape, transform))
    if isinstance(shape, Capsule):
        return Ok(_capsule_points(shape, transform))
    if isinstance(shape, TriangleMesh):
        if shape.bounding_radius <= 0.0:
            return _error(
                FootprintProjectionErrorCode.MESH_BOUND_MISSING,
                "triangle mesh requires a conservative bounding_radius for navigation",
            )
        return Ok(
            _circle_points(
                (transform.position[0], transform.position[1]),
                shape.bounding_radius * max(shape.scale),
            )
        )
    return _error(
        FootprintProjectionErrorCode.GEOMETRY_MISSING,
        "collision shape cannot be projected into a navigation footprint",
    )


def project_navigation_footprint(
    snapshot: GeometryPlanningSnapshot,
) -> Result[GeometryPlanningSnapshot, FootprintProjectionError]:
    """Attach a conservative robot-local footprint to an exact-revision snapshot."""

    objects = {item.object_id: item for item in snapshot.world.objects}
    robot = objects.get(snapshot.robot_entity_id)
    if robot is None:
        return _error(
            FootprintProjectionErrorCode.ROBOT_MISSING,
            "Geometry snapshot has no collision object for the planning robot",
            entity_id=snapshot.robot_entity_id,
        )
    selected_ids = {snapshot.robot_entity_id}
    for attachment in snapshot.attachments:
        if attachment.object_entity_id not in objects:
            return _error(
                FootprintProjectionErrorCode.ATTACHMENT_MISSING,
                "attached object is missing from the Geometry snapshot",
                entity_id=attachment.object_entity_id,
            )
        selected_ids.add(attachment.object_entity_id)
    flattened = tuple(
        collision
        for collision in flatten_collision_world(snapshot.world)
        if collision.object_id in selected_ids
    )
    if not flattened:
        return _error(
            FootprintProjectionErrorCode.GEOMETRY_MISSING,
            "planning robot and attached objects contain no collision geometry",
            entity_id=snapshot.robot_entity_id,
        )
    polygons: list[tuple[tuple[float, float], ...]] = []
    for collision in flattened:
        robot_from_collision = collision.pose.relative_to(robot.pose)
        points_result = _shape_points(collision.geometry, robot_from_collision)
        match points_result:
            case Err(error):
                return Err(
                    FootprintProjectionError(
                        error.code,
                        error.message,
                        collision.object_id,
                        collision.collision_id,
                    )
                )
            case Ok(points):
                pass
        polygon = _convex_hull(points)
        if len(polygon) < 3:
            return _error(
                FootprintProjectionErrorCode.DEGENERATE_PROJECTION,
                "collision geometry has a degenerate planar projection",
                entity_id=collision.object_id,
                collision_id=collision.collision_id,
            )
        polygons.append(polygon)
    return Ok(
        GeometryPlanningSnapshot(
            observation_id=snapshot.observation_id,
            generation=snapshot.generation,
            source_revision=snapshot.source_revision,
            sequence=snapshot.sequence,
            world=snapshot.world,
            model_tokens=snapshot.model_tokens,
            robot_entity_id=snapshot.robot_entity_id,
            attachments=snapshot.attachments,
            navigation_footprint=MultiPolygonFootprint(
                polygons=tuple(polygons),
                revision=snapshot.sequence,
            ),
        )
    )


__all__ = [
    "FootprintProjectionError",
    "FootprintProjectionErrorCode",
    "project_navigation_footprint",
]
