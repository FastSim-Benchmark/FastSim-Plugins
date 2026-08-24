from __future__ import annotations

import math
from typing import Any

from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    CollisionPolicy,
    CollisionWorld,
    flatten_collision_world,
)
from fastsim_plugin_mission.task.unisolver.core.errors import FrameMismatchError, UnsupportedCapabilityError
from fastsim_plugin_mission.task.unisolver.core.geometry import Capsule, Cuboid, Cylinder, Sphere, TriangleMesh
from fastsim_plugin_mission.task.unisolver.core.models import Pose, RobotRootState, Transform


def _pose_values(transform: Transform) -> list[float]:
    return [*transform.position, *transform.quaternion]


def _robot_relative_pose(pose: Pose, robot_root: RobotRootState) -> Transform:
    return pose.relative_to(robot_root.pose)


def _bounding_radius(shape: Any) -> float | None:
    """Return a conservative local bounding radius when it is known."""

    if isinstance(shape, Cuboid):
        return math.sqrt(sum((value * 0.5) ** 2 for value in shape.size))
    if isinstance(shape, Sphere):
        return shape.radius
    if isinstance(shape, Cylinder):
        return math.hypot(shape.radius, shape.height * 0.5)
    if isinstance(shape, Capsule):
        endpoint_radius = max(
            math.sqrt(sum(value * value for value in endpoint))
            for endpoint in (shape.base, shape.tip)
        )
        return endpoint_radius + shape.radius
    if isinstance(shape, TriangleMesh):
        return shape.bounding_radius
    return None


def _inside_filter(pose: Transform, shape: Any, radius: float | None) -> bool:
    if radius is None:
        return True
    bounds = _bounding_radius(shape)
    if bounds is None:
        return True
    centre_distance = math.sqrt(sum(value * value for value in pose.position))
    return centre_distance - bounds <= radius


class CuroboWorldMaterializer:
    """Create a robot-origin cuRobo world from UniSolver collision data."""

    def __init__(self, world_config_cls: Any) -> None:
        self._world_config_cls = world_config_cls

    def materialize(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy | None = None,
        *,
        filter_radius: float | None = None,
    ) -> Any:
        policy = CollisionPolicy() if policy is None else policy
        buckets: dict[str, dict[str, dict[str, Any]]] = {}
        if world is None:
            return self._world_config_cls.from_dict({})
        if robot_root.frame_id != world.frame_id:
            raise FrameMismatchError(
                "robot root and collision world must use the same frame"
            )
        for collision in flatten_collision_world(world):
            if collision.collision_id in policy.disabled_collision_ids:
                continue
            pose = _robot_relative_pose(collision.pose, robot_root)
            shape = collision.geometry
            if not _inside_filter(pose, shape, filter_radius):
                continue
            spec: dict[str, Any] = {"pose": _pose_values(pose)}
            if isinstance(shape, Cuboid):
                kind = "cuboid"
                spec["dims"] = list(shape.size)
            elif isinstance(shape, Sphere):
                kind = "sphere"
                spec["radius"] = shape.radius
            elif isinstance(shape, Cylinder):
                kind = "cylinder"
                spec.update(radius=shape.radius, height=shape.height)
            elif isinstance(shape, Capsule):
                kind = "capsule"
                spec.update(
                    radius=shape.radius,
                    base=list(shape.base),
                    tip=list(shape.tip),
                )
            elif isinstance(shape, TriangleMesh):
                kind = "mesh"
                spec.update(file_path=str(shape.file_path), scale=list(shape.scale))
            else:
                raise UnsupportedCapabilityError(
                    f"cuRobo does not support geometry {type(shape).__name__}"
                )
            buckets.setdefault(kind, {})[collision.collision_id] = spec
        return self._world_config_cls.from_dict(buckets)


__all__ = ["CuroboWorldMaterializer"]
