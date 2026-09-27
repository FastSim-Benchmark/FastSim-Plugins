"""Conservative scene admission around every measured robot collision body."""

from __future__ import annotations

import math
from typing import Any


class RobotObstacleWindow:
    """Broad-phase filter in the shared robot/obstacle coordinate system.

    Each complete robot AABB is expanded by ``margin``. Intersection with any
    complete obstacle AABB admits that original obstacle, regardless of its
    origin or contact permissions. Halfspaces use their occupied side directly.
    Local shape bounds are cached; current body and obstacle poses are not.
    This instantaneous filter does not certify a future path or replace meshes.
    """

    def __init__(self) -> None:
        self._bounds: dict[int, tuple[Any, Any, Any]] = {}

    def _world_bounds(self, shape: Any, pose: Any) -> tuple[Any, Any]:
        import coal
        import numpy as np
        from fastsim_wholebody_qp.model import valid_pose

        if not valid_pose(pose):
            raise ValueError("robot obstacle window requires finite rigid geometry poses")
        if isinstance(shape, coal.Halfspace):
            raise ValueError("robot collision geometry must have finite bounds")
        key = id(shape)
        saved = self._bounds.get(key)
        if saved is None:
            shape.computeLocalAABB()
            lower = np.asarray(shape.aabb_local.min_, dtype=float).copy()
            upper = np.asarray(shape.aabb_local.max_, dtype=float).copy()
            if (lower.shape != (3,) or upper.shape != (3,)
                    or not np.all(np.isfinite(lower)) or not np.all(np.isfinite(upper))
                    or np.any(lower > upper)):
                raise ValueError("robot obstacle window requires finite ordered shape bounds")
            saved = (shape, lower, upper)
            self._bounds[key] = saved
        _, lower, upper = saved
        # Transform the entire local box, retaining offsets of non-centered
        # meshes. abs(R) maps its support extents without assuming world axes.
        with np.errstate(over="ignore", invalid="ignore"):
            center = pose.act(lower * .5 + upper * .5)
            extent = np.abs(pose.rotation) @ (upper * .5 - lower * .5)
            low, high = center - extent, center + extent
        if not np.all(np.isfinite(low)) or not np.all(np.isfinite(high)):
            raise ValueError("robot obstacle window requires finite transformed bounds")
        return low, high

    @staticmethod
    def _halfspace_intersects(shape: Any, pose: Any, bodies: Any) -> bool:
        import numpy as np

        normal = np.asarray(shape.n, dtype=float)
        norm = float(np.linalg.norm(normal))
        if (normal.shape != (3,) or not np.all(np.isfinite(normal)) or not math.isfinite(shape.d)
                or not math.isfinite(norm) or norm <= 0):
            raise ValueError("robot obstacle window requires a finite nonzero halfspace normal and offset")
        normal = pose.rotation @ (normal / norm)
        offset = float(shape.d / norm + normal @ pose.translation)
        if not math.isfinite(offset):
            raise ValueError("robot obstacle window requires a finite transformed halfspace")
        lower, upper = bodies
        with np.errstate(over="ignore", invalid="ignore"):
            minimum = np.where(normal >= 0., lower, upper) @ normal
        if not np.all(np.isfinite(minimum)):
            raise ValueError("robot obstacle window requires finite halfspace support distances")
        tolerance = 32 * np.finfo(float).eps * max(1., float(np.max(np.abs(minimum))), abs(offset))
        return bool(np.any(minimum <= offset + tolerance))

    def select(self, robot: Any, obstacles: Any, margin: float) -> tuple[Any, ...]:
        """Keep every obstacle that may touch an expanded current robot box."""
        import coal
        import numpy as np

        if (isinstance(margin, bool) or not isinstance(margin, (int, float))
                or not math.isfinite(margin) or margin < 0):
            raise ValueError("robot obstacle window margin must be finite and nonnegative")
        obstacles = tuple(obstacles)
        if not obstacles:
            self.close()
            return ()
        bodies, live = [], set()
        for geometry in robot.geometry.geometryObjects:
            pose = robot.data.oMi[geometry.parentJoint] * geometry.placement
            lower, upper = self._world_bounds(geometry.geometry, pose)
            with np.errstate(over="ignore", invalid="ignore"):
                lower, upper = lower - margin, upper + margin
            if not np.all(np.isfinite(lower)) or not np.all(np.isfinite(upper)):
                raise ValueError("robot obstacle window expansion must have finite bounds")
            bodies.append((lower, upper))
            live.add(id(geometry.geometry))
        if not bodies:
            raise ValueError("robot obstacle window requires robot collision geometry")
        body_lower, body_upper = (np.asarray(values) for values in zip(*bodies, strict=True))
        body_scale = max(1., float(np.max(np.abs(body_lower))), float(np.max(np.abs(body_upper))))
        selected = []
        for obstacle in obstacles:
            obstacle.validate()
            if isinstance(obstacle.shape, coal.Halfspace):
                admitted = self._halfspace_intersects(obstacle.shape, obstacle.pose, (body_lower, body_upper))
            else:
                lower, upper = self._world_bounds(obstacle.shape, obstacle.pose)
                live.add(id(obstacle.shape))
                scale = max(body_scale, float(np.max(np.abs(lower))), float(np.max(np.abs(upper))))
                tolerance = 32 * np.finfo(float).eps * scale
                admitted = bool(np.any(np.all(body_lower <= upper + tolerance, axis=1)
                                       & np.all(body_upper >= lower - tolerance, axis=1)))
            if admitted:
                selected.append(obstacle)
        self._bounds = {key: value for key, value in self._bounds.items() if key in live}
        return tuple(selected)

    def close(self) -> None:
        self._bounds.clear()
