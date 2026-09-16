"""Mission-side one-metre obstacle admission around a measured physical base."""

from __future__ import annotations

from typing import Any


class BaseObstacleWindow:
    """Conservative closed-ball admission, matching the cuRobo radius policy.

    Shapes and the measured base center must use the same coordinate system.
    Local shape bounds are cached; poses and base position are reevaluated each
    step. Halfspaces use signed point-to-halfspace distance. Bounds do not replace collision mesh.
    """

    def __init__(self) -> None:
        self._bounds: dict[int, tuple[Any, float]] = {}

    def select(self, obstacles: tuple[Any, ...], center: Any) -> tuple[Any, ...]:
        import coal
        import numpy as np

        if not obstacles:
            self._bounds.clear()
            return ()
        center = np.asarray(center, dtype=float)
        if center.shape != (3,) or not np.all(np.isfinite(center)):
            raise ValueError("one-metre obstacle filter requires a measured physical base center")
        live: dict[int, tuple[Any, float]] = {}
        selected = []
        for obstacle in obstacles:
            obstacle.validate()
            if isinstance(obstacle.shape, coal.Halfspace):
                local = obstacle.pose.actInv(center)
                gap = float(obstacle.shape.n @ local - obstacle.shape.d) / float(np.linalg.norm(obstacle.shape.n))
                if gap <= 1.0 + 1e-9:
                    selected.append(obstacle)
                continue
            key = id(obstacle.shape)
            bound = live.get(key, self._bounds.get(key))
            if bound is None:
                if isinstance(obstacle.shape, coal.Sphere):
                    radius = float(obstacle.shape.radius)
                else:
                    obstacle.shape.computeLocalAABB()
                    box = obstacle.shape.aabb_local
                    extent = np.maximum(np.abs(box.min_), np.abs(box.max_))
                    # An origin-centered sphere remains conservative under rotation.
                    radius = float(np.linalg.norm(extent)) if np.max(extent) < 1e100 else float("inf")
                bound = (obstacle.shape, radius)
            live[key] = bound
            gap = float(np.linalg.norm(obstacle.pose.translation - center)) - bound[1]
            if gap <= 1.0 + 1e-9:
                selected.append(obstacle)
        self._bounds = live
        return tuple(selected)

    def close(self) -> None:
        self._bounds.clear()
