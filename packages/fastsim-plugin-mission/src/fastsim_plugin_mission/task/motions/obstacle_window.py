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

    def _contains(self, shape: Any, pose: Any, center: Any) -> bool:
        """Test already-validated geometry using the same conservative window."""
        import coal
        import numpy as np

        if isinstance(shape, coal.Halfspace):
            local = pose.actInv(center)
            gap = float(shape.n @ local - shape.d) / float(np.linalg.norm(shape.n))
            return gap <= 1.0 + 1e-9
        key = id(shape)
        bound = self._bounds.get(key)
        if bound is None:
            if isinstance(shape, coal.Sphere):
                radius = float(shape.radius)
            else:
                shape.computeLocalAABB()
                box = shape.aabb_local
                extent = np.maximum(np.abs(box.min_), np.abs(box.max_))
                radius = float(np.linalg.norm(extent)) if np.max(extent) < 1e100 else float("inf")
            bound = (shape, radius)
            self._bounds[key] = bound
        gap = float(np.linalg.norm(pose.translation - center)) - bound[1]
        return gap <= 1.0 + 1e-9

    def select(self, obstacles: tuple[Any, ...], center: Any) -> tuple[Any, ...]:
        import numpy as np

        if not obstacles:
            self._bounds.clear()
            return ()
        center = np.asarray(center, dtype=float)
        if center.shape != (3,) or not np.all(np.isfinite(center)):
            raise ValueError("one-metre obstacle filter requires a measured physical base center")
        live = set()
        selected = []
        for obstacle in obstacles:
            obstacle.validate()
            live.add(id(obstacle.shape))
            if self._contains(obstacle.shape, obstacle.pose, center):
                selected.append(obstacle)
        self._bounds = {key: value for key, value in self._bounds.items() if key in live}
        return tuple(selected)

    def close(self) -> None:
        self._bounds.clear()
