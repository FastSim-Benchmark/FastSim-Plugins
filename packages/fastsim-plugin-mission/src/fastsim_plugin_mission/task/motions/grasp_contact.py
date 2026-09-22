"""Measured opposing contact witnesses for a compliant established grasp."""

from __future__ import annotations

from itertools import combinations
from typing import Any


class GraspContactWitness:
    """Keep initial opposing collider identities; never recapture a slipped TCP."""

    def __init__(self, robot: Any, contact: Any, tolerance: float) -> None:
        self.robot, self.contact, self.tolerance = robot, contact, tolerance
        self.pairs: tuple[tuple[int, int], ...] | None = None

    def observe(self, obstacles: tuple[Any, ...]) -> dict[str, Any]:
        import coal
        import numpy as np
        from fastsim_wholebody_qp.model import transform

        targets = [obstacle for obstacle in obstacles if obstacle.name == self.contact.geometry]
        values = {}
        if len(targets) == 1:
            target = targets[0]
            for index, geometry in enumerate(self.robot.geometry.geometryObjects):
                frame = self.robot.model.frames[geometry.parentFrame].name
                if frame not in self.contact.robot_frames:
                    continue
                pose = self.robot.data.oMi[geometry.parentJoint] * geometry.placement
                request, result = coal.DistanceRequest(), coal.DistanceResult()
                request.enable_signed_distance = True
                gap = float(coal.distance(geometry.geometry, transform(pose), target.shape,
                                          transform(target.pose), request, result))
                normal = np.asarray(result.normal, dtype=float)
                length = float(np.linalg.norm(normal))
                if np.isfinite(gap) and np.isfinite(length) and length > 0:
                    geometry.geometry.computeLocalAABB()
                    box = geometry.geometry.aabb_local
                    center = pose.act((box.min_ + box.max_) / 2)
                    values[index] = (frame, gap, normal / length, result.getNearestPoint2().copy(), center)
        near = {index for index, value in values.items() if abs(value[1]) <= self.tolerance}
        opposing = tuple((a, b) for a, b in combinations(sorted(near), 2)
                         if values[a][0] != values[b][0] and values[a][2] @ values[b][2] < 0)
        if self.pairs is None:
            self.pairs = opposing
        # Mesh penetration normals can jump at triangle seams while the same
        # two surface witnesses stay in contact. Keep the initial collider pair.
        # Its surface witnesses must remain separated across the two fingers,
        # using their current geometric centers so rolling is not a frozen weld.
        # This is contact continuity, not a claim of frictional force closure.
        retained = any(
            a in near and b in near
            and float((values[b][3] - values[a][3]) @ (values[b][4] - values[a][4]))
            > 2 * self.tolerance * float(np.linalg.norm(values[b][4] - values[a][4]))
            for a, b in self.pairs
        )
        return {
            "established": bool(self.pairs),
            "retained": retained,
            "gaps_m": {value[0]: value[1] for value in values.values()},
        }
