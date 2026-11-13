"""Unilateral panel contact: sliding is allowed; pulling and penetration are not."""

from __future__ import annotations

from typing import Any


class PanelPushContact:
    def __init__(self, robot: Any, contact: Any, tolerance: float) -> None:
        self.robot, self.contact, self.tolerance = robot, contact, tolerance
        self.side: Any = None
        self.diagnostics: dict[str, Any] = {}

    def observe(
        self, obstacles: Any, hinge: Any, axis: Any, direction: float, *, require_contact: bool = True,
    ) -> tuple[Any, Any]:
        import coal
        import numpy as np
        from fastsim_wholebody_qp.model import transform

        targets = [item for item in obstacles if item.name == self.contact.geometry]
        if len(targets) != 1:
            raise ValueError("panel push requires exactly one admitted contact geometry")
        panel = targets[0]
        candidates = []
        for geometry in self.robot.geometry.geometryObjects:
            frame = self.robot.model.frames[geometry.parentFrame].name
            if frame not in self.contact.robot_frames:
                continue
            pose = self.robot.data.oMi[geometry.parentJoint] * geometry.placement
            request, result = coal.DistanceRequest(), coal.DistanceResult()
            request.enable_signed_distance = True
            gap = float(coal.distance(geometry.geometry, transform(pose), panel.shape,
                                      transform(panel.pose), request, result))
            normal = np.asarray(result.normal, dtype=float)
            length = float(np.linalg.norm(normal))
            if not np.isfinite(gap) or not np.isfinite(length) or length == 0:
                continue
            if gap < -self.tolerance:
                raise RuntimeError("panel push contact exceeds penetration tolerance")
            normal = normal / length  # From the finger into the panel.
            point = np.asarray(result.getNearestPoint1()).copy()
            surface = np.asarray(result.getNearestPoint2()).copy()
            lever = direction * float(np.cross(surface - hinge.translation, normal) @ axis)
            side = panel.pose.rotation.T @ normal
            if lever <= self.tolerance or (self.side is not None and side @ self.side <= 0):
                continue
            candidates.append((gap, frame, point, surface, side))
        if not candidates:
            raise RuntimeError("panel push has no contact with a lever in the requested direction")
        gap, frame, point, surface, side = min(candidates, key=lambda item: abs(item[0]))
        if require_contact and gap > self.tolerance:
            raise RuntimeError(f"panel push lost contact: {gap:.6f} m")
        if self.side is None:
            self.side = side.copy()
        self.diagnostics = {"frame": frame, "gap_m": gap, "surface_model_m": surface.tolist()}
        return point, surface
