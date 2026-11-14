"""A frozen measured end pose for unilateral contact exit, within the same QP."""

from typing import Any


class PushRetreat:
    def __init__(self, world_pose: Any, inward_world_normal: Any, distance: float) -> None:
        import numpy as np

        normal = np.asarray(inward_world_normal, dtype=float)
        if normal.shape != (3,) or not np.isfinite(normal).all() or not np.isclose(np.linalg.norm(normal), 1):
            raise ValueError("push retreat requires a finite unit panel normal")
        self.world_goal = world_pose.copy()
        self.world_goal.translation -= distance * normal
        self.position_error = float("inf")
        self.rotation_error = float("inf")

    def reached(self, world_pose: Any, *, position_tolerance: float, rotation_tolerance: float) -> bool:
        import numpy as np
        import pinocchio as pin

        self.position_error = float(np.linalg.norm(world_pose.translation - self.world_goal.translation))
        self.rotation_error = float(np.linalg.norm(pin.log3(self.world_goal.rotation.T @ world_pose.rotation)))
        return self.position_error <= position_tolerance and self.rotation_error <= rotation_tolerance
