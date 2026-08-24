from __future__ import annotations

from dataclasses import dataclass

from fastsim_plugin_mission.task.unisolver.core.attachments import RobotAttachmentState
from fastsim_plugin_mission.task.unisolver.core.collision_world import CollisionWorld
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.core.models import RobotRootState


@dataclass(frozen=True, slots=True)
class ArmPlanningContext:
    """One complete Task-pushed arm planning context at a monotonic revision."""

    revision: int
    collision_world: CollisionWorld
    robot_root: RobotRootState
    attachments: RobotAttachmentState

    def __post_init__(self) -> None:
        revision = int(self.revision)
        if revision < 0:
            raise ValueError("arm planning context revision must be non-negative")
        if not isinstance(self.collision_world, CollisionWorld):
            raise TypeError("collision_world must be a CollisionWorld")
        if not isinstance(self.robot_root, RobotRootState):
            raise TypeError("robot_root must be a RobotRootState")
        if not isinstance(self.attachments, RobotAttachmentState):
            raise TypeError("attachments must be a RobotAttachmentState")
        if self.collision_world.frame_id != self.robot_root.frame_id:
            raise ValueError("collision world and robot root must share one frame")
        if self.robot_root.robot_id != self.attachments.robot_id:
            raise ValueError("robot root and attachments must belong to one robot")
        known_objects = {item.object_id for item in self.collision_world.objects}
        unknown = tuple(
            item.object_id
            for item in self.attachments.attachments
            if item.object_id not in known_objects
        )
        if unknown:
            raise ValueError(
                f"attachments reference unknown collision objects: {list(unknown)}"
            )
        object.__setattr__(self, "revision", revision)

    @property
    def robot_id(self) -> str:
        return self.robot_root.robot_id

    @property
    def frame_id(self) -> FrameId:
        return self.collision_world.frame_id


__all__ = ["ArmPlanningContext"]
