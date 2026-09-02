from __future__ import annotations

from dataclasses import dataclass

from fastsim_plugin_mission.task.unisolver.core.attachments import RobotAttachmentState
from fastsim_plugin_mission.task.unisolver.core.collision_world import CollisionWorld
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.core.models import RobotRootState


@dataclass(frozen=True, slots=True)
class ArmPlanningContext:
    """One complete Task-pushed arm planning context at a monotonic revision.

    ``robot_root`` is the solver root. ``native_filter_root`` is an optional
    captured robot-entity root reserved for backend-specific floor filtering.
    ``world_filter_link`` and ``world_filter_root`` bind an optional named
    visual robot link to its independently captured world pose.
    """

    revision: int
    collision_world: CollisionWorld
    robot_root: RobotRootState
    attachments: RobotAttachmentState
    native_filter_root: RobotRootState | None = None
    world_filter_link: str | None = None
    world_filter_root: RobotRootState | None = None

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
        if self.native_filter_root is not None and type(self.native_filter_root) is not RobotRootState:
            raise TypeError("native_filter_root must be an exact RobotRootState or None")
        if self.world_filter_link is not None:
            if type(self.world_filter_link) is not str:
                raise TypeError("world_filter_link must be an exact string or None")
            if not self.world_filter_link or self.world_filter_link != self.world_filter_link.strip():
                raise ValueError("world_filter_link must be a non-empty exact link name")
        if self.world_filter_root is not None and type(self.world_filter_root) is not RobotRootState:
            raise TypeError("world_filter_root must be an exact RobotRootState or None")
        if (self.world_filter_link is None) != (self.world_filter_root is None):
            raise ValueError("world_filter_link and world_filter_root must be provided together")
        if self.collision_world.frame_id != self.robot_root.frame_id:
            raise ValueError("collision world and robot root must share one frame")
        if self.native_filter_root is not None:
            if self.native_filter_root.frame_id != self.robot_root.frame_id:
                raise ValueError("native filter root and solver root must share one frame")
            if self.native_filter_root.robot_id != self.robot_root.robot_id:
                raise ValueError("native filter root and solver root must belong to one robot")
        if self.world_filter_root is not None:
            if self.world_filter_root.frame_id != self.robot_root.frame_id:
                raise ValueError("world filter root and solver root must share one frame")
            if self.world_filter_root.robot_id != self.robot_root.robot_id:
                raise ValueError("world filter root and solver root must belong to one robot")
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
