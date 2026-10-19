"""Top-level immutable canonical configuration DTOs."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING

from fastsim_plugin_mission.task.config.enums import ActionType
from fastsim_plugin_mission.task.config.policy import TaskPolicy

if TYPE_CHECKING:
    from fastsim_plugin_mission.task.actions.special import ActionSpecial
    from fastsim_plugin_mission.task.motions.models import MotionConfig


@dataclass(frozen=True, slots=True)
class ActionConfig:
    """Compiled immutable Action IR containing recipe-ordered Motions."""

    name: str
    type: ActionType
    robot: str
    motion_list: tuple[MotionConfig, ...]
    special: ActionSpecial | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.name, str) or not self.name.strip():
            raise ValueError("Action name must be a non-empty string")
        if not isinstance(self.type, ActionType):
            raise TypeError("Action type must be an ActionType")
        if not isinstance(self.robot, str) or not self.robot.strip():
            raise ValueError("Action robot must be a non-empty string")
        if not isinstance(self.motion_list, tuple):
            raise TypeError("Action motion_list must be a tuple")
        if not self.motion_list:
            raise ValueError("Action motion_list must not be empty")
        from fastsim_plugin_mission.task.motions.models import (
            CuroboAttachmentMotion,
            FluidMotion,
            JointMotion,
            MultiPoseMotion,
            NavigationMotion,
            PhysicalAttachmentMotion,
            PoseMotion,
            RevoluteDoorMotion,
        )

        motion_types = (
            PoseMotion,
            MultiPoseMotion,
            RevoluteDoorMotion,
            JointMotion,
            NavigationMotion,
            FluidMotion,
            PhysicalAttachmentMotion,
            CuroboAttachmentMotion,
        )
        if any(not isinstance(motion, motion_types) for motion in self.motion_list):
            raise TypeError("Action motion_list contains an unsupported Motion DTO")
        if any(motion.robot != self.robot for motion in self.motion_list):
            raise ValueError("every Motion must target its Action robot")
        motion_names = [motion.name for motion in self.motion_list]
        if len(motion_names) != len(set(motion_names)):
            raise ValueError("Motion names must be unique within an Action")
        if self.special is not None:
            from fastsim_plugin_mission.task.actions.special import ActionSpecial

            if not isinstance(self.special, ActionSpecial):
                raise TypeError("Action special must be an ActionSpecial")


@dataclass(frozen=True, slots=True)
class TaskConfig:
    """A versioned ordered Task and its Task-scoped recovery policy."""

    format_version: int
    name: str
    actions: tuple[ActionConfig, ...]
    policy: TaskPolicy = field(default_factory=TaskPolicy)

    def __post_init__(self) -> None:
        if self.format_version != 1:
            raise ValueError("format_version must be 1")
        if not isinstance(self.name, str) or not self.name.strip():
            raise ValueError("Task name must be a non-empty string")
        if not isinstance(self.actions, tuple):
            raise TypeError("Task actions must be a tuple")
        if not self.actions:
            raise ValueError("Task actions must not be empty")
        names = [action.name for action in self.actions]
        if len(set(names)) != len(names):
            raise ValueError("Action names must be unique within a Task")
