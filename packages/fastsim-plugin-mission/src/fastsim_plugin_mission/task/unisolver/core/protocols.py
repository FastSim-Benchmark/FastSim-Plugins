from __future__ import annotations

from typing import Protocol, runtime_checkable

from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    CollisionObject,
    CollisionWorld,
    LinkPoseUpdate,
    ObjectPoseUpdate,
    WorldUpdateError,
)
from fastsim_plugin_mission.task.unisolver.core.models import RobotRootState, RobotStateUpdateError
from fastsim_plugin_mission.task.unisolver.core.motion import MotionConfiguration
from fastsim_plugin_mission.task.unisolver.core.result import Result


@runtime_checkable
class CollisionWorldConsumer(Protocol):
    """Backend-neutral receiver for retained collision-world state."""

    @property
    def collision_world(self) -> CollisionWorld | None: ...

    def update_collision_world(
        self,
        world: CollisionWorld,
    ) -> Result[None, WorldUpdateError]: ...

    def upsert_collision_objects(
        self,
        objects: tuple[CollisionObject, ...],
        *,
        world_revision: int,
    ) -> Result[None, WorldUpdateError]: ...

    def update_object_poses(
        self,
        updates: tuple[ObjectPoseUpdate, ...],
        *,
        world_revision: int,
    ) -> Result[None, WorldUpdateError]: ...

    def update_link_poses(
        self,
        updates: tuple[LinkPoseUpdate, ...],
        *,
        world_revision: int,
    ) -> Result[None, WorldUpdateError]: ...

    def remove_collision_objects(
        self,
        object_ids: tuple[str, ...],
        *,
        world_revision: int,
    ) -> Result[None, WorldUpdateError]: ...


@runtime_checkable
class RobotRootConsumer(Protocol):
    """Backend-neutral receiver for a robot kinematic-root observation."""

    @property
    def robot_root_state(self) -> RobotRootState | None: ...

    def update_robot_root(
        self,
        state: RobotRootState,
    ) -> Result[None, RobotStateUpdateError]: ...


@runtime_checkable
class MotionConfigurable(Protocol):
    def configure_motion(self, motion: MotionConfiguration) -> None: ...


__all__ = ["CollisionWorldConsumer", "MotionConfigurable", "RobotRootConsumer"]
