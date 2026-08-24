"""Simulator-independent compile services supplied by the FastSim adapter."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from pathlib import Path
from typing import Protocol, TypeAlias

from fastsim_plugin_mission.runtime.errors import CompileServiceError
from fastsim_plugin_mission.task.config import SerializationFormat
from fastsim_plugin_mission.task.result import Result


class PluginCapability(StrEnum):
    SNAPSHOT_RESTORE = "snapshot_restore"
    ATTACHMENT_COMMAND = "attachment_command"
    ABSOLUTE_EE_POSE_COMMAND = "absolute_ee_pose_command"
    NAVIGATION_GOAL_COMMAND = "navigation_goal_command"
    NAVIGATION_PATH_COMMAND = "navigation_path_command"


@dataclass(frozen=True, slots=True)
class LockedTextResource:
    uri: str
    text: str
    sha256: str
    format: SerializationFormat
    base_path: Path | None = None


@dataclass(frozen=True, slots=True)
class ResolvedSceneEntity:
    reference: str
    entity_id: str


@dataclass(frozen=True, slots=True)
class LockedPlannerDependency:
    identity: str
    version: str
    sha256: str


class CompileStorage(Protocol):
    @property
    def capabilities(self) -> frozenset[PluginCapability]: ...

    def load_text_resource(
        self,
        uri: str,
    ) -> Result[LockedTextResource, CompileServiceError]: ...

    def resolve_scene_entity(
        self,
        reference: str,
    ) -> Result[ResolvedSceneEntity, CompileServiceError]: ...

    def resolve_robot(
        self,
        logical_name: str,
    ) -> Result[ResolvedSceneEntity, CompileServiceError]: ...

    def lock_planner(
        self,
        identity: str,
    ) -> Result[LockedPlannerDependency, CompileServiceError]: ...


PluginCompileContext: TypeAlias = CompileStorage


__all__ = [
    "CompileStorage",
    "LockedPlannerDependency",
    "LockedTextResource",
    "PluginCapability",
    "PluginCompileContext",
    "ResolvedSceneEntity",
]
