"""Independent canonical Motion DTOs and tail attachments."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum
from types import MappingProxyType
from typing import TypeAlias

from fastsim_plugin_mission.task.effects import (
    ConfiguredFluidEffect,
    FluidEffectRenderer,
    FluidFillEffect,
    VisualFillEffect,
)
from fastsim_plugin_mission.task.pose.models import PoseConfig


class MotionKind(StrEnum):
    POSE = "pose"
    JOINTS = "joints"
    NAVIGATION = "navigation"
    FLUID = "fluid"


class AttachmentOperation(StrEnum):
    ATTACH = "attach"
    DETACH = "detach"


def _validate_name(value: object, label: str) -> None:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{label} must be a non-empty string")


def _freeze_joints(value: Mapping[str, float]) -> Mapping[str, float]:
    if not isinstance(value, Mapping) or not value:
        raise ValueError("joints must be a non-empty map")
    frozen: dict[str, float] = {}
    for joint_name, target in value.items():
        _validate_name(joint_name, "joint name")
        if isinstance(target, bool) or not isinstance(target, (int, float)):
            raise TypeError(f"joint {joint_name!r} target must be numeric")
        target_value = float(target)
        if not math.isfinite(target_value):
            raise ValueError(f"joint {joint_name!r} target must be finite")
        frozen[joint_name] = target_value
    return MappingProxyType(frozen)


@dataclass(frozen=True, slots=True)
class AttachmentConfig:
    """An attachment operation executed after its owning Motion succeeds."""

    operation: AttachmentOperation
    object: str
    link: str | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.operation, AttachmentOperation):
            raise TypeError("operation must be an AttachmentOperation")
        _validate_name(self.object, "attachment object")
        if self.link is not None:
            _validate_name(self.link, "attachment link")


@dataclass(frozen=True, slots=True)
class NavigationPose:
    """A required planar base target in meters and radians."""

    x: float
    y: float
    yaw: float

    def __post_init__(self) -> None:
        for name, value in (("x", self.x), ("y", self.y), ("yaw", self.yaw)):
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise TypeError(f"navigation pose {name} must be numeric")
            number = float(value)
            if not math.isfinite(number):
                raise ValueError(f"navigation pose {name} must be finite")
            object.__setattr__(self, name, number)


@dataclass(frozen=True, slots=True)
class PoseMotion:
    name: str
    kind: MotionKind
    arm: str
    pose: PoseConfig
    solver_profile: str | None = None
    attachment: AttachmentConfig | None = None

    def __post_init__(self) -> None:
        _validate_name(self.name, "PoseMotion name")
        if self.kind is not MotionKind.POSE:
            raise ValueError("PoseMotion kind must be 'pose'")
        _validate_name(self.arm, "PoseMotion arm")
        if not isinstance(self.pose, PoseConfig):
            raise TypeError("PoseMotion pose must be a PoseConfig")
        if self.solver_profile is not None:
            _validate_name(self.solver_profile, "PoseMotion solver_profile")
        if self.attachment is not None and not isinstance(
            self.attachment, AttachmentConfig
        ):
            raise TypeError("attachment must be an AttachmentConfig")


@dataclass(frozen=True, slots=True)
class JointMotion:
    name: str
    kind: MotionKind
    arm: str
    joints: Mapping[str, float]
    solver_profile: str | None = None
    attachment: AttachmentConfig | None = None

    def __post_init__(self) -> None:
        _validate_name(self.name, "JointMotion name")
        if self.kind is not MotionKind.JOINTS:
            raise ValueError("JointMotion kind must be 'joints'")
        _validate_name(self.arm, "JointMotion arm")
        object.__setattr__(self, "joints", _freeze_joints(self.joints))
        if self.solver_profile is not None:
            _validate_name(self.solver_profile, "JointMotion solver_profile")
        if self.attachment is not None and not isinstance(
            self.attachment, AttachmentConfig
        ):
            raise TypeError("attachment must be an AttachmentConfig")


@dataclass(frozen=True, slots=True)
class NavigationMotion:
    name: str
    kind: MotionKind
    pose: NavigationPose
    solver_profile: str | None = None
    attachment: AttachmentConfig | None = None

    def __post_init__(self) -> None:
        _validate_name(self.name, "NavigationMotion name")
        if self.kind is not MotionKind.NAVIGATION:
            raise ValueError("NavigationMotion kind must be 'navigation'")
        if not isinstance(self.pose, NavigationPose):
            raise TypeError("NavigationMotion pose must be a NavigationPose")
        if self.solver_profile is not None:
            _validate_name(self.solver_profile, "NavigationMotion solver_profile")
        if self.attachment is not None and not isinstance(
            self.attachment, AttachmentConfig
        ):
            raise TypeError("attachment must be an AttachmentConfig")


@dataclass(frozen=True, slots=True)
class FluidMotion:
    """A visual-only fluid operation executed as a first-class Motion."""

    name: str
    kind: MotionKind
    effect: FluidFillEffect

    def __post_init__(self) -> None:
        _validate_name(self.name, "FluidMotion name")
        if self.kind is not MotionKind.FLUID:
            raise ValueError("FluidMotion kind must be 'fluid'")
        if type(self.effect) not in {ConfiguredFluidEffect, VisualFillEffect}:
            raise TypeError("FluidMotion effect must be an exact configured or overlay fluid effect")
        if (
            type(self.effect) is VisualFillEffect
            and self.effect.renderer is not FluidEffectRenderer.VISUALIZATION_OVERLAY
        ):
            raise ValueError("FluidMotion inline fields require renderer='visualization_overlay'")

    @property
    def solver_profile(self) -> None:
        """Fluid Motions do not invoke a kinematics solver."""

        return None

    @property
    def attachment(self) -> None:
        """Fluid Motions cannot change attachment state."""

        return None


MotionConfig: TypeAlias = PoseMotion | JointMotion | NavigationMotion | FluidMotion
