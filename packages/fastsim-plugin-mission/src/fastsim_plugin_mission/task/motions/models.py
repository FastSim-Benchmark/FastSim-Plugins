"""Independent canonical Motion DTOs."""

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
from fastsim_plugin_mission.task.motions.axis_hold import AxisHold
from fastsim_plugin_mission.task.pose.models import PoseFrame, PoseSource, PoseTarget


class MotionKind(StrEnum):
    POSE = "pose"
    REVOLUTE_DOOR = "revolute_door"
    POSE_PATH = "pose_path"
    JOINTS = "joints"
    NAVIGATION = "navigation"
    FLUID = "fluid"
    PHYSICAL_ATTACHMENT = "physical_attachment"
    CUROBO_ATTACHMENT = "curobo_attachment"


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


def _validate_attachment_fields(
    operation: AttachmentOperation,
    object_name: str,
    link: str | None,
    *,
    label: str,
) -> None:
    if not isinstance(operation, AttachmentOperation):
        raise TypeError(f"{label} operation must be an AttachmentOperation")
    _validate_name(object_name, f"{label} object")
    if operation is AttachmentOperation.ATTACH:
        if link is None:
            raise ValueError(f"{label} attach requires link")
        _validate_name(link, f"{label} link")
    elif link is not None:
        raise ValueError(f"{label} detach must not declare link")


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
    target: PoseTarget
    solver_profile: str | None = None
    hold_axis: AxisHold | None = None

    def __post_init__(self) -> None:
        if self.hold_axis is not None:
            if not isinstance(self.hold_axis, AxisHold):
                raise TypeError("hold_axis must be an AxisHold")
            if self.solver_profile is None:
                raise ValueError("hold_axis requires a curobo solver_profile")
        _validate_name(self.name, "PoseMotion name")
        if self.kind is not MotionKind.POSE:
            raise ValueError("PoseMotion kind must be 'pose'")
        _validate_name(self.arm, "PoseMotion arm")
        if not isinstance(self.target, PoseTarget):
            raise TypeError("PoseMotion target must be a PoseTarget")
        if self.solver_profile is not None:
            _validate_name(self.solver_profile, "PoseMotion solver_profile")


@dataclass(frozen=True, slots=True)
class PosePathMotion:
    """An ordered, immutable world-space path tracked in one MPC session.

    The target entries are successive references, never alternative IK goals.
    This first contract deliberately excludes moving frames and sampled transforms.
    """

    name: str
    kind: MotionKind
    arm: str
    target: PoseTarget
    solver_profile: str
    position_tolerance_m: float = 0.005
    orientation_tolerance_rad: float = 0.05
    terminal_joint_velocity_tolerance: float = 0.01
    max_steps: int = 1000

    def __post_init__(self) -> None:
        _validate_name(self.name, "PosePathMotion name")
        _validate_name(self.arm, "PosePathMotion arm")
        _validate_name(self.solver_profile, "PosePathMotion solver_profile")
        if self.kind is not MotionKind.POSE_PATH:
            raise ValueError("PosePathMotion kind must be 'pose_path'")
        if not isinstance(self.target, PoseTarget):
            raise TypeError("PosePathMotion target must be a PoseTarget")
        if (
            self.target.pose.source is not PoseSource.INLINE
            or self.target.pose.frame is not PoseFrame.WORLD
            or self.target.trans
        ):
            raise ValueError("PosePathMotion requires inline world poses without target transforms")
        if len(self.target.pose.data) > 4096:
            raise ValueError("PosePathMotion supports at most 4096 waypoints")
        for name in (
            "position_tolerance_m", "orientation_tolerance_rad", "terminal_joint_velocity_tolerance",
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise TypeError(f"{name} must be numeric")
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        if self.orientation_tolerance_rad > math.pi:
            raise ValueError("orientation_tolerance_rad must not exceed pi")
        if type(self.max_steps) is not int or not 1 <= self.max_steps <= 100000:
            raise ValueError("max_steps must be an integer from 1 to 100000")


@dataclass(frozen=True, slots=True)
class JointMotion:
    name: str
    kind: MotionKind
    arm: str
    joints: Mapping[str, float]
    solver_profile: str | None = None
    hold_axis: AxisHold | None = None

    def __post_init__(self) -> None:
        if self.hold_axis is not None:
            if not isinstance(self.hold_axis, AxisHold):
                raise TypeError("hold_axis must be an AxisHold")
            if self.solver_profile is None:
                raise ValueError("hold_axis requires a curobo solver_profile")
        _validate_name(self.name, "JointMotion name")
        if self.kind is not MotionKind.JOINTS:
            raise ValueError("JointMotion kind must be 'joints'")
        _validate_name(self.arm, "JointMotion arm")
        object.__setattr__(self, "joints", _freeze_joints(self.joints))
        if self.solver_profile is not None:
            _validate_name(self.solver_profile, "JointMotion solver_profile")


@dataclass(frozen=True, slots=True)
class NavigationMotion:
    name: str
    kind: MotionKind
    pose: NavigationPose
    solver_profile: str | None = None

    def __post_init__(self) -> None:
        _validate_name(self.name, "NavigationMotion name")
        if self.kind is not MotionKind.NAVIGATION:
            raise ValueError("NavigationMotion kind must be 'navigation'")
        if not isinstance(self.pose, NavigationPose):
            raise TypeError("NavigationMotion pose must be a NavigationPose")
        if self.solver_profile is not None:
            _validate_name(self.solver_profile, "NavigationMotion solver_profile")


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


@dataclass(frozen=True, slots=True)
class PhysicalAttachmentMotion:
    """Create or remove one simulator-owned physical relationship."""

    name: str
    kind: MotionKind
    arm: str
    operation: AttachmentOperation
    object: str
    link: str | None = None

    def __post_init__(self) -> None:
        _validate_name(self.name, "PhysicalAttachmentMotion name")
        if self.kind is not MotionKind.PHYSICAL_ATTACHMENT:
            raise ValueError("PhysicalAttachmentMotion kind must be 'physical_attachment'")
        _validate_name(self.arm, "PhysicalAttachmentMotion arm")
        _validate_attachment_fields(
            self.operation,
            self.object,
            self.link,
            label="physical attachment",
        )


@dataclass(frozen=True, slots=True)
class CuroboAttachmentMotion:
    """Create or remove one explicitly controlled cuRobo collision payload."""

    name: str
    kind: MotionKind
    solver_profile: str
    operation: AttachmentOperation
    object: str

    def __post_init__(self) -> None:
        _validate_name(self.name, "CuroboAttachmentMotion name")
        if self.kind is not MotionKind.CUROBO_ATTACHMENT:
            raise ValueError("CuroboAttachmentMotion kind must be 'curobo_attachment'")
        _validate_name(self.solver_profile, "CuroboAttachmentMotion solver_profile")
        if not isinstance(self.operation, AttachmentOperation):
            raise TypeError("cuRobo attachment operation must be an AttachmentOperation")
        _validate_name(self.object, "cuRobo attachment object")


@dataclass(frozen=True, slots=True)
class RevoluteDoorTarget:
    """Physical door joint and its measured-angle completion target."""

    object: str
    joint: str
    target_angle_rad: float

    def __post_init__(self) -> None:
        _validate_name(self.object, "door.object")
        _validate_name(self.joint, "door.joint")
        for name in ("target_angle_rad",):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"door.{name} must be finite")


@dataclass(frozen=True, slots=True)
class DoorContact:
    """Exempt only these robot frames against this one collision geometry."""

    geometry: str
    robot_frames: tuple[str, ...]

    def __post_init__(self) -> None:
        _validate_name(self.geometry, "contact.geometry")
        if not isinstance(self.robot_frames, (tuple, list)):
            raise TypeError("contact.robot_frames must be a sequence of frame names")
        frames = tuple(self.robot_frames)
        for frame in frames:
            _validate_name(frame, "contact.robot_frames item")
        if not frames or len(frames) != len(set(frames)):
            raise ValueError("contact.robot_frames must be nonempty and unique")
        object.__setattr__(self, "robot_frames", frames)


@dataclass(frozen=True, slots=True)
class RevoluteDoorMotion:
    """Track an established door grasp with one QP and measured completion.

    ``arm`` selects the whole-body control group. The initial EE position supplies
    the door-relative reference; geometry selects only the permitted contact pairs.
    No physical attachment or door actuator command is created.
    """

    name: str
    kind: MotionKind
    arm: str
    solver_profile: str
    door: RevoluteDoorTarget
    contact: DoorContact
    secondary_ee: PoseTarget | None = None

    def __post_init__(self) -> None:
        if self.kind is not MotionKind.REVOLUTE_DOOR:
            raise ValueError("RevoluteDoorMotion kind must be 'revolute_door'")
        for name in ("name", "arm", "solver_profile"):
            _validate_name(getattr(self, name), name)
        for name, expected in (
            ("door", RevoluteDoorTarget), ("contact", DoorContact),
        ):
            if not isinstance(getattr(self, name), expected):
                raise TypeError(f"{name} must be a {expected.__name__}")
        if self.secondary_ee is not None and not isinstance(self.secondary_ee, PoseTarget):
            raise TypeError("secondary_ee must be a PoseTarget")



MotionConfig: TypeAlias = (
    PoseMotion | PosePathMotion | RevoluteDoorMotion | JointMotion | NavigationMotion | FluidMotion
    | PhysicalAttachmentMotion | CuroboAttachmentMotion
)


def motion_pose_target(motion: MotionConfig) -> PoseTarget | None:
    """Return the pose source admitted and resolved for this Motion, if any."""
    if isinstance(motion, PoseMotion):
        return motion.target
    if isinstance(motion, RevoluteDoorMotion):
        return motion.secondary_ee
    return None
