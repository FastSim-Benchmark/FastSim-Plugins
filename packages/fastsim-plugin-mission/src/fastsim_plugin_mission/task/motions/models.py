"""Independent canonical Motion DTOs."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import StrEnum
from types import MappingProxyType
from typing import TypeAlias

from fastsim_plugin_mission.task.effects import (
    ConfiguredFluidEffect,
    FluidEffectRenderer,
    FluidFillEffect,
    VisualFillEffect,
)
from fastsim_plugin_mission.task.goals import JointGoalSet, PlanarGoalSet, PlanarPose, finite
from fastsim_plugin_mission.task.motions.axis_hold import AxisHold
from fastsim_plugin_mission.task.motions.constraints import MotionConstraints, validate_constraints
from fastsim_plugin_mission.task.motions.contact_exit_config import ContactExit
from fastsim_plugin_mission.task.motions.navigation_entry import NavigationEntryRecovery
from fastsim_plugin_mission.task.motions.transition import JointTransition
from fastsim_plugin_mission.task.pose.models import PoseTarget


class MotionKind(StrEnum):
    POSE = "pose"
    MULTI_POSE = "multi_pose"
    REVOLUTE_DOOR = "revolute_door"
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


NavigationPose = PlanarPose


@dataclass(frozen=True, slots=True)
class PoseMotion:
    name: str
    kind: MotionKind
    robot: str
    target: PoseTarget
    ee: str = field(kw_only=True)
    solver_profile: str | None = None
    hold_axis: AxisHold | None = None
    grasp_object: str | None = None
    allow_boundary_collision: str = "none"
    stationary_contact_links: tuple[str, ...] = field(default=(), kw_only=True)
    contact_exit: ContactExit | None = field(default=None, kw_only=True)

    constraints: MotionConstraints | None = field(default=None, kw_only=True)
    withdrawal: bool = field(default=False, kw_only=True)

    def __post_init__(self) -> None:
        if self.contact_exit is not None:
            if not isinstance(self.contact_exit, ContactExit):
                raise TypeError("contact_exit must be a ContactExit")
            if (self.solver_profile is None or self.hold_axis is not None or self.grasp_object is not None
                    or self.allow_boundary_collision != "none" or self.stationary_contact_links or self.withdrawal):
                raise ValueError(
                    "contact_exit requires an explicit QP profile and no grasp, axis hold, boundary, "
                    "stationary contact or generic withdrawal policy"
                )
        links = self.stationary_contact_links
        if (not isinstance(links, tuple)
                or any(not isinstance(link, str) or not link or link != link.strip() for link in links)
                or len(set(links)) != len(links)):
            raise ValueError("stationary_contact_links must name distinct exact robot links")
        if links and (self.solver_profile is None or self.allow_boundary_collision not in {"none", "start"}
                      or self.withdrawal):
            raise ValueError(
                "stationary_contact_links requires a solver profile, none/start boundary policy and no withdrawal"
            )
        _validate_withdrawal(self.withdrawal, self.solver_profile, self.allow_boundary_collision)
        if self.withdrawal and self.grasp_object is not None:
            raise ValueError("withdrawal cannot disable collision with a grasp object")
        validate_constraints(self.constraints, self.solver_profile)
        _validate_boundary_collision(self.allow_boundary_collision, self.solver_profile)
        if self.hold_axis is not None:
            if not isinstance(self.hold_axis, AxisHold):
                raise TypeError("hold_axis must be an AxisHold")
            if self.solver_profile is None:
                raise ValueError("hold_axis requires a curobo solver_profile")
        _validate_name(self.name, "PoseMotion name")
        if self.kind is not MotionKind.POSE:
            raise ValueError("PoseMotion kind must be 'pose'")
        _validate_name(self.robot, "PoseMotion robot")
        _validate_name(self.ee, "PoseMotion ee")
        if not isinstance(self.target, PoseTarget):
            raise TypeError("PoseMotion target must be a PoseTarget")
        if (self.contact_exit is not None and self.target.pose.object is not None
                and self.target.pose.object != self.contact_exit.object):
            raise ValueError("contact_exit target must reference the selected contact object or world")
        if self.grasp_object is not None:
            _validate_name(self.grasp_object, "PoseMotion grasp_object")
            if self.target.pose.object != self.grasp_object:
                raise ValueError("grasp_object must match the object-framed pose target")
        if self.solver_profile is not None:
            _validate_name(self.solver_profile, "PoseMotion solver_profile")


@dataclass(frozen=True, slots=True)
class MultiPoseMotion:
    """One simultaneous Cartesian target bundle for a single robot."""

    name: str
    kind: MotionKind
    robot: str
    targets: Mapping[str, PoseTarget]
    solver_profile: str
    constraints: MotionConstraints | None = field(default=None, kw_only=True)

    def __post_init__(self) -> None:
        _validate_name(self.name, "MultiPoseMotion name")
        if self.kind is not MotionKind.MULTI_POSE:
            raise ValueError("MultiPoseMotion kind must be 'multi_pose'")
        _validate_name(self.robot, "MultiPoseMotion robot")
        _validate_name(self.solver_profile, "MultiPoseMotion solver_profile")
        if not isinstance(self.targets, Mapping) or len(self.targets) < 2:
            raise ValueError("MultiPoseMotion targets require at least two end effectors")
        targets = dict(self.targets)
        for ee, target in targets.items():
            _validate_name(ee, "MultiPoseMotion end effector")
            if ee != ee.strip():
                raise ValueError("MultiPoseMotion end effector names must be exact without surrounding whitespace")
            if not isinstance(target, PoseTarget):
                raise TypeError("MultiPoseMotion targets must contain PoseTarget values")
            if any(item.rotation_axis is not None or item.samples is not None for item in target.trans):
                raise ValueError("MultiPoseMotion does not support sampled pose transforms")
            if isinstance(target.pose.data, tuple) and len(target.pose.data) != 1:
                raise ValueError("MultiPoseMotion requires exactly one final pose candidate per end effector")
        object.__setattr__(self, "targets", MappingProxyType(targets))
        validate_constraints(self.constraints, self.solver_profile)


@dataclass(frozen=True, slots=True)
class JointMotion:
    name: str
    kind: MotionKind
    robot: str
    joints: Mapping[str, float]
    solver_profile: str | None = None
    hold_axis: AxisHold | None = None
    allow_boundary_collision: str = "none"

    goalset: JointGoalSet | None = None
    free_joints: tuple[str, ...] = ()
    unspecified_joints: str = "hold_current"
    tolerance: float = 1.0e-5
    max_initial_penetration: float = 0.002
    contact_scope: str = "robot"

    constraints: MotionConstraints | None = field(default=None, kw_only=True)

    completion: str = field(default="controller_done", kw_only=True)
    transition: JointTransition | None = field(default=None, kw_only=True)
    withdrawal: bool = field(default=False, kw_only=True)

    def __post_init__(self) -> None:
        _validate_withdrawal(self.withdrawal, self.solver_profile, self.allow_boundary_collision,
                             payload_separation=self.contact_scope == "attached_object")
        if self.withdrawal and self.completion != "controller_done":
            raise ValueError("withdrawal requires measured controller_done completion")
        if self.transition is not None:
            if not isinstance(self.transition, JointTransition) or self.solver_profile is None:
                raise ValueError("transition requires JointTransition and a curobo solver profile")
            if self.hold_axis is not None or self.allow_boundary_collision not in {"none", "start"}:
                raise ValueError("transition supports none/start boundary contact and no hold_axis")
        if self.completion not in {"controller_done", "all_frames_applied"}:
            raise ValueError("joint completion must be controller_done or all_frames_applied")
        if self.completion == "all_frames_applied" and self.solver_profile is not None:
            raise ValueError("all_frames_applied requires an unprofiled joint motion")
        validate_constraints(self.constraints, self.solver_profile)
        _validate_boundary_collision(self.allow_boundary_collision, self.solver_profile)
        if self.hold_axis is not None:
            if not isinstance(self.hold_axis, AxisHold):
                raise TypeError("hold_axis must be an AxisHold")
            if self.solver_profile is None:
                raise ValueError("hold_axis requires a curobo solver_profile")
        _validate_name(self.name, "JointMotion name")
        if self.kind is not MotionKind.JOINTS:
            raise ValueError("JointMotion kind must be joints")
        _validate_name(self.robot, "JointMotion robot")
        object.__setattr__(
            self,
            "joints",
            MappingProxyType({})
            if self.goalset is not None and isinstance(self.joints, Mapping) and not self.joints
            else _freeze_joints(self.joints),
        )
        if self.solver_profile is not None:
            _validate_name(self.solver_profile, "JointMotion solver_profile")

        from fastsim_plugin_mission.task.motions.joint_policy import validate_joint_policy
        validate_joint_policy(self.free_joints, self.unspecified_joints)
        if set(self.joints) & set(self.free_joints):
            raise ValueError("joint targets and free_joints must be disjoint")
        if finite(self.tolerance, "joint tolerance") <= 0:
            raise ValueError("joint tolerance must be positive")
        if finite(self.max_initial_penetration, "max_initial_penetration") <= 0:
            raise ValueError("max_initial_penetration must be positive")
        if self.contact_scope not in {"robot", "attached_object"}:
            raise ValueError("contact_scope must be robot or attached_object")
        if self.requires_goalset_planning and self.solver_profile is None:
            raise ValueError("joint goalset and planning constraints require a solver profile")
        if self.requires_goalset_planning and self.allow_boundary_collision not in {"none", "start"}:
            raise ValueError("joint goalset planning supports only none/start boundary contact")
        if self.goalset is not None:
            if not isinstance(self.goalset, JointGoalSet) or self.solver_profile is None:
                raise ValueError("joint goalset requires goalset parameters and a solver profile")
            if self.allow_boundary_collision not in {"none", "start"}:
                raise ValueError("joint goalset supports only none/start boundary contact")
            names = set(self.goalset.samples) | (set(self.goalset.candidates[0]) if self.goalset.candidates else set())
            if names & (set(self.joints) | set(self.free_joints)):
                raise ValueError("joint targets, goalset and free joints must be disjoint")

    @property
    def requires_goalset_planning(self) -> bool:
        return (self.transition is not None or self.goalset is not None or self.tolerance != 1.0e-5
                or self.max_initial_penetration != 0.002 or self.contact_scope != "robot")


def _validate_withdrawal(value: bool, profile: str | None, boundary: str,
                         *, payload_separation: bool = False) -> None:
    if type(value) is not bool:
        raise ValueError("withdrawal must be boolean")
    if value and (profile is None or boundary not in ({"none", "start"} if payload_separation else {"none"})):
        raise ValueError(
            "withdrawal requires collision planning; only bounded attached-object start separation is allowed"
        )


def _validate_boundary_collision(value: str, solver_profile: str | None) -> None:
    if type(value) is not str or value not in {"none", "start", "end", "both"}:
        raise ValueError("allow_boundary_collision must be none, start, end, or both")
    if value != "none" and solver_profile is None:
        raise ValueError("allow_boundary_collision requires a curobo solver_profile")


@dataclass(frozen=True, slots=True)
class NavigationMotion:
    name: str
    kind: MotionKind
    pose: NavigationPose
    robot: str = field(kw_only=True)
    solver_profile: str | None = None
    free_joints: tuple[str, ...] = ()
    unspecified_joints: str = "hold_current"
    goalset: PlanarGoalSet | None = None
    entry_recovery: NavigationEntryRecovery | None = field(default=None, kw_only=True)

    constraints: MotionConstraints | None = field(default=None, kw_only=True)

    def __post_init__(self) -> None:
        validate_constraints(self.constraints, self.solver_profile)
        from .joint_policy import validate_joint_policy
        validate_joint_policy(self.free_joints, self.unspecified_joints)
        _validate_name(self.name, "NavigationMotion name")
        _validate_name(self.robot, "NavigationMotion robot")
        if self.kind is not MotionKind.NAVIGATION:
            raise ValueError("NavigationMotion kind must be 'navigation'")
        if not isinstance(self.pose, NavigationPose):
            raise TypeError("NavigationMotion pose must be a NavigationPose")
        if self.solver_profile is not None:
            _validate_name(self.solver_profile, "NavigationMotion solver_profile")
        if self.goalset is not None and (not isinstance(self.goalset, PlanarGoalSet) or self.solver_profile is None):
            raise ValueError("navigation goalset requires a planar goalset and solver profile")
        if self.entry_recovery is not None:
            if type(self.entry_recovery) is not NavigationEntryRecovery or self.solver_profile is None:
                raise ValueError("entry_recovery requires a profiled navigation Motion")
            if len(self.free_joints) != 3 or self.unspecified_joints != "hold_current":
                raise ValueError("entry_recovery requires exactly three explicit free base axes and hold_current")

    @property
    def goals(self) -> tuple[PlanarPose, ...]:
        return self.goalset.values() if self.goalset is not None else (self.pose,)


@dataclass(frozen=True, slots=True)
class FluidMotion:
    """A visual-only fluid operation executed as a first-class Motion."""

    name: str
    kind: MotionKind
    effect: FluidFillEffect
    robot: str = field(kw_only=True)

    def __post_init__(self) -> None:
        _validate_name(self.name, "FluidMotion name")
        _validate_name(self.robot, "FluidMotion robot")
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
    robot: str
    operation: AttachmentOperation
    object: str
    link: str | None = None

    def __post_init__(self) -> None:
        _validate_name(self.name, "PhysicalAttachmentMotion name")
        if self.kind is not MotionKind.PHYSICAL_ATTACHMENT:
            raise ValueError("PhysicalAttachmentMotion kind must be 'physical_attachment'")
        _validate_name(self.robot, "PhysicalAttachmentMotion robot")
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
    robot: str = field(kw_only=True)
    link: str | None = field(default=None, kw_only=True)

    def __post_init__(self) -> None:
        _validate_name(self.name, "CuroboAttachmentMotion name")
        _validate_name(self.robot, "CuroboAttachmentMotion robot")
        if self.kind is not MotionKind.CUROBO_ATTACHMENT:
            raise ValueError("CuroboAttachmentMotion kind must be 'curobo_attachment'")
        _validate_name(self.solver_profile, "CuroboAttachmentMotion solver_profile")
        if not isinstance(self.operation, AttachmentOperation):
            raise TypeError("cuRobo attachment operation must be an AttachmentOperation")
        _validate_name(self.object, "cuRobo attachment object")
        if self.link is not None:
            _validate_name(self.link, "cuRobo attachment link")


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
    mode: str = "grasp"

    def __post_init__(self) -> None:
        _validate_name(self.geometry, "contact.geometry")
        if self.mode not in ("grasp", "push"):
            raise ValueError("contact.mode must be 'grasp' or 'push'")
        if not isinstance(self.robot_frames, (tuple, list)):
            raise TypeError("contact.robot_frames must be a sequence of frame names")
        frames = tuple(self.robot_frames)
        for frame in frames:
            _validate_name(frame, "contact.robot_frames item")
        if not frames or len(frames) != len(set(frames)):
            raise ValueError("contact.robot_frames must be nonempty and unique")
        object.__setattr__(self, "robot_frames", frames)


@dataclass(frozen=True, slots=True)
class DoorHandoff:
    """Names of robot effectors plus the exact authorized push collider."""
    pull_effector: str
    push_effector: str
    push_geometry: str
    order: str = "support_then_release"

    def __post_init__(self) -> None:
        for key in ("pull_effector", "push_effector", "push_geometry"):
            _validate_name(getattr(self, key), f"handoff.{key}")
        if self.pull_effector == self.push_effector:
            raise ValueError("handoff requires two distinct effectors")
        if self.order not in ("support_then_release", "release_then_enter"):
            raise ValueError("handoff.order must be 'support_then_release' or 'release_then_enter'")


@dataclass(frozen=True, slots=True)
class RevoluteDoorMotion:
    """Track an established door grasp with one QP and measured completion.

    ``ee`` selects the constrained tool frame. The initial EE position supplies
    the door-relative reference; geometry selects only the permitted contact pairs.
    No physical attachment or door actuator command is created.
    """

    name: str
    kind: MotionKind
    robot: str
    solver_profile: str
    door: RevoluteDoorTarget
    contact: DoorContact
    ee: str = field(kw_only=True)
    secondary_ee: PoseTarget | None = None
    secondary_frame: str | None = field(default=None, kw_only=True)
    handoff: DoorHandoff | None = None
    free_joints: tuple[str, ...] = ()
    unspecified_joints: str = "hold_current"
    active_hand_speed_rad_s: float | None = field(default=None, kw_only=True)
    # Explicit robot/object collision permission, scoped to this door motion.
    robot_collision_exempt_objects: tuple[str, ...] = field(default=(), kw_only=True)
    execution_mode: str = field(default="solver_default", kw_only=True)
    push_retreat_distance_m: float = field(default=0.0, kw_only=True)

    constraints: MotionConstraints | None = field(default=None, kw_only=True)

    def __post_init__(self) -> None:
        validate_constraints(self.constraints, self.solver_profile)
        from .joint_policy import validate_joint_policy
        validate_joint_policy(self.free_joints, self.unspecified_joints)
        if self.kind is not MotionKind.REVOLUTE_DOOR:
            raise ValueError("RevoluteDoorMotion kind must be 'revolute_door'")
        for name in ("name", "robot", "solver_profile", "ee"):
            _validate_name(getattr(self, name), name)
        for name, expected in (
            ("door", RevoluteDoorTarget), ("contact", DoorContact),
        ):
            if not isinstance(getattr(self, name), expected):
                raise TypeError(f"{name} must be a {expected.__name__}")
        if self.execution_mode not in ("solver_default", "full_trajectory", "incremental"):
            raise ValueError("execution_mode must be solver_default, full_trajectory or incremental")
        distance = self.push_retreat_distance_m
        if (isinstance(distance, bool) or not isinstance(distance, (int, float))
                or not math.isfinite(distance) or not 0 <= distance <= .1):
            raise ValueError("push_retreat_distance_m must be finite in [0, 0.1]")
        if distance and (self.contact.mode != "push" or self.handoff is not None
                         or self.secondary_ee is not None):
            raise ValueError("push_retreat_distance_m requires a single push without handoff or secondary EE")
        if self.execution_mode == "full_trajectory" and (
            self.contact.mode != "grasp" or self.handoff is not None or self.secondary_ee is not None
        ):
            raise ValueError("full_trajectory execution_mode requires one retained grasp without handoff")
        objects = self.robot_collision_exempt_objects
        if not isinstance(objects, (tuple, list)) or any(
            not isinstance(name, str) or not name or name != name.strip() for name in objects
        ):
            raise ValueError("robot_collision_exempt_objects must be a sequence of exact object aliases")
        if len(set(objects)) != len(objects) or self.door.object in objects or self.robot in objects:
            raise ValueError("robot_collision_exempt_objects must be unique and cannot include the robot or door")
        object.__setattr__(self, "robot_collision_exempt_objects", tuple(objects))
        if self.secondary_ee is not None and not isinstance(self.secondary_ee, PoseTarget):
            raise TypeError("secondary_ee must be a PoseTarget")
        if (self.secondary_ee is None) != (self.secondary_frame is None):
            raise ValueError("secondary_ee requires an explicit EE frame and target")
        if self.secondary_frame is not None:
            _validate_name(self.secondary_frame, "secondary EE frame")
            if self.secondary_frame == self.ee:
                raise ValueError("primary and secondary EE frames must differ")
        if self.handoff is not None:
            from fastsim_plugin_mission.task.pose.models import PoseFrame
            if not isinstance(self.handoff, DoorHandoff):
                raise TypeError("handoff must be a DoorHandoff")
            if self.contact.mode != "grasp":
                raise ValueError("handoff must start with a grasp contact")
            if (self.secondary_ee is None or self.secondary_ee.pose.frame is not PoseFrame.OBJECT_LINK
                    or self.secondary_ee.pose.object != self.door.object):
                raise ValueError("handoff requires an object_link secondary_ee on door.object")
        if self.active_hand_speed_rad_s is not None:
            speed = self.active_hand_speed_rad_s
            if isinstance(speed, bool) or not isinstance(speed, (int, float)):
                raise TypeError("active_hand_speed_rad_s must be numeric")
            if not math.isfinite(speed) or not 0 < speed <= .5:
                raise ValueError("active_hand_speed_rad_s must be finite and in (0, 0.5]")
            if self.handoff is None or self.handoff.order != "release_then_enter":
                raise ValueError("active_hand_speed_rad_s requires release_then_enter handoff")



MotionConfig: TypeAlias = (
    PoseMotion
    | MultiPoseMotion
    | RevoluteDoorMotion
    | JointMotion
    | NavigationMotion
    | FluidMotion
    | PhysicalAttachmentMotion
    | CuroboAttachmentMotion
)


def motion_pose_target(motion: MotionConfig) -> PoseTarget | None:
    """Return the pose source admitted and resolved for this Motion, if any."""
    if isinstance(motion, PoseMotion):
        return motion.target
    if isinstance(motion, RevoluteDoorMotion):
        return motion.secondary_ee
    return None


def motion_pose_targets(motion: MotionConfig) -> Mapping[str, PoseTarget]:
    """Return Cartesian targets indexed by their explicitly selected end effector."""
    if isinstance(motion, MultiPoseMotion):
        return motion.targets
    if isinstance(motion, PoseMotion):
        return MappingProxyType({motion.ee: motion.target})
    return MappingProxyType({})
