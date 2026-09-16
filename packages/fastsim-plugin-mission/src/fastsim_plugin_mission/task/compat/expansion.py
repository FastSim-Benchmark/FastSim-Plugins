"""Pure offline expansion of selected legacy compact parameters."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from typing import cast

from fastsim_plugin_mission.task.actions.special import ActionSpecial, PoseBinding
from fastsim_plugin_mission.task.config.enums import ActionType
from fastsim_plugin_mission.task.config.models import ActionConfig
from fastsim_plugin_mission.task.motions.models import (
    JointMotion,
    MotionConfig,
    MotionKind,
    PoseMotion,
)
from fastsim_plugin_mission.task.pose.models import (
    PoseConfig,
    PoseEntry,
    PoseFrame,
    PoseSource,
    PoseTarget,
)


def _target(name: str, pose: PoseConfig) -> PoseTarget:
    return PoseTarget(name="world_to_ee", pose=pose)


class CompatibilityImportError(ValueError):
    """Raised when compact input cannot be expanded without hidden state."""


def _vec3(value: Sequence[float], label: str) -> tuple[float, float, float]:
    if len(value) != 3:
        raise CompatibilityImportError(f"{label} must contain three numbers")
    result = tuple(float(item) for item in value)
    if not all(math.isfinite(item) for item in result):
        raise CompatibilityImportError(f"{label} must be finite")
    return result  # type: ignore[return-value]


def _unit(value: Sequence[float], label: str) -> tuple[float, float, float]:
    vector = _vec3(value, label)
    norm = math.sqrt(sum(item * item for item in vector))
    if norm == 0.0:
        raise CompatibilityImportError(f"{label} must be non-zero")
    return tuple(item / norm for item in vector)  # type: ignore[return-value]


def _quat_multiply(
    left: Sequence[float],
    right: Sequence[float],
) -> tuple[float, float, float, float]:
    lw, lx, ly, lz = (float(item) for item in left)
    rw, rx, ry, rz = (float(item) for item in right)
    return (
        lw * rw - lx * rx - ly * ry - lz * rz,
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
    )


def _rotate_vector(
    quaternion: Sequence[float],
    vector: Sequence[float],
) -> tuple[float, float, float]:
    w, x, y, z = (float(item) for item in quaternion)
    conjugate = (w, -x, -y, -z)
    rotated = _quat_multiply(
        _quat_multiply((w, x, y, z), (0.0, *vector)),
        conjugate,
    )
    return (rotated[1], rotated[2], rotated[3])


def _axis_angle_quaternion(
    axis: Sequence[float],
    angle: float,
) -> tuple[float, float, float, float]:
    unit = _unit(axis, "axis")
    half = float(angle) / 2.0
    sine = math.sin(half)
    return (math.cos(half), unit[0] * sine, unit[1] * sine, unit[2] * sine)


def _inline_like(template: PoseConfig, entries: tuple[PoseEntry, ...]) -> PoseConfig:
    if not isinstance(template.data, tuple):
        raise CompatibilityImportError("compact geometry expansion requires admitted or inline PoseEntry data")
    return PoseConfig(
        source=PoseSource.INLINE,
        frame=template.frame,
        data=entries,
        object=template.object,
        link=template.link,
    )


def materialize_approach_pose(
    pose: PoseConfig,
    distance: float,
    *,
    local_axis: Sequence[float] = (0.0, 0.0, 1.0),
) -> PoseConfig:
    """Expand an approach distance into absolute PoseEntry positions."""

    if not isinstance(pose.data, tuple):
        raise CompatibilityImportError("approach expansion requires admitted or inline PoseEntry data")
    distance_value = float(distance)
    if not math.isfinite(distance_value) or distance_value < 0.0:
        raise CompatibilityImportError("approach distance must be finite and non-negative")
    axis = _unit(local_axis, "local_axis")
    entries: list[PoseEntry] = []
    for item in pose.data:
        direction = _rotate_vector(item.quaternion, axis)
        position = cast(
            tuple[float, float, float],
            tuple(item.position[index] - direction[index] * distance_value for index in range(3)),
        )
        entries.append(
            PoseEntry(
                name=item.name,
                position=position,
                quaternion=item.quaternion,
            )
        )
    return _inline_like(pose, tuple(entries))


def materialize_arc_pose(
    pose: PoseConfig,
    *,
    pivot: Sequence[float],
    axis: Sequence[float],
    angle: float,
) -> PoseConfig:
    """Rotate every candidate pose around an axis in its authored frame."""

    if not isinstance(pose.data, tuple):
        raise CompatibilityImportError("arc expansion requires admitted or inline PoseEntry data")
    pivot_value = _vec3(pivot, "pivot")
    rotation = _axis_angle_quaternion(axis, angle)
    entries: list[PoseEntry] = []
    for item in pose.data:
        relative = tuple(item.position[index] - pivot_value[index] for index in range(3))
        rotated = _rotate_vector(rotation, relative)
        position = cast(
            tuple[float, float, float],
            tuple(pivot_value[index] + rotated[index] for index in range(3)),
        )
        quaternion = _quat_multiply(rotation, item.quaternion)
        entries.append(
            PoseEntry(
                name=item.name,
                position=position,
                quaternion=quaternion,
            )
        )
    return _inline_like(pose, tuple(entries))


def materialize_joint_action(
    *,
    name: str,
    type: ActionType,
    robot: str,
    arm: str,
    targets: Mapping[str, float],
    relative: bool = False,
    baseline: Mapping[str, float] | None = None,
) -> ActionConfig:
    """Expand relative joint deltas into the canonical absolute map."""

    if type not in {
        ActionType.MOVE_TO_JOINT_STATE,
        ActionType.RESTORE_JOINT_STATE,
    }:
        raise CompatibilityImportError(
            "joint compatibility expansion supports move_to_joint_state or restore_joint_state"
        )
    if relative:
        if baseline is None:
            raise CompatibilityImportError("relative joint expansion requires an explicit baseline")
        unknown = set(targets) - set(baseline)
        if unknown:
            raise CompatibilityImportError(f"relative joint targets are absent from baseline: {sorted(unknown)}")
        if type is ActionType.MOVE_TO_JOINT_STATE:
            absolute = {joint: float(value) for joint, value in baseline.items()}
            for joint, delta in targets.items():
                absolute[joint] = float(baseline[joint]) + float(delta)
        else:
            absolute = {joint: float(baseline[joint]) + float(delta) for joint, delta in targets.items()}
    else:
        absolute = {joint: float(value) for joint, value in targets.items()}
    if type is ActionType.MOVE_TO_JOINT_STATE and baseline is not None and set(absolute) != set(baseline):
        raise CompatibilityImportError("move_to_joint_state expansion must produce the complete baseline joint set")
    motion_name = "move" if type is ActionType.MOVE_TO_JOINT_STATE else "restore"
    return ActionConfig(
        name=name,
        type=type,
        robot=robot,
        motion_list=(
            JointMotion(
                name=motion_name,
                kind=MotionKind.JOINTS,
                robot=robot,
                joints=absolute,
                solver_profile="default",
            ),
        ),
    )


def _object_frame_pose(
    *,
    object_name: str,
    link: str | None,
    entries: tuple[PoseEntry, ...],
) -> PoseConfig:
    return PoseConfig(
        source=PoseSource.INLINE,
        frame=PoseFrame.OBJECT_LINK if link is not None else PoseFrame.OBJECT,
        data=entries,
        object=object_name,
        link=link,
    )


def materialize_click_action(
    *,
    name: str,
    robot: str,
    arm: str,
    object_name: str,
    link: str | None,
    contact_position: Sequence[float],
    direction: Sequence[float],
    orientation_wxyz: Sequence[float],
    approach_distance: float,
    overtravel_distance: float,
    retreat_extra_distance: float,
    prepare_joints: Mapping[str, float],
    open_joints: Mapping[str, float] | None = None,
) -> ActionConfig:
    """Expand a compact click vector into approach, press, and retreat poses."""

    contact = _vec3(contact_position, "contact_position")
    unit = _unit(direction, "direction")
    approach = float(approach_distance)
    overtravel = float(overtravel_distance)
    extra = float(retreat_extra_distance)
    if min(approach, overtravel, extra) < 0.0:
        raise CompatibilityImportError("click distances must be non-negative")
    quaternion_values = tuple(float(item) for item in orientation_wxyz)
    if len(quaternion_values) != 4:
        raise CompatibilityImportError("orientation_wxyz must contain four numbers")
    quaternion = quaternion_values

    def point(candidate_name: str, offset: float) -> PoseConfig:
        position = cast(
            tuple[float, float, float],
            tuple(contact[index] + unit[index] * offset for index in range(3)),
        )
        return _object_frame_pose(
            object_name=object_name,
            link=link,
            entries=(
                PoseEntry(
                    name=candidate_name,
                    position=position,
                    quaternion=quaternion,
                ),
            ),
        )

    motions: list[MotionConfig] = [
        JointMotion(
            name="prepare",
            kind=MotionKind.JOINTS,
            robot=robot,
            joints=prepare_joints,
        ),
        PoseMotion(
            name="approach",
            kind=MotionKind.POSE,
            ee=arm,
            solver_profile="default",
            robot=robot,
            target=_target("approach", point("click", -approach)),
        ),
        PoseMotion(
            name="press",
            kind=MotionKind.POSE,
            ee=arm,
            solver_profile="default",
            robot=robot,
            target=_target("press", point("click", overtravel)),
        ),
        PoseMotion(
            name="retreat",
            kind=MotionKind.POSE,
            ee=arm,
            solver_profile="default",
            robot=robot,
            target=_target("retreat", point("click", -(approach + extra))),
        ),
    ]
    if open_joints is not None:
        motions.append(
            JointMotion(
                name="open",
                kind=MotionKind.JOINTS,
                robot=robot,
                joints=open_joints,
            )
        )
    return ActionConfig(
        name=name,
        type=ActionType.CLICK,
        robot=robot,
        motion_list=tuple(motions),
    )


def _bound_special(names: Sequence[str]) -> ActionSpecial:
    return ActionSpecial(pose_bindings=(PoseBinding(motions=tuple(names)),))


def materialize_twist_action(
    *,
    name: str,
    robot: str,
    arm: str,
    grasp_pose: PoseConfig,
    attachment_object: str,
    attachment_link: str | None,
    close_joints: Mapping[str, float],
    open_joints: Mapping[str, float],
    pivot: Sequence[float],
    axis: Sequence[float],
    angle: float,
    waypoint_count: int,
    pre_grasp_distance: float | None = None,
    retreat_pose: PoseConfig | None = None,
) -> ActionConfig:
    """Materialize compact twist geometry as contiguous explicit waypoints."""

    raise CompatibilityImportError(
        "compact twist expansion cannot preserve attachment ordering after attachment "
        "became an independent Action; author the twist and physical/curobo attachment "
        "Actions explicitly"
    )

    if waypoint_count < 1:
        raise CompatibilityImportError("waypoint_count must be >= 1")
    motions: list[MotionConfig] = []
    bound_names: list[str] = []
    if pre_grasp_distance is not None:
        motions.append(
            PoseMotion(
                name="pre_grasp",
                kind=MotionKind.POSE,
            ee=arm,
                solver_profile="default",
                robot=robot,
                target=_target(
                    "pre_grasp",
                    materialize_approach_pose(grasp_pose, pre_grasp_distance),
                ),
            )
        )
        bound_names.append("pre_grasp")
    motions.append(
        PoseMotion(
            name="grasp",
            kind=MotionKind.POSE,
            ee=arm,
            solver_profile="default",
            robot=robot,
            target=_target("grasp", grasp_pose),
        )
    )
    bound_names.append("grasp")
    motions.append(
        JointMotion(
            name="close",
            kind=MotionKind.JOINTS,
            robot=robot,
            joints=close_joints,
        )
    )
    for index in range(1, waypoint_count + 1):
        motion_name = f"twist_{index:03d}"
        motions.append(
            PoseMotion(
                name=motion_name,
                kind=MotionKind.POSE,
            ee=arm,
                solver_profile="default",
                robot=robot,
                target=_target(
                    motion_name,
                    materialize_arc_pose(
                        grasp_pose,
                        pivot=pivot,
                        axis=axis,
                        angle=float(angle) * index / waypoint_count,
                    ),
                ),
            )
        )
        bound_names.append(motion_name)
    motions.append(
        JointMotion(
            name="open",
            kind=MotionKind.JOINTS,
            robot=robot,
            joints=open_joints,
        )
    )
    if retreat_pose is not None:
        motions.append(
            PoseMotion(
                name="retreat",
                kind=MotionKind.POSE,
            ee=arm,
                solver_profile="default",
                robot=robot,
                target=_target("retreat", retreat_pose),
            )
        )
    return ActionConfig(
        name=name,
        type=ActionType.TWIST,
        robot=robot,
        motion_list=tuple(motions),
        special=_bound_special(bound_names),
    )


def materialize_pull_revolute_action(
    *,
    name: str,
    robot: str,
    arm: str,
    grasp_pose: PoseConfig,
    retreat_pose: PoseConfig,
    attachment_object: str,
    attachment_link: str | None,
    close_joints: Mapping[str, float],
    partial_open_joints: Mapping[str, float],
    open_joints: Mapping[str, float],
    pivot: Sequence[float],
    axis: Sequence[float],
    angle: float,
    waypoint_count: int,
    pre_grasp_distance: float | None = None,
) -> ActionConfig:
    """Materialize compact revolute pull geometry as explicit arc Motions."""

    raise CompatibilityImportError(
        "compact revolute-pull expansion cannot preserve attachment ordering after "
        "attachment became an independent Action; author the pull and physical/curobo "
        "attachment Actions explicitly"
    )

    if waypoint_count < 1:
        raise CompatibilityImportError("waypoint_count must be >= 1")
    motions: list[MotionConfig] = []
    bound_names: list[str] = []
    if pre_grasp_distance is not None:
        motions.append(
            PoseMotion(
                name="pre_grasp",
                kind=MotionKind.POSE,
            ee=arm,
                solver_profile="default",
                robot=robot,
                target=_target(
                    "pre_grasp",
                    materialize_approach_pose(grasp_pose, pre_grasp_distance),
                ),
            )
        )
        bound_names.append("pre_grasp")
    motions.append(
        PoseMotion(
            name="grasp",
            kind=MotionKind.POSE,
            ee=arm,
            solver_profile="default",
            robot=robot,
            target=_target("grasp", grasp_pose),
        )
    )
    bound_names.append("grasp")
    motions.append(
        JointMotion(
            name="close",
            kind=MotionKind.JOINTS,
            robot=robot,
            joints=close_joints,
        )
    )
    for index in range(1, waypoint_count + 1):
        motion_name = f"pull_arc_{index:03d}"
        motions.append(
            PoseMotion(
                name=motion_name,
                kind=MotionKind.POSE,
            ee=arm,
                solver_profile="default",
                robot=robot,
                target=_target(
                    motion_name,
                    materialize_arc_pose(
                        grasp_pose,
                        pivot=pivot,
                        axis=axis,
                        angle=float(angle) * index / waypoint_count,
                    ),
                ),
            )
        )
        bound_names.append(motion_name)
    motions.extend(
        (
            JointMotion(
                name="partial_open",
                kind=MotionKind.JOINTS,
                robot=robot,
                joints=partial_open_joints,
            ),
            PoseMotion(
                name="retreat",
                kind=MotionKind.POSE,
            ee=arm,
                solver_profile="default",
                robot=robot,
                target=_target("retreat", retreat_pose),
            ),
            JointMotion(
                name="open",
                kind=MotionKind.JOINTS,
                robot=robot,
                joints=open_joints,
            ),
        )
    )
    return ActionConfig(
        name=name,
        type=ActionType.PULL_REVOLUTE,
        robot=robot,
        motion_list=tuple(motions),
        special=_bound_special(bound_names),
    )
