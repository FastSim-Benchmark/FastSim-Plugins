"""Strict codecs for all canonical Motion variants."""

from __future__ import annotations

from dataclasses import asdict, fields

from fastsim_plugin_mission.task.config._validation import (
    as_enum,
    as_finite_float,
    as_mapping,
    as_non_empty_string,
    as_sequence,
    child_path,
    reject_unknown_fields,
    require_fields,
)
from fastsim_plugin_mission.task.effects import (
    decode_visual_fill_effect,
    encode_visual_fill_effect,
)
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions.axis_hold import decode_axis_hold, encode_axis_hold
from fastsim_plugin_mission.task.motions.models import (
    AttachmentOperation,
    CuroboAttachmentMotion,
    DoorContact,
    FluidMotion,
    JointMotion,
    MotionConfig,
    MotionKind,
    NavigationMotion,
    NavigationPose,
    PhysicalAttachmentMotion,
    PoseMotion,
    PosePathMotion,
    RevoluteDoorMotion,
    RevoluteDoorTarget,
)
from fastsim_plugin_mission.task.pose.codec import decode_target, encode_target


def _decode_joints(value: object, path: str) -> dict[str, float]:
    mapping = as_mapping(value, path)
    if not mapping:
        raise ConfigurationError(path, "must not be empty")
    result: dict[str, float] = {}
    for joint_name, target in mapping.items():
        as_non_empty_string(joint_name, path)
        result[joint_name] = as_finite_float(target, child_path(path, joint_name))
    return result


def _decode_navigation_pose(value: object, path: str) -> NavigationPose:
    mapping = as_mapping(value, path)
    reject_unknown_fields(mapping, {"x", "y", "yaw"}, path)
    require_fields(mapping, {"x", "y", "yaw"}, path)
    return NavigationPose(
        x=as_finite_float(mapping["x"], child_path(path, "x")),
        y=as_finite_float(mapping["y"], child_path(path, "y")),
        yaw=as_finite_float(mapping["yaw"], child_path(path, "yaw")),
    )


def _decode_door_target(value: object, path: str) -> RevoluteDoorTarget:
    mapping = as_mapping(value, path)
    reject_unknown_fields(mapping, {field.name for field in fields(RevoluteDoorTarget)}, path)
    require_fields(mapping, {"object", "joint", "target_angle_rad"}, path)
    return RevoluteDoorTarget(
        object=as_non_empty_string(mapping["object"], child_path(path, "object")),
        joint=as_non_empty_string(mapping["joint"], child_path(path, "joint")),
        target_angle_rad=as_finite_float(mapping["target_angle_rad"], child_path(path, "target_angle_rad")),
    )



def _decode_door_contact(value: object, path: str) -> DoorContact:
    mapping = as_mapping(value, path)
    allowed = {field.name for field in fields(DoorContact)}
    reject_unknown_fields(mapping, allowed, path)
    require_fields(mapping, allowed, path)
    return DoorContact(
        geometry=as_non_empty_string(mapping["geometry"], child_path(path, "geometry")),
        robot_frames=tuple(
            as_non_empty_string(item, child_path(child_path(path, "robot_frames"), index))
            for index, item in enumerate(as_sequence(mapping["robot_frames"], child_path(path, "robot_frames")))
        ),
    )



def decode_motion(value: object, path: str) -> MotionConfig:
    mapping = as_mapping(value, path)
    require_fields(mapping, {"name", "kind"}, path)
    name = as_non_empty_string(mapping["name"], child_path(path, "name"))
    motion_kind = as_enum(mapping["kind"], MotionKind, child_path(path, "kind"))
    solver_profile = None
    if "solver_profile" in mapping:
        solver_profile = as_non_empty_string(mapping["solver_profile"], child_path(path, "solver_profile"))

    try:
        if motion_kind is MotionKind.REVOLUTE_DOOR:
            allowed = {field.name for field in fields(RevoluteDoorMotion)}
            required = {"name", "kind", "arm", "solver_profile", "door", "contact"}
            reject_unknown_fields(mapping, allowed, path)
            require_fields(mapping, required, path)
            secondary = None
            if "secondary_ee" in mapping:
                assist_path = child_path(path, "secondary_ee")
                secondary = decode_target(mapping["secondary_ee"], assist_path)
            assert solver_profile is not None
            return RevoluteDoorMotion(
                name=name,
                kind=motion_kind,
                arm=as_non_empty_string(mapping["arm"], child_path(path, "arm")),
                solver_profile=solver_profile,
                door=_decode_door_target(mapping["door"], child_path(path, "door")),
                contact=_decode_door_contact(mapping["contact"], child_path(path, "contact")),
                secondary_ee=secondary,
            )
        if motion_kind is MotionKind.POSE_PATH:
            optional = {
                "position_tolerance_m", "orientation_tolerance_rad",
                "terminal_joint_velocity_tolerance", "max_steps",
            }
            required = {"name", "kind", "arm", "target", "solver_profile"}
            reject_unknown_fields(mapping, required | optional, path)
            require_fields(mapping, required, path)
            assert solver_profile is not None
            max_steps = mapping.get("max_steps", 1000)
            if type(max_steps) is not int:
                raise ConfigurationError(child_path(path, "max_steps"), "must be an integer")
            return PosePathMotion(
                name=name, kind=motion_kind,
                arm=as_non_empty_string(mapping["arm"], child_path(path, "arm")),
                target=decode_target(mapping["target"], child_path(path, "target")),
                solver_profile=solver_profile,
                position_tolerance_m=as_finite_float(
                    mapping.get("position_tolerance_m", 0.005), child_path(path, "position_tolerance_m"),
                ),
                orientation_tolerance_rad=as_finite_float(
                    mapping.get("orientation_tolerance_rad", 0.05), child_path(path, "orientation_tolerance_rad"),
                ),
                terminal_joint_velocity_tolerance=as_finite_float(
                    mapping.get("terminal_joint_velocity_tolerance", 0.01),
                    child_path(path, "terminal_joint_velocity_tolerance"),
                ),
                max_steps=max_steps,
            )
        if motion_kind is MotionKind.POSE:
            reject_unknown_fields(
                mapping,
                {"name", "kind", "arm", "target", "solver_profile", "hold_axis"},
                path,
            )
            require_fields(mapping, {"name", "kind", "arm", "target"}, path)
            return PoseMotion(
                name=name,
                kind=motion_kind,
                arm=as_non_empty_string(mapping["arm"], child_path(path, "arm")),
                target=decode_target(mapping["target"], child_path(path, "target")),
                solver_profile=solver_profile,
                hold_axis=(
                    decode_axis_hold(mapping["hold_axis"], child_path(path, "hold_axis"))
                    if "hold_axis" in mapping
                    else None
                ),
            )
        if motion_kind is MotionKind.JOINTS:
            reject_unknown_fields(
                mapping,
                {"name", "kind", "arm", "joints", "solver_profile", "hold_axis"},
                path,
            )
            require_fields(mapping, {"name", "kind", "arm", "joints"}, path)
            return JointMotion(
                name=name,
                kind=motion_kind,
                arm=as_non_empty_string(mapping["arm"], child_path(path, "arm")),
                joints=_decode_joints(mapping["joints"], child_path(path, "joints")),
                solver_profile=solver_profile,
                hold_axis=(
                    decode_axis_hold(mapping["hold_axis"], child_path(path, "hold_axis"))
                    if "hold_axis" in mapping
                    else None
                ),
            )
        if motion_kind is MotionKind.FLUID:
            effect_mapping = {key: item for key, item in mapping.items() if key not in {"name", "kind"}}
            return FluidMotion(
                name=name,
                kind=motion_kind,
                effect=decode_visual_fill_effect(effect_mapping, path),
            )
        if motion_kind in {
            MotionKind.PHYSICAL_ATTACHMENT,
            MotionKind.CUROBO_ATTACHMENT,
        }:
            allowed = {"name", "kind", "operation", "object"}
            if motion_kind is MotionKind.PHYSICAL_ATTACHMENT:
                allowed.update({"arm", "link"})
            else:
                allowed.add("solver_profile")
            reject_unknown_fields(mapping, allowed, path)
            required = {"name", "kind", "operation", "object"}
            required.add("arm" if motion_kind is MotionKind.PHYSICAL_ATTACHMENT else "solver_profile")
            require_fields(mapping, required, path)
            operation = as_enum(
                mapping["operation"],
                AttachmentOperation,
                child_path(path, "operation"),
            )
            link = as_non_empty_string(mapping["link"], child_path(path, "link")) if "link" in mapping else None
            object_name = as_non_empty_string(mapping["object"], child_path(path, "object"))
            if motion_kind is MotionKind.PHYSICAL_ATTACHMENT:
                return PhysicalAttachmentMotion(
                    name=name,
                    kind=motion_kind,
                    arm=as_non_empty_string(mapping["arm"], child_path(path, "arm")),
                    operation=operation,
                    object=object_name,
                    link=link,
                )
            assert solver_profile is not None
            return CuroboAttachmentMotion(
                name=name,
                kind=motion_kind,
                solver_profile=solver_profile,
                operation=operation,
                object=object_name,
            )
        reject_unknown_fields(mapping, {"name", "kind", "pose", "solver_profile"}, path)
        require_fields(mapping, {"name", "kind", "pose"}, path)
        return NavigationMotion(
            name=name,
            kind=motion_kind,
            pose=_decode_navigation_pose(mapping["pose"], child_path(path, "pose")),
            solver_profile=solver_profile,
        )
    except (TypeError, ValueError) as error:
        if isinstance(error, ConfigurationError):
            raise
        raise ConfigurationError(path, str(error)) from error


def decode_motion_slot(name: str, value: object, path: str) -> MotionConfig:
    """Decode a Motion whose canonical name is supplied by its mapping key."""

    mapping = as_mapping(value, path)
    if "name" in mapping:
        raise ConfigurationError(
            path,
            "unknown field(s): 'name'; the enclosing motions key is the Motion name",
        )
    expanded: dict[str, object] = {"name": name}
    expanded.update(mapping)
    return decode_motion(expanded, path)


def encode_motion(value: MotionConfig) -> dict[str, object]:
    if isinstance(value, RevoluteDoorMotion):
        door = asdict(value)
        door["kind"] = value.kind.value
        if value.secondary_ee is None:
            del door["secondary_ee"]
        else:
            door["secondary_ee"] = encode_target(value.secondary_ee)
        return door
    if isinstance(value, (PoseMotion, PosePathMotion)):
        result: dict[str, object] = {
            "name": value.name,
            "kind": value.kind.value,
            "arm": value.arm,
            "target": encode_target(value.target),
        }
        if isinstance(value, PosePathMotion):
            result.update(
                position_tolerance_m=value.position_tolerance_m,
                orientation_tolerance_rad=value.orientation_tolerance_rad,
                terminal_joint_velocity_tolerance=value.terminal_joint_velocity_tolerance,
                max_steps=value.max_steps,
            )
    elif isinstance(value, JointMotion):
        result = {
            "name": value.name,
            "kind": value.kind.value,
            "arm": value.arm,
            "joints": dict(value.joints),
        }
    elif isinstance(value, NavigationMotion):
        result = {
            "name": value.name,
            "kind": value.kind.value,
            "pose": {
                "x": value.pose.x,
                "y": value.pose.y,
                "yaw": value.pose.yaw,
            },
        }
    elif isinstance(value, FluidMotion):
        result = {
            "name": value.name,
            "kind": value.kind.value,
            **encode_visual_fill_effect(value.effect),
        }
    elif isinstance(value, (PhysicalAttachmentMotion, CuroboAttachmentMotion)):
        result = {
            "name": value.name,
            "kind": value.kind.value,
            "operation": value.operation.value,
            "object": value.object,
        }
        if isinstance(value, PhysicalAttachmentMotion):
            result["arm"] = value.arm
        if isinstance(value, PhysicalAttachmentMotion) and value.link is not None:
            result["link"] = value.link
    else:
        raise TypeError(f"unsupported Motion DTO: {type(value).__name__}")
    if isinstance(value, (PoseMotion, JointMotion)) and value.hold_axis is not None:
        result["hold_axis"] = encode_axis_hold(value.hold_axis)
    solver_profile = getattr(value, "solver_profile", None)
    if solver_profile is not None:
        result["solver_profile"] = solver_profile
    return result


def encode_motion_slot(value: MotionConfig) -> dict[str, object]:
    """Encode a Motion body without repeating its enclosing mapping key."""

    result = encode_motion(value)
    del result["name"]
    return result
