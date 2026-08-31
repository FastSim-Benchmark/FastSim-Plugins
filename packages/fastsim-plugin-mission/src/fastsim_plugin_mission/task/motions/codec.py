"""Strict codecs for all canonical Motion variants."""

from __future__ import annotations

from fastsim_plugin_mission.task.config._validation import (
    as_enum,
    as_finite_float,
    as_mapping,
    as_non_empty_string,
    child_path,
    reject_unknown_fields,
    require_fields,
)
from fastsim_plugin_mission.task.effects import (
    decode_visual_fill_effect,
    encode_visual_fill_effect,
)
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions.models import (
    AttachmentConfig,
    AttachmentOperation,
    FluidMotion,
    JointMotion,
    MotionConfig,
    MotionKind,
    NavigationMotion,
    NavigationPose,
    PoseMotion,
)
from fastsim_plugin_mission.task.pose.codec import decode_pose, encode_pose


def decode_attachment(value: object, path: str) -> AttachmentConfig:
    mapping = as_mapping(value, path)
    reject_unknown_fields(mapping, {"operation", "object", "link"}, path)
    require_fields(mapping, {"operation", "object"}, path)
    link = None
    if "link" in mapping:
        link = as_non_empty_string(mapping["link"], child_path(path, "link"))
    return AttachmentConfig(
        operation=as_enum(
            mapping["operation"], AttachmentOperation, child_path(path, "operation")
        ),
        object=as_non_empty_string(mapping["object"], child_path(path, "object")),
        link=link,
    )


def encode_attachment(value: AttachmentConfig) -> dict[str, object]:
    result: dict[str, object] = {
        "operation": value.operation.value,
        "object": value.object,
    }
    if value.link is not None:
        result["link"] = value.link
    return result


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


def decode_motion(value: object, path: str) -> MotionConfig:
    mapping = as_mapping(value, path)
    require_fields(mapping, {"name", "kind"}, path)
    name = as_non_empty_string(mapping["name"], child_path(path, "name"))
    motion_kind = as_enum(mapping["kind"], MotionKind, child_path(path, "kind"))
    attachment = None
    if "attachment" in mapping:
        attachment = decode_attachment(
            mapping["attachment"], child_path(path, "attachment")
        )
    solver_profile = None
    if "solver_profile" in mapping:
        solver_profile = as_non_empty_string(
            mapping["solver_profile"], child_path(path, "solver_profile")
        )

    try:
        if motion_kind is MotionKind.POSE:
            reject_unknown_fields(
                mapping,
                {"name", "kind", "arm", "pose", "solver_profile", "attachment"},
                path,
            )
            require_fields(mapping, {"name", "kind", "arm", "pose"}, path)
            return PoseMotion(
                name=name,
                kind=motion_kind,
                arm=as_non_empty_string(mapping["arm"], child_path(path, "arm")),
                pose=decode_pose(mapping["pose"], child_path(path, "pose")),
                solver_profile=solver_profile,
                attachment=attachment,
            )
        if motion_kind is MotionKind.JOINTS:
            reject_unknown_fields(
                mapping,
                {"name", "kind", "arm", "joints", "solver_profile", "attachment"},
                path,
            )
            require_fields(mapping, {"name", "kind", "arm", "joints"}, path)
            return JointMotion(
                name=name,
                kind=motion_kind,
                arm=as_non_empty_string(mapping["arm"], child_path(path, "arm")),
                joints=_decode_joints(mapping["joints"], child_path(path, "joints")),
                solver_profile=solver_profile,
                attachment=attachment,
            )
        if motion_kind is MotionKind.FLUID:
            effect_mapping = {key: item for key, item in mapping.items() if key not in {"name", "kind"}}
            return FluidMotion(
                name=name,
                kind=motion_kind,
                effect=decode_visual_fill_effect(effect_mapping, path),
            )
        reject_unknown_fields(
            mapping, {"name", "kind", "pose", "solver_profile", "attachment"}, path
        )
        require_fields(mapping, {"name", "kind", "pose"}, path)
        return NavigationMotion(
            name=name,
            kind=motion_kind,
            pose=_decode_navigation_pose(mapping["pose"], child_path(path, "pose")),
            solver_profile=solver_profile,
            attachment=attachment,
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
    if isinstance(value, PoseMotion):
        result: dict[str, object] = {
            "name": value.name,
            "kind": value.kind.value,
            "arm": value.arm,
            "pose": encode_pose(value.pose),
        }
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
    else:
        raise TypeError(f"unsupported Motion DTO: {type(value).__name__}")
    if value.solver_profile is not None:
        result["solver_profile"] = value.solver_profile
    if value.attachment is not None:
        result["attachment"] = encode_attachment(value.attachment)
    return result


def encode_motion_slot(value: MotionConfig) -> dict[str, object]:
    """Encode a Motion body without repeating its enclosing mapping key."""

    result = encode_motion(value)
    del result["name"]
    return result
