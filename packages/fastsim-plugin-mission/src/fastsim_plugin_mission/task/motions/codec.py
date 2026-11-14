"""Strict codecs for all canonical Motion variants."""

from __future__ import annotations

from dataclasses import asdict, fields, replace

from fastsim_plugin_mission.task.config._validation import (
    as_bool,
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
from fastsim_plugin_mission.task.goals import (
    decode_joint_goalset,
    decode_planar_goalset,
    encode_joint_goalset,
    encode_planar_goalset,
)
from fastsim_plugin_mission.task.motions.axis_hold import decode_axis_hold, encode_axis_hold
from fastsim_plugin_mission.task.motions.constraints import MotionConstraints
from fastsim_plugin_mission.task.motions.contact_exit_config import decode_contact_exit, encode_contact_exit
from fastsim_plugin_mission.task.motions.models import (
    AttachmentOperation,
    CuroboAttachmentMotion,
    DoorContact,
    DoorHandoff,
    FluidMotion,
    JointMotion,
    MotionConfig,
    MotionKind,
    MultiPoseMotion,
    NavigationMotion,
    NavigationPose,
    PhysicalAttachmentMotion,
    PoseMotion,
    RevoluteDoorMotion,
    RevoluteDoorTarget,
)
from fastsim_plugin_mission.task.motions.transition import JointTransition
from fastsim_plugin_mission.task.pose.codec import decode_target, encode_target


def _decode_joints(value: object, path: str, *, allow_empty: bool = False) -> dict[str, float]:
    mapping = as_mapping(value, path)
    if not mapping and not allow_empty:
        raise ConfigurationError(path, "must not be empty")
    result: dict[str, float] = {}
    for joint_name, target in mapping.items():
        as_non_empty_string(joint_name, path)
        result[joint_name] = as_finite_float(target, child_path(path, joint_name))
    return result


def _decode_transition(value: object, path: str) -> JointTransition:
    mapping = as_mapping(value, path)
    reject_unknown_fields(mapping, {"via", "timeout_s", "try_direct"}, path)
    require_fields(mapping, {"via"}, path)
    direct = mapping.get("try_direct", True)
    if type(direct) is not bool:
        raise ConfigurationError(path, "transition.try_direct must be boolean")
    return JointTransition(
        via=tuple(_decode_joints(item, f"{path}.via[{index}]")
                  for index, item in enumerate(as_sequence(mapping["via"], f"{path}.via"))),
        timeout_s=as_finite_float(mapping.get("timeout_s", 30.0), f"{path}.timeout_s"),
        try_direct=direct,
    )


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
    require_fields(mapping, {"geometry", "robot_frames"}, path)
    return DoorContact(
        geometry=as_non_empty_string(mapping["geometry"], child_path(path, "geometry")),
        mode=as_non_empty_string(mapping.get("mode", "grasp"), child_path(path, "mode")),
        robot_frames=tuple(
            as_non_empty_string(item, child_path(child_path(path, "robot_frames"), index))
            for index, item in enumerate(as_sequence(mapping["robot_frames"], child_path(path, "robot_frames")))
        ),
    )


def _decode_handoff(value: object, path: str) -> DoorHandoff:
    mapping = as_mapping(value, path)
    keys = {field.name for field in fields(DoorHandoff)}
    reject_unknown_fields(mapping, keys, path)
    require_fields(mapping, keys - {"order"}, path)
    return DoorHandoff(**{key: as_non_empty_string(value, child_path(path, key))
                          for key, value in mapping.items()})


def decode_motion(value: object, path: str) -> MotionConfig:
    raw = dict(as_mapping(value, path))
    constraints = raw.pop("constraints", None)
    motion = _decode_motion(raw, path)
    if "constraints" in as_mapping(value, path):
        if not isinstance(motion, (PoseMotion, MultiPoseMotion, JointMotion, NavigationMotion, RevoluteDoorMotion)):
            raise ConfigurationError(path, "constraints require a solver-driven Motion")
        try:
            motion = replace(motion, constraints=MotionConstraints(as_mapping(constraints, f"{path}.constraints")))
        except (TypeError, ValueError) as error:
            raise ConfigurationError(path, str(error)) from error
    return motion


def _decode_motion(value: object, path: str) -> MotionConfig:
    mapping = as_mapping(value, path)
    require_fields(mapping, {"name", "kind", "robot"}, path)
    name = as_non_empty_string(mapping["name"], child_path(path, "name"))
    if mapping["kind"] == "posture":
        raise ConfigurationError(
            path, "kind posture was removed; migrate to kind joints with goalset and joint constraints",
        )
    if "arm" in mapping or "actor" in mapping:
        raise ConfigurationError(path, "actor/arm bindings were removed; specify robot, solver_profile and goal EE")
    robot = as_non_empty_string(mapping["robot"], child_path(path, "robot"))
    motion_kind = as_enum(mapping["kind"], MotionKind, child_path(path, "kind"))
    solver_profile = None
    if "solver_profile" in mapping:
        solver_profile = as_non_empty_string(mapping["solver_profile"], child_path(path, "solver_profile"))

    try:
        if motion_kind is MotionKind.MULTI_POSE:
            reject_unknown_fields(mapping, {"name", "kind", "robot", "targets", "solver_profile"}, path)
            require_fields(mapping, {"name", "kind", "robot", "targets", "solver_profile"}, path)
            targets = as_mapping(mapping["targets"], child_path(path, "targets"))
            assert solver_profile is not None
            return MultiPoseMotion(
                name=name,
                kind=motion_kind,
                robot=robot,
                targets={ee: decode_target(target, child_path(child_path(path, "targets"), ee))
                         for ee, target in targets.items()},
                solver_profile=solver_profile,
            )
        if motion_kind is MotionKind.REVOLUTE_DOOR:
            allowed = {field.name for field in fields(RevoluteDoorMotion)} - {"secondary_frame"}
            required = {"name", "kind", "robot", "solver_profile", "ee", "door", "contact"}
            reject_unknown_fields(mapping, allowed, path)
            require_fields(mapping, required, path)
            secondary = None
            secondary_frame = None
            if "secondary_ee" in mapping:
                assist_path = child_path(path, "secondary_ee")
                assist = as_mapping(mapping["secondary_ee"], assist_path)
                reject_unknown_fields(assist, {"ee", "target"}, assist_path)
                require_fields(assist, {"ee", "target"}, assist_path)
                secondary_frame = as_non_empty_string(assist["ee"], child_path(assist_path, "ee"))
                secondary = decode_target(assist["target"], child_path(assist_path, "target"))
            assert solver_profile is not None
            return RevoluteDoorMotion(
                name=name,
                kind=motion_kind,
                robot=robot,
                solver_profile=solver_profile,
                execution_mode=as_non_empty_string(
                    mapping.get("execution_mode", "solver_default"), child_path(path, "execution_mode"),
                ),
                push_retreat_distance_m=as_finite_float(
                    mapping.get("push_retreat_distance_m", 0.0), child_path(path, "push_retreat_distance_m"),
                ),
                robot_collision_exempt_objects=tuple(as_sequence(
                    mapping.get("robot_collision_exempt_objects", []),
                    child_path(path, "robot_collision_exempt_objects"),
                )),
                free_joints=tuple(as_non_empty_string(n, child_path(path, "free_joints")) for n in
                                  as_sequence(mapping.get("free_joints", []), child_path(path, "free_joints"))),
                unspecified_joints=as_non_empty_string(mapping.get("unspecified_joints", "hold_current"),
                                                       child_path(path, "unspecified_joints")),
                door=_decode_door_target(mapping["door"], child_path(path, "door")),
                contact=_decode_door_contact(mapping["contact"], child_path(path, "contact")),
                secondary_ee=secondary,
                secondary_frame=secondary_frame,
                ee=as_non_empty_string(mapping["ee"], child_path(path, "ee")),
                handoff=_decode_handoff(mapping["handoff"], child_path(path, "handoff"))
                if "handoff" in mapping else None,
                active_hand_speed_rad_s=as_finite_float(
                    mapping["active_hand_speed_rad_s"], child_path(path, "active_hand_speed_rad_s"),
                ) if "active_hand_speed_rad_s" in mapping else None,
            )
        if motion_kind is MotionKind.POSE:
            reject_unknown_fields(
                mapping,
                {"name", "kind", "robot", "ee", "target", "solver_profile", "hold_axis", "grasp_object",
                 "allow_boundary_collision", "withdrawal", "stationary_contact_links", "contact_exit"},
                path,
            )
            require_fields(mapping, {"name", "kind", "robot", "ee", "target"}, path)
            return PoseMotion(
                contact_exit=decode_contact_exit(mapping["contact_exit"], child_path(path, "contact_exit"))
                if "contact_exit" in mapping else None,
                stationary_contact_links=tuple(
                    as_non_empty_string(item, child_path(path, "stationary_contact_links"))
                    for item in as_sequence(mapping.get("stationary_contact_links", []),
                                            child_path(path, "stationary_contact_links"))
                ),
                withdrawal=as_bool(mapping.get("withdrawal", False), f"{path}.withdrawal"),
                name=name,
                kind=motion_kind,
                robot=robot,
                target=decode_target(mapping["target"], child_path(path, "target")),
                ee=as_non_empty_string(mapping["ee"], child_path(path, "ee")),
                solver_profile=solver_profile,
                allow_boundary_collision=as_non_empty_string(
                    mapping.get("allow_boundary_collision", "none"), child_path(path, "allow_boundary_collision")
                ),
                grasp_object=(
                    as_non_empty_string(mapping["grasp_object"], child_path(path, "grasp_object"))
                    if "grasp_object" in mapping
                    else None
                ),
                hold_axis=(
                    decode_axis_hold(mapping["hold_axis"], child_path(path, "hold_axis"))
                    if "hold_axis" in mapping
                    else None
                ),
            )
        if motion_kind is MotionKind.JOINTS:
            reject_unknown_fields(
                mapping,
                {
                    "name",
                    "kind",
                    "robot",
                    "joints",
                    "completion",
                    "transition",
                    "withdrawal",
                    "solver_profile",
                    "hold_axis",
                    "allow_boundary_collision",
                    "goalset",
                    "free_joints",
                    "unspecified_joints",
                    "tolerance",
                    "max_initial_penetration",
                    "contact_scope",
                },
                path,
            )
            require_fields(
                mapping, {"name", "kind", "robot"} | ({"joints"} if "goalset" not in mapping else set()), path
            )
            return JointMotion(
                withdrawal=as_bool(mapping.get("withdrawal", False), f"{path}.withdrawal"),
                transition=_decode_transition(mapping["transition"], f"{path}.transition")
                if "transition" in mapping else None,
                completion=as_non_empty_string(
                    mapping.get("completion", "controller_done"), child_path(path, "completion")
                ),
                name=name,
                kind=motion_kind,
                robot=robot,
                joints=_decode_joints(
                    mapping.get("joints", {}), child_path(path, "joints"), allow_empty="goalset" in mapping
                ),
                goalset=decode_joint_goalset(mapping["goalset"]) if "goalset" in mapping else None,
                tolerance=as_finite_float(mapping.get("tolerance", 1.0e-5), child_path(path, "tolerance")),
                max_initial_penetration=as_finite_float(mapping.get("max_initial_penetration", 0.002),
                                                       child_path(path, "max_initial_penetration")),
                contact_scope=as_non_empty_string(mapping.get("contact_scope", "robot"),
                                                  child_path(path, "contact_scope")),
                free_joints=tuple(as_non_empty_string(n, child_path(path, "free_joints")) for n in
                                  as_sequence(mapping.get("free_joints", []), child_path(path, "free_joints"))),
                unspecified_joints=as_non_empty_string(mapping.get("unspecified_joints", "hold_current"),
                                                       child_path(path, "unspecified_joints")),
                solver_profile=solver_profile,
                allow_boundary_collision=as_non_empty_string(
                    mapping.get("allow_boundary_collision", "none"), child_path(path, "allow_boundary_collision")
                ),
                hold_axis=(
                    decode_axis_hold(mapping["hold_axis"], child_path(path, "hold_axis"))
                    if "hold_axis" in mapping
                    else None
                ),
            )
        if motion_kind is MotionKind.FLUID:
            effect_mapping = {key: item for key, item in mapping.items() if key not in {"name", "kind", "robot"}}
            return FluidMotion(
                name=name,
                kind=motion_kind,
                effect=decode_visual_fill_effect(effect_mapping, path),
                robot=robot,
            )
        if motion_kind in {
            MotionKind.PHYSICAL_ATTACHMENT,
            MotionKind.CUROBO_ATTACHMENT,
        }:
            allowed = {"name", "kind", "robot", "operation", "object"}
            if motion_kind is MotionKind.PHYSICAL_ATTACHMENT:
                allowed.update({"robot", "link"})
            else:
                allowed.update({"solver_profile", "link"})
            reject_unknown_fields(mapping, allowed, path)
            required = {"name", "kind", "operation", "object"}
            required.add("robot" if motion_kind is MotionKind.PHYSICAL_ATTACHMENT else "solver_profile")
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
                    robot=robot,
                    operation=operation,
                    object=object_name,
                    link=link,
                )
            assert solver_profile is not None
            return CuroboAttachmentMotion(
                name=name,
                kind=motion_kind,
                solver_profile=solver_profile,
                robot=robot,
                operation=operation,
                object=object_name,
                link=link,
            )
        reject_unknown_fields(mapping, {"name", "kind", "robot", "pose", "goalset", "solver_profile",
                                        "free_joints", "unspecified_joints", "entry_recovery"}, path)
        require_fields(mapping, {"name", "kind"} | ({"pose"} if "goalset" not in mapping else set()), path)
        from .navigation_entry import decode_entry_recovery

        navigation_goals = decode_planar_goalset(mapping["goalset"]) if "goalset" in mapping else None
        if "pose" in mapping:
            navigation_pose = _decode_navigation_pose(mapping["pose"], child_path(path, "pose"))
        else:
            assert navigation_goals is not None
            navigation_pose = navigation_goals.values()[0]
        return NavigationMotion(
            name=name,
            kind=motion_kind,
            pose=navigation_pose,
            robot=robot,
            free_joints=tuple(as_non_empty_string(n, child_path(path, "free_joints")) for n in
                              as_sequence(mapping.get("free_joints", []), child_path(path, "free_joints"))),
            unspecified_joints=as_non_empty_string(mapping.get("unspecified_joints", "hold_current"),
                                                   child_path(path, "unspecified_joints")),
            solver_profile=solver_profile,
            goalset=navigation_goals,
            entry_recovery=decode_entry_recovery(mapping["entry_recovery"]) if "entry_recovery" in mapping else None,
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
        door = asdict(replace(value, constraints=None))
        del door["constraints"]
        if value.execution_mode == "solver_default":
            del door["execution_mode"]
        if value.push_retreat_distance_m == 0:
            del door["push_retreat_distance_m"]
        if value.constraints is not None:
            door["constraints"] = value.constraints.to_dict()
        door["kind"] = value.kind.value
        if value.contact.mode == "grasp":
            del door["contact"]["mode"]
        del door["secondary_frame"]
        if not value.free_joints:
            del door["free_joints"]
        else:
            door["free_joints"] = list(value.free_joints)
        if value.unspecified_joints == "hold_current":
            del door["unspecified_joints"]
        if value.handoff is None:
            del door["handoff"]
        elif value.handoff.order == "support_then_release":
            del door["handoff"]["order"]
        if value.active_hand_speed_rad_s is None:
            del door["active_hand_speed_rad_s"]
        if value.robot_collision_exempt_objects:
            door["robot_collision_exempt_objects"] = list(value.robot_collision_exempt_objects)
        else:
            del door["robot_collision_exempt_objects"]
        if value.secondary_ee is None:
            del door["secondary_ee"]
        else:
            door["secondary_ee"] = {"ee": value.secondary_frame, "target": encode_target(value.secondary_ee)}
        return door
    if isinstance(value, MultiPoseMotion):
        result: dict[str, object] = {
            "name": value.name,
            "kind": value.kind.value,
            "robot": value.robot,
            "targets": {ee: encode_target(target) for ee, target in value.targets.items()},
        }
    elif isinstance(value, PoseMotion):
        result = {
            "name": value.name,
            "kind": value.kind.value,
            "robot": value.robot,
            "target": encode_target(value.target),
            "ee": value.ee,
        }
        if value.grasp_object is not None:
            result["grasp_object"] = value.grasp_object
        if value.contact_exit is not None:
            result["contact_exit"] = encode_contact_exit(value.contact_exit)
    elif isinstance(value, JointMotion):
        result = {
            "name": value.name,
            "kind": value.kind.value,
            "robot": value.robot,
            "joints": dict(value.joints),
        }
        if value.completion != "controller_done":
            result["completion"] = value.completion
        if value.transition is not None:
            result["transition"] = value.transition.to_dict()
        if value.free_joints:
            result["free_joints"] = list(value.free_joints)
        if value.unspecified_joints != "hold_current":
            result["unspecified_joints"] = value.unspecified_joints
        if value.goalset is not None:
            result["goalset"] = encode_joint_goalset(value.goalset)
        for key, default in (("tolerance", 1.0e-5), ("max_initial_penetration", 0.002), ("contact_scope", "robot")):
            if getattr(value, key) != default:
                result[key] = getattr(value, key)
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
        if value.free_joints:
            result["free_joints"] = list(value.free_joints)
        if value.unspecified_joints != "hold_current":
            result["unspecified_joints"] = value.unspecified_joints
        if value.goalset is not None:
            result["goalset"] = encode_planar_goalset(value.goalset)
        if value.entry_recovery is not None:
            result["entry_recovery"] = value.entry_recovery.to_dict()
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
            result["robot"] = value.robot
        if value.link is not None:
            result["link"] = value.link
    else:
        raise TypeError(f"unsupported Motion DTO: {type(value).__name__}")
    if isinstance(value, (PoseMotion, JointMotion)) and value.withdrawal:
        result["withdrawal"] = True
    if isinstance(value, PoseMotion) and value.stationary_contact_links:
        result["stationary_contact_links"] = list(value.stationary_contact_links)
    if isinstance(value, (PoseMotion, JointMotion)) and value.hold_axis is not None:
        result["hold_axis"] = encode_axis_hold(value.hold_axis)
    if isinstance(value, (PoseMotion, JointMotion)) and value.allow_boundary_collision != "none":
        result["allow_boundary_collision"] = value.allow_boundary_collision
    constraints = getattr(value, "constraints", None)
    if constraints is not None:
        result["constraints"] = constraints.to_dict()
    result["robot"] = value.robot
    solver_profile = getattr(value, "solver_profile", None)
    if solver_profile is not None:
        result["solver_profile"] = solver_profile
    return result


def encode_motion_slot(value: MotionConfig) -> dict[str, object]:
    """Encode a Motion body without repeating its enclosing mapping key."""

    result = encode_motion(value)
    del result["name"]
    return result
