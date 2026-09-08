"""Compile minimal Action goals into existing, ordered Motion values.

This module owns no simulator, solver, control handle, or execution loop. Actor
bindings describe reusable hardware facts; Action bodies describe this invocation.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import replace

from fastsim_plugin_mission.task.actions.special import ActionSpecial, PoseBinding, decode_special
from fastsim_plugin_mission.task.config._validation import (
    as_finite_float,
    as_mapping,
    as_non_empty_string,
    as_sequence,
    reject_unknown_fields,
    require_fields,
)
from fastsim_plugin_mission.task.config.enums import ActionType
from fastsim_plugin_mission.task.config.models import ActionConfig
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions.codec import decode_motion, decode_motion_slot
from fastsim_plugin_mission.task.motions.models import (
    JointMotion,
    MotionConfig,
    MotionKind,
    NavigationMotion,
    NavigationPose,
    PoseMotion,
)
from fastsim_plugin_mission.task.pose.codec import decode_target
from fastsim_plugin_mission.task.pose.models import PoseTarget, PoseTrans

ACTION_FIELDS: Mapping[str, frozenset[str]] = {
    "move": frozenset({"pose"}),
    "navigate": frozenset({"position"}),
    "move_to_joint_state": frozenset({"joints"}),
    "pick": frozenset({"pose"}),
    "place": frozenset({"pose"}),
    "pick_and_place": frozenset({"pick_pose", "place_pose"}),
    "revolute": frozenset({"joint", "angle"}),
    "insert": frozenset({"pose"}),
    "click": frozenset({"pose"}),
    "grasp": frozenset(),
    "release": frozenset(),
    "custom": frozenset({"motions"}),
}


def validate_actor(value: object, path: str) -> Mapping[str, object]:
    """Validate reusable bindings without guessing robot-specific joint values."""
    actor = as_mapping(value, path)
    reject_unknown_fields(actor, {"robot", "arm", "solver_profile", "gripper", "navigation", "revolute"}, path)
    require_fields(actor, {"robot"}, path)
    for key in ("robot", "arm", "solver_profile"):
        if key in actor:
            as_non_empty_string(actor[key], f"{path}.{key}")
    if "solver_profile" in actor:
        require_fields(actor, {"arm"}, path)
    if "gripper" in actor:
        grip_path = f"{path}.gripper"
        grip = as_mapping(actor["gripper"], grip_path)
        reject_unknown_fields(grip, {"arm", "open", "close"}, grip_path)
        require_fields(grip, {"arm", "open", "close"}, grip_path)
        opened = _gripper(actor, "open", grip_path)
        closed = _gripper(actor, "close", grip_path)
        if set(opened.joints) != set(closed.joints):
            raise ConfigurationError(grip_path, "open and close must describe the same gripper joints")
    if "navigation" in actor:
        nav_path = f"{path}.navigation"
        nav = as_mapping(actor["navigation"], nav_path)
        reject_unknown_fields(nav, {"solver_profile"}, nav_path)
        require_fields(nav, {"solver_profile"}, nav_path)
        as_non_empty_string(nav["solver_profile"], f"{nav_path}.solver_profile")
    if "revolute" in actor:
        rev_path = f"{path}.revolute"
        rev = as_mapping(actor["revolute"], rev_path)
        reject_unknown_fields(rev, {"arm", "solver_profile", "contacts"}, rev_path)
        require_fields(rev, {"arm", "solver_profile", "contacts"}, rev_path)
        for key in ("arm", "solver_profile"):
            as_non_empty_string(rev[key], f"{rev_path}.{key}")
        contacts = as_mapping(rev["contacts"], f"{rev_path}.contacts")
        for joint in contacts:
            _revolute(actor, joint, 0.0, rev_path)
    return actor


def _gripper(actor: Mapping[str, object], operation: str, path: str) -> JointMotion:
    require_fields(actor, {"gripper"}, path)
    grip = as_mapping(actor["gripper"], f"{path}.gripper")
    require_fields(grip, {"arm", operation}, f"{path}.gripper")
    motion = decode_motion_slot(operation, {
        "kind": "joints", "arm": grip["arm"], "joints": grip[operation],
    }, f"{path}.gripper.{operation}")
    assert isinstance(motion, JointMotion)
    return motion


def _pose(actor: Mapping[str, object], target: PoseTarget, name: str, path: str) -> PoseMotion:
    require_fields(actor, {"arm"}, path)
    return PoseMotion(name, MotionKind.POSE, str(actor["arm"]), target,
                      None if "solver_profile" not in actor else str(actor["solver_profile"]))


def _pick(actor: Mapping[str, object], target: PoseTarget, path: str) -> tuple[MotionConfig, ...]:
    return (replace(_pose(actor, target, "grasp", path), grasp_object=target.pose.object),
            _gripper(actor, "close", path))


def _place(
    actor: Mapping[str, object], target: PoseTarget, path: str, boundary: str = "end",
) -> tuple[MotionConfig, ...]:
    require_fields(actor, {"solver_profile"}, f"{path}.actor")
    return (replace(_pose(actor, target, "place", path), allow_boundary_collision=boundary),
            _gripper(actor, "open", path))


def _revolute(actor: Mapping[str, object], joint: object, angle: object, path: str) -> MotionConfig:
    reference = as_non_empty_string(joint, f"{path}.joint")
    parts = reference.split("/")
    if len(parts) != 2 or not all(parts):
        raise ConfigurationError(f"{path}.joint", "expected '<object>/<joint>'")
    require_fields(actor, {"revolute"}, path)
    rev = as_mapping(actor["revolute"], f"{path}.revolute")
    require_fields(rev, {"arm", "solver_profile", "contacts"}, f"{path}.revolute")
    contacts = as_mapping(rev["contacts"], f"{path}.revolute.contacts")
    if reference not in contacts:
        raise ConfigurationError(f"{path}.joint", "joint has no admitted contact binding in this actor")
    return decode_motion_slot("revolute", {
        "kind": "revolute_door", "arm": rev["arm"], "solver_profile": rev["solver_profile"],
        "door": {"object": parts[0], "joint": parts[1], "target_angle_rad": angle},
        "contact": contacts[reference],
    }, path)


def compile_action(value: object, *, name: str, actor: Mapping[str, object], path: str) -> ActionConfig:
    """Lower one closed standard Action or an explicit custom Motion sequence."""
    body = as_mapping(value, path)
    require_fields(body, {"type"}, path)
    kind = as_non_empty_string(body["type"], f"{path}.type")
    if kind not in ACTION_FIELDS:
        raise ConfigurationError(f"{path}.type", f"unsupported Action type {kind!r}; use a custom Motion sequence")
    optional = {"special"} if kind == "custom" else set()
    reject_unknown_fields(body, {"type", *ACTION_FIELDS[kind], *optional}, path)
    require_fields(body, {"type", *ACTION_FIELDS[kind]}, path)
    actor = validate_actor(actor, f"{path}.actor")
    special = None
    motions: tuple[MotionConfig, ...]
    if kind == "custom":
        raw = as_sequence(body["motions"], f"{path}.motions")
        if not 1 <= len(raw) <= 1024:
            raise ConfigurationError(f"{path}.motions", "expected 1 to 1024 ordered Motions")
        motions = tuple(decode_motion(item, f"{path}.motions[{index}]") for index, item in enumerate(raw))
        if "special" in body:
            special = decode_special(body["special"], f"{path}.special")
    elif kind in {"grasp", "release"}:
        motions = (_gripper(actor, "close" if kind == "grasp" else "open", path),)
    elif kind == "move_to_joint_state":
        require_fields(actor, {"arm"}, f"{path}.actor")
        fields = {"kind": "joints", "arm": actor["arm"], "joints": body["joints"]}
        if "solver_profile" in actor:
            fields["solver_profile"] = actor["solver_profile"]
        motions = (decode_motion_slot("move", fields, path),)
    elif kind == "navigate":
        xy = as_sequence(body["position"], f"{path}.position")
        if len(xy) != 2:
            raise ConfigurationError(f"{path}.position", "expected [x, y] in world meters")
        x, y = (as_finite_float(item, f"{path}.position[{index}]") for index, item in enumerate(xy))
        require_fields(actor, {"navigation"}, f"{path}.actor")
        nav = as_mapping(actor["navigation"], f"{path}.actor.navigation")
        motions = (NavigationMotion("navigate", MotionKind.NAVIGATION, NavigationPose(x, y, 0.0),
                                    str(nav["solver_profile"])),)
    elif kind == "revolute":
        motions = (_revolute(actor, body["joint"], body["angle"], path),)
    elif kind == "pick_and_place":
        picked = decode_target(body["pick_pose"], f"{path}.pick_pose")
        placed = decode_target(body["place_pose"], f"{path}.place_pose")
        motions = (*_pick(actor, picked, path), *_place(actor, placed, path, "both"))
    else:
        target = decode_target(body["pose"], f"{path}.pose")
        pose_name = "grasp" if kind == "pick" else kind
        motion = _pose(actor, target, pose_name, path)
        if kind == "pick":
            motions = _pick(actor, target, path)
        elif kind == "place":
            motions = _place(actor, target, path)
        elif kind == "click":
            # Standard tool convention: +Z presses, the approach is 2 cm back.
            # This offset is part of the fixed recipe, never an Action parameter.
            final_frame = target.result.removeprefix("world_to_")
            prefix = f"{final_frame}_to_click_approach"
            offset_name = prefix
            authored_names = {target.name, *(item.name for item in target.trans)}
            suffix = 1
            while offset_name in authored_names:
                offset_name = f"{prefix}_{suffix}"
                suffix += 1
            offset = PoseTrans(offset_name, (0.0, 0.0, -0.02), (1.0, 0.0, 0.0, 0.0))
            approach = replace(target, trans=(*target.trans, offset))
            motions = (
                replace(_gripper(actor, "close", path), name="prepare"),
                _pose(actor, approach, "approach", path),
                replace(motion, name="press"),
                _pose(actor, approach, "retreat", path),
            )
            special = ActionSpecial(pose_bindings=(PoseBinding(("approach", "press", "retreat")),))
        else:
            motions = (motion,)
    try:
        return ActionConfig(name, ActionType(kind), str(actor["robot"]), motions, special)
    except (ValueError, TypeError) as error:
        raise ConfigurationError(path, str(error)) from error


__all__ = ["ACTION_FIELDS", "compile_action", "validate_actor"]
