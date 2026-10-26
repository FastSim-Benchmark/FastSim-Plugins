"""Compile minimal Action goals into existing, ordered Motion values.

This module owns no simulator, solver, control handle, or execution loop.
Actions forward robot, solver selection and named Cartesian goals to Motions.
"""

from __future__ import annotations

import math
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
from fastsim_plugin_mission.task.goals import MAX_GOALS, JointSample
from fastsim_plugin_mission.task.motions.codec import decode_motion, decode_motion_slot
from fastsim_plugin_mission.task.motions.constraints import MotionConstraints, merge_constraints
from fastsim_plugin_mission.task.motions.models import (
    JointMotion,
    MotionConfig,
    MotionKind,
    MultiPoseMotion,
    NavigationMotion,
    PoseMotion,
    RevoluteDoorMotion,
)
from fastsim_plugin_mission.task.pose.codec import decode_target
from fastsim_plugin_mission.task.pose.models import PoseTarget, PoseTrans

ACTION_FIELDS: Mapping[str, frozenset[str]] = {
    "move": frozenset({"pose", "ee"}),
    "navigate": frozenset({"position", "solver_profile"}),
    "move_to_joint_state": frozenset(),
    "retreat": frozenset({"directions", "distance", "ee", "solver_profile"}),
    "pick": frozenset({"pose", "ee", "gripper"}),
    "place": frozenset({"pose", "ee", "gripper", "solver_profile"}),
    "pick_and_place": frozenset({"pick_pose", "place_pose", "ee", "gripper", "solver_profile"}),
    "revolute": frozenset({"joint", "angle", "ee", "contact", "solver_profile"}),
    "insert": frozenset({"pose", "ee"}),
    "click": frozenset({"pose", "ee", "gripper"}),
    "grasp": frozenset({"joints"}),
    "release": frozenset({"joints"}),
    "custom": frozenset({"motions"}),
}


def _gripper(body: Mapping[str, object], operation: str, path: str) -> JointMotion:
    targets = as_mapping(body["gripper"], f"{path}.gripper")
    reject_unknown_fields(targets, {"open", "close", "close_completion"}, f"{path}.gripper")
    require_fields(targets, {operation}, f"{path}.gripper")
    motion = decode_motion_slot(operation, {
        "kind": "joints", "robot": body["robot"], "joints": targets[operation],
        "completion": targets.get("close_completion", "controller_done") if operation == "close" else "controller_done",
    }, f"{path}.gripper.{operation}")
    assert isinstance(motion, JointMotion)
    return motion


def _pose(body: Mapping[str, object], target: PoseTarget, name: str, path: str) -> PoseMotion:
    return PoseMotion(name, MotionKind.POSE, str(body["robot"]), target,
                      None if "solver_profile" not in body else str(body["solver_profile"]), ee=str(body["ee"]),
                      allow_boundary_collision=str(body.get("allow_boundary_collision", "none")))


def _pick(body: Mapping[str, object], target: PoseTarget, path: str) -> tuple[MotionConfig, ...]:
    return (replace(_pose(body, target, "grasp", path), grasp_object=target.pose.object),
            _gripper(body, "close", path))


def _place(body: Mapping[str, object], target: PoseTarget, path: str,
           boundary: str = "end") -> tuple[MotionConfig, ...]:
    return (replace(_pose(body, target, "place", path), allow_boundary_collision=boundary),
            _gripper(body, "open", path))


def _revolute(body: Mapping[str, object], path: str) -> MotionConfig:
    reference = as_non_empty_string(body["joint"], f"{path}.joint")
    parts = reference.split("/")
    if len(parts) != 2 or not all(parts):
        raise ConfigurationError(f"{path}.joint", "expected '<object>/<joint>'")
    return decode_motion_slot("revolute", {
        "kind": "revolute_door", "robot": body["robot"], "ee": body["ee"],
        "solver_profile": body["solver_profile"], "contact": body["contact"],
        "door": {"object": parts[0], "joint": parts[1], "target_angle_rad": body["angle"]},
        **{key: body[key] for key in ("free_joints", "unspecified_joints") if key in body},
    }, path)


def _retreat(body: Mapping[str, object], path: str) -> MotionConfig:
    """Compile bounded TCP displacement rays in the captured tool frame."""
    require_fields(body, {"robot", "solver_profile", "ee"}, path)
    raw = as_mapping(body["distance"], f"{path}.distance")
    require_fields(raw, {"minimum", "maximum", "count"}, f"{path}.distance")
    reject_unknown_fields(raw, {"minimum", "maximum", "count"}, f"{path}.distance")
    try:
        count = raw["count"]
        if type(count) is not int:
            raise ValueError("retreat sample count must be an exact integer")
        distances = JointSample(as_finite_float(raw["minimum"], path),
                                as_finite_float(raw["maximum"], path), count).values(0.0)
    except (ValueError, TypeError) as error:
        raise ConfigurationError(f"{path}.distance", str(error)) from error
    if distances[0] <= 0:
        raise ConfigurationError(f"{path}.distance", "retreat distance must be positive")
    directions = as_sequence(body["directions"], f"{path}.directions")
    if not 1 <= len(directions) * len(distances) <= MAX_GOALS:
        raise ConfigurationError(path, "retreat requires 1..256 candidates")
    entries = []
    for index, value in enumerate(directions):
        direction = as_sequence(value, f"{path}.directions[{index}]")
        if len(direction) != 3:
            raise ConfigurationError(path, "retreat direction requires three tool-frame components")
        xyz = tuple(as_finite_float(v, path) for v in direction)
        norm = math.hypot(*xyz)
        if not math.isfinite(norm) or norm <= 1e-12:
            raise ConfigurationError(path, "retreat direction must be finite and nonzero")
        for sample, distance in enumerate(distances):
            entries.append({"name": f"retreat_{index}_{sample}",
                            "position": [v / norm * distance for v in xyz],
                            "quaternion": [1.0, 0.0, 0.0, 0.0]})
    return decode_motion_slot("retreat", {
        "kind": "pose", "robot": body["robot"], "ee": body["ee"], "solver_profile": body["solver_profile"],
        "target": {"name": "world_to_retreat", "pose": {"source": "inline", "frame": "ee", "data": entries},
                   "trans": []},
        **{key: body[key] for key in ("hold_axis", "allow_boundary_collision") if key in body},
    }, path)


def _withdrawal(body: Mapping[str, object], kind: str, path: str) -> tuple[MotionConfig, ...]:
    """Append a collision-planned exit without replaying the completed effect.

    Payload changes are explicit and occur after the recipe (close/open/etc.),
    before a fresh planning capture. They only update the planning relationship.
    """
    path = f"{path}.withdrawal"
    raw = dict(as_mapping(body["withdrawal"], path))
    require_fields(raw, {"type", "solver_profile", "payload"}, path)
    withdrawal_kind = as_non_empty_string(raw["type"], f"{path}.type")
    if withdrawal_kind not in {"retreat", "move_to_joint_state"}:
        raise ConfigurationError(path, "withdrawal type must be retreat or move_to_joint_state")
    if "withdrawal" in raw or "robot" in raw:
        raise ConfigurationError(path, "withdrawal cannot nest or override its Action robot")
    payload = raw.pop("payload")
    effects: tuple[MotionConfig, ...] = ()
    if payload == "unchanged":
        if kind in {"pick", "place", "pick_and_place"}:
            raise ConfigurationError(path, "pick/place withdrawal requires an explicit payload attach/detach")
    else:
        fields = as_mapping(payload, f"{path}.payload")
        reject_unknown_fields(fields, {"operation", "object", "link"}, f"{path}.payload")
        require_fields(fields, {"operation", "object"}, f"{path}.payload")
        expected = "attach" if kind == "pick" else "detach" if kind in {"place", "pick_and_place"} else None
        if expected is not None and fields["operation"] != expected:
            raise ConfigurationError(path, f"{kind} withdrawal requires payload {expected}")
        if kind == "pick":
            source = decode_target(body["pose"], f"{path}.pose").pose.object
            if source is None or fields["object"] != source:
                raise ConfigurationError(path, "pick withdrawal payload must match its object-framed grasp target")
        effects = (decode_motion_slot("withdrawal_payload", {
            **fields, "kind": "curobo_attachment", "robot": body["robot"],
            "solver_profile": raw["solver_profile"],
        }, f"{path}.payload"),)
    raw["robot"] = body["robot"]
    compiled = compile_action(raw, name="withdrawal", path=path)
    motion = compiled.motion_list[0]
    assert isinstance(motion, (PoseMotion, JointMotion))
    try:
        motion = replace(motion, name="withdrawal", withdrawal=True)
    except (TypeError, ValueError) as error:
        raise ConfigurationError(path, str(error)) from error
    return (*effects, motion)


def compile_action(value: object, *, name: str, path: str) -> ActionConfig:
    """Expand defaults once; each resulting Motion names its robot explicitly."""
    body = dict(as_mapping(value, path))
    require_fields(body, {"type"}, path)
    kind = as_non_empty_string(body["type"], f"{path}.type")
    if kind not in ACTION_FIELDS:
        raise ConfigurationError(f"{path}.type", f"unsupported Action type {kind!r}; use a custom Motion sequence")
    optional = {"robot", "solver_profile", "constraints", "withdrawal"}
    if kind == "move_to_joint_state":
        optional.add("transition")
    if kind == "custom":
        optional |= {"special"}
    if kind in {"navigate", "move_to_joint_state", "revolute"}:
        optional |= {"free_joints", "unspecified_joints"}
    if kind in {"move_to_joint_state", "grasp", "release"}:
        optional |= {"joints", "goalset", "hold_axis", "allow_boundary_collision", "tolerance",
                     "max_initial_penetration", "contact_scope"}
    elif kind == "navigate":
        optional |= {"yaw", "goalset", "entry_recovery"}
    elif kind == "retreat":
        optional |= {"hold_axis", "allow_boundary_collision"}
    elif kind == "move":
        optional |= {"allow_boundary_collision"}
    multi_pose = kind == "move" and "targets" in body
    allowed = ({"type", "robot", "solver_profile", "targets", "constraints"} if multi_pose
               else {"type", *ACTION_FIELDS[kind], *optional})
    reject_unknown_fields(body, allowed, path)
    required = ({"type", "robot", "solver_profile", "targets"} if multi_pose
                else {"type", *ACTION_FIELDS[kind]})
    if kind != "custom":
        required.add("robot")
    if kind == "navigate" and "goalset" in body:
        required.discard("position")
    require_fields(body, required, path)
    for key in ("robot", "solver_profile", "ee"):
        if key in body:
            body[key] = as_non_empty_string(body[key], f"{path}.{key}")
    special = None
    motions: tuple[MotionConfig, ...]
    if kind == "custom":
        raw = as_sequence(body["motions"], f"{path}.motions")
        if not 1 <= len(raw) <= 1024:
            raise ConfigurationError(f"{path}.motions", "expected 1 to 1024 ordered Motions")
        expanded = []
        for index, item in enumerate(raw):
            motion_path = f"{path}.motions[{index}]"
            fields = dict(as_mapping(item, motion_path))
            if "robot" in body:
                fields.setdefault("robot", body["robot"])
            if "solver_profile" in body and fields.get("kind") not in {"fluid", "physical_attachment"}:
                fields.setdefault("solver_profile", body["solver_profile"])
            expanded.append(decode_motion(fields, motion_path))
        motions = tuple(expanded)
        robots = {motion.robot for motion in motions}
        if len(robots) != 1 or ("robot" in body and body["robot"] not in robots):
            raise ConfigurationError(
                path, "one Action must target one robot; use separate Actions for different robots"
            )
        body["robot"] = next(iter(robots))
        if "special" in body:
            special = decode_special(body["special"], f"{path}.special")
    elif multi_pose:
        motions = (decode_motion_slot("move", {
            "kind": "multi_pose", "robot": body["robot"], "solver_profile": body["solver_profile"],
            "targets": body["targets"],
        }, path),)
    elif kind in {"move_to_joint_state", "grasp", "release"}:
        fields = {"kind": "joints", **{key: body[key] for key in optional
                                      if key in body and key not in {"constraints", "withdrawal"}}}
        slot = {"grasp": "close", "release": "open"}.get(kind, "move")
        motions = (decode_motion_slot(slot, fields, path),)
    elif kind == "retreat":
        motions = (_retreat(body, path),)
    elif kind == "navigate":
        nav_fields: dict[str, object] = {
            "kind": "navigation",
            "robot": body["robot"],
            "solver_profile": body["solver_profile"],
            **{key: body[key] for key in ("free_joints", "unspecified_joints", "goalset", "entry_recovery")
               if key in body},
        }
        if "position" in body:
            xy = as_sequence(body["position"], f"{path}.position")
            if len(xy) != 2:
                raise ConfigurationError(f"{path}.position", "expected [x, y] in world meters")
            x, y = (as_finite_float(item, f"{path}.position[{index}]") for index, item in enumerate(xy))
            nav_fields["pose"] = {"x": x, "y": y, "yaw": as_finite_float(body.get("yaw", 0.0), f"{path}.yaw")}
        elif "yaw" in body:
            raise ConfigurationError(f"{path}.yaw", "standalone yaw requires position")
        motions = (decode_motion_slot("navigate", nav_fields, path),)
    elif kind == "revolute":
        motions = (_revolute(body, path),)
    elif kind == "pick_and_place":
        picked = decode_target(body["pick_pose"], f"{path}.pick_pose")
        placed = decode_target(body["place_pose"], f"{path}.place_pose")
        motions = (*_pick(body, picked, path), *_place(body, placed, path, "both"))
    else:
        target = decode_target(body["pose"], f"{path}.pose")
        pose_name = "grasp" if kind == "pick" else kind
        motion = _pose(body, target, pose_name, path)
        if kind == "pick":
            motions = _pick(body, target, path)
        elif kind == "place":
            motions = _place(body, target, path)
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
                replace(_gripper(body, "close", path), name="prepare"),
                _pose(body, approach, "approach", path),
                replace(motion, name="press"),
                _pose(body, approach, "retreat", path),
            )
            special = ActionSpecial(pose_bindings=(PoseBinding(("approach", "press", "retreat")),))
        else:
            motions = (motion,)
    if "withdrawal" in body:
        motions = (*motions, *_withdrawal(body, kind, path))
    if "constraints" in body:
        defaults = MotionConstraints(as_mapping(body["constraints"], f"{path}.constraints"))
        constrained = []
        count = 0
        for m in motions:
            if (isinstance(m, (PoseMotion, MultiPoseMotion, JointMotion, NavigationMotion, RevoluteDoorMotion))
                    and m.solver_profile):
                m = replace(m, constraints=MotionConstraints(merge_constraints(
                    defaults.values, {} if m.constraints is None else m.constraints.values,
                )))
                count += 1
            constrained.append(m)
        if not count:
            raise ConfigurationError(path, "constraints require a solver-driven Motion")
        motions = tuple(constrained)
    try:
        return ActionConfig(name, ActionType(kind), str(body["robot"]), motions, special)
    except (ValueError, TypeError) as error:
        raise ConfigurationError(path, str(error)) from error


__all__ = ["ACTION_FIELDS", "compile_action"]
