"""Evaluation-only expansion of the former Blueprint actor shorthand.

The PDF compiler remains authoritative.  Every inferred end-effector must be
unique in the authored task; otherwise admission fails instead of guessing.
"""

from __future__ import annotations

from collections.abc import Mapping
from copy import deepcopy


def expand_actors(document: object) -> dict:
    if not isinstance(document, Mapping):
        raise ValueError("task must be an object")
    root = deepcopy(dict(document))
    actors = root.pop("actors", None)
    if actors is None:
        return root
    if not isinstance(actors, Mapping):
        raise ValueError("task.actors must be an object")
    links_by_robot: dict[str, set[str]] = {}
    for value in root.values():
        if not isinstance(value, Mapping) or not isinstance(value.get("action"), Mapping):
            continue
        actor_name = value.get("actor")
        actor = actors.get(actor_name) if actor_name is not None else None
        if not isinstance(actor, Mapping):
            continue
        robot = actor.get("robot")
        if not isinstance(robot, str):
            continue
        action = value["action"]
        for pose_name in ("pose", "pick_pose", "place_pose"):
            pose = action.get(pose_name)
            if isinstance(pose, Mapping):
                for relation in pose.get("trans", ()):
                    if isinstance(relation, Mapping) and isinstance(relation.get("to_link"), str):
                        links_by_robot.setdefault(robot, set()).add(relation["to_link"])
        for motion in action.get("motions", ()):
            if (
                isinstance(motion, Mapping)
                and motion.get("kind") == "physical_attachment"
                and isinstance(motion.get("link"), str)
            ):
                links_by_robot.setdefault(robot, set()).add(motion["link"])
    for key, value in root.items():
        if not isinstance(value, dict) or "actor" not in value:
            continue
        actor_name = value.pop("actor")
        actor = actors.get(actor_name)
        if not isinstance(actor, Mapping) or not isinstance(actor.get("robot"), str):
            raise ValueError(f"{key}: actor {actor_name!r} is missing or has no robot")
        action = value.get("action")
        if not isinstance(action, dict):
            continue
        kind = action.get("type")
        robot = actor["robot"]
        action.setdefault("robot", robot)
        if actor.get("solver_profile") and kind not in {"grasp", "release", "move_to_joint_state"}:
            action.setdefault("solver_profile", actor["solver_profile"])
        if kind in {"pick", "place", "pick_and_place", "move", "insert", "click", "retreat", "revolute"}:
            ee = actor.get("ee")
            if not isinstance(ee, str):
                links = links_by_robot.get(robot, set())
                if len(links) != 1:
                    raise ValueError(f"{key}: no unique end-effector in authored task for robot {robot!r}")
                ee = next(iter(links))
            action.setdefault("ee", ee)
        if kind in {"pick", "place", "pick_and_place", "click"}:
            gripper = actor.get("gripper")
            if not isinstance(gripper, Mapping) or not {"open", "close"} <= gripper.keys():
                raise ValueError(f"{key}: actor has no open/close gripper goals")
            action.setdefault("gripper", {part: gripper[part] for part in ("open", "close")})
        if kind in {"grasp", "release"}:
            gripper = actor.get("gripper")
            operation = "close" if kind == "grasp" else "open"
            if not isinstance(gripper, Mapping) or operation not in gripper:
                raise ValueError(f"{key}: actor has no {operation} gripper goal")
            action.setdefault("joints", gripper[operation])
        if kind == "custom":
            for motion in action.get("motions", ()):
                if isinstance(motion, dict):
                    motion.pop("arm", None)
                    motion.setdefault("robot", robot)
    return root
