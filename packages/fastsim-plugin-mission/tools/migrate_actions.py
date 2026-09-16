"""Explicit offline migration from authored recipe slots to minimal/custom Actions.

The runtime does not import this utility. Existing nontrivial recipes become
custom Motion lists, preserving their order and authored execution parameters.
"""

from __future__ import annotations

import argparse
from copy import deepcopy
from pathlib import Path

import yaml


def _direct_motion(value, robot):
    motion = deepcopy(value)
    old_group = motion.pop("arm", None)
    motion["robot"] = robot
    if motion.get("kind") in {"pose", "revolute_door"} and "ee" not in motion:
        if old_group is None:
            raise ValueError("Cartesian migration requires an explicit EE frame")
        motion["ee"] = old_group
    if "hold_axis" in motion and "ee" not in motion["hold_axis"]:
        if old_group is None:
            raise ValueError("axis hold migration requires an explicit EE frame")
        motion["hold_axis"]["ee"] = old_group
    secondary = motion.get("secondary_ee")
    if secondary is not None and "ee" not in secondary:
        raise ValueError("secondary_ee migration requires an explicit EE frame")
    return motion


def convert_actions(document, inherited_actors=None):
    """Offline conversion only; the runtime accepts no actor or arm aliases.

    Historical planning-frame aliases are retained as explicit EE names. Users
    must map those names to the robot model's native tool frames before execution.
    """
    result = deepcopy(document)
    actors = {**(inherited_actors or {}), **result.pop("actors", {})}
    for node in list(result.values()):
        if not isinstance(node, dict) or node.get("kind") != "action":
            continue
        action = node.get("action", {})
        actor_name = node.pop("actor", None)
        actor = (
            actors[actor_name] if actor_name is not None else (next(iter(actors.values())) if len(actors) == 1 else {})
        )
        if "robot" not in action and "robot" not in actor:
            continue  # Preserve malformed inputs for strict decoder diagnostics.
        robot = action.get("robot", actor.get("robot"))
        if isinstance(action.get("motions"), dict):
            slots = action["motions"]
            order = _slot_order(action["type"], slots)
            motions = [_direct_motion({"name": name, **slots[name]}, robot)
                       for name in order if slots[name] is not None]
            if action["type"] in {"pick", "acquire"}:
                for motion in motions:
                    if motion["name"] == "grasp" and motion.get("kind") == "pose":
                        target = motion.get("target", {}).get("pose", {})
                        if target.get("frame") in {"object", "object_link"}:
                            motion["grasp_object"] = target["object"]
            rewritten = {"type": "custom", "robot": robot, "motions": motions}
            if "special" in action:
                rewritten["special"] = action["special"]
            if len(motions) == 1 and "special" not in action:
                motion = motions[0]
                if action["type"] == "move" and motion.get("kind") == "pose" and set(motion) <= {
                    "name", "kind", "robot", "ee", "solver_profile", "target",
                }:
                    rewritten = {"type": "move", "robot": robot, "ee": motion["ee"], "pose": motion["target"]}
                    if "solver_profile" in motion:
                        rewritten["solver_profile"] = motion["solver_profile"]
                elif action["type"] == "move_to_joint_state" and set(motion) <= {
                    "name", "kind", "robot", "solver_profile", "joints",
                }:
                    rewritten = {"type": "move_to_joint_state", "robot": robot, "joints": motion["joints"]}
                    if "solver_profile" in motion:
                        rewritten["solver_profile"] = motion["solver_profile"]
            for binding in node.get("bindings", []):
                path = binding["path"]
                if len(path) < 2 or path[0] != "motions":
                    continue
                slot = path[1]
                if rewritten["type"] == "custom":
                    binding["path"] = ["motions", next(i for i, motion in enumerate(motions) if motion["name"] == slot),
                                       *path[2:]]
                elif rewritten["type"] == "move" and path[2] == "target":
                    binding["path"] = ["pose", *path[3:]]
                elif rewritten["type"] == "move_to_joint_state" and path[2] == "joints":
                    binding["path"] = ["joints", *path[3:]]
                else:
                    raise ValueError("legacy binding has no direct Action equivalent")
        else:
            rewritten = {**action, "robot": robot}
            kind = action.get("type")
            if kind == "custom":
                rewritten["motions"] = [_direct_motion(motion, robot) for motion in action["motions"]]
            if kind in {"move", "pick", "place", "insert", "click", "pick_and_place", "retreat", "revolute"}:
                rewritten.setdefault("ee", actor.get("ee", actor.get("arm")))
            if actor.get("solver_profile") and kind not in {"custom", "navigate", "grasp", "release"}:
                rewritten.setdefault("solver_profile", actor["solver_profile"])
            if kind == "navigate" and "solver_profile" not in rewritten:
                rewritten["solver_profile"] = actor["navigation"]["solver_profile"]
            if kind in {"pick", "place", "click", "pick_and_place"} and "gripper" not in rewritten:
                rewritten["gripper"] = {k: v for k, v in actor["gripper"].items() if k != "arm"}
            if kind in {"grasp", "release"} and "joints" not in rewritten:
                rewritten["joints"] = actor["gripper"]["close" if kind == "grasp" else "open"]
            if kind == "revolute" and "revolute" in actor:
                recipe = actor["revolute"]
                rewritten["solver_profile"] = recipe["solver_profile"]
                rewritten["contact"] = recipe["contacts"][action["joint"]]
            if "hold_axis" in rewritten:
                rewritten["hold_axis"].setdefault("ee", actor.get("ee", actor.get("arm")))
        node["action"] = rewritten
    if "subgraphs" in result:
        result["subgraphs"] = {name: convert_actions(value, actors) for name, value in result["subgraphs"].items()}
    return result


def _slot_order(kind, slots):
    from fastsim_plugin_mission.task.actions.definitions import ACTION_DEFINITIONS
    from fastsim_plugin_mission.task.config.enums import ActionType

    if kind == "pick":
        expected = ["pre_grasp", "grasp", "close", "lift", "orient"]
    elif kind == "pick_and_place":
        expected = ["pre_grasp", "grasp", "close", "lift", "pre_place", "place", "open", "retreat"]
    else:
        expected = []
        for step in ACTION_DEFINITIONS[ActionType(kind)].recipe:
            if step.name is not None:
                expected.append(step.name)
            else:
                expected.extend(sorted(name for name in slots if name.startswith(step.series_prefix + "_")))
    # Keep unknown slots for the new Motion validator to reject or explicitly inspect.
    return [name for name in expected if name in slots] + [name for name in slots if name not in expected]


def main():
    from fastsim_plugin_mission.blueprint.codec import _StrictLoader

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    document = yaml.load(args.source.read_text(), Loader=_StrictLoader)
    if "scenario" in document:
        task = document["scenario"]["behavior"]["task"]
        document["scenario"]["behavior"]["task"] = convert_actions(task)
    else:
        document = convert_actions(document)
    with args.destination.open("x") as stream:
        yaml.safe_dump(document, stream, sort_keys=False, allow_unicode=True)


if __name__ == "__main__":
    main()
