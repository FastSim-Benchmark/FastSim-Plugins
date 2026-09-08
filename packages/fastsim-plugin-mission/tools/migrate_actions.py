"""Explicit offline migration from authored recipe slots to minimal/custom Actions.

The runtime does not import this utility. Existing nontrivial recipes become
custom Motion lists, preserving their order and authored execution parameters.
"""

from __future__ import annotations

import argparse
from copy import deepcopy
from pathlib import Path

import yaml


def convert_actions(document):
    result = deepcopy(document)
    actors = result.setdefault("actors", {})
    for node in list(result.values()):
        if not isinstance(node, dict) or node.get("kind") != "action":
            continue
        action = node.get("action", {})
        if "robot" not in action or not isinstance(action.get("motions"), dict):
            continue
        slots = action["motions"]
        order = _slot_order(action["type"], slots)
        motions = [{"name": name, **slots[name]} for name in order if slots[name] is not None]
        if action["type"] in {"pick", "acquire"}:
            for motion in motions:
                if motion["name"] == "grasp" and motion.get("kind") == "pose":
                    target = motion.get("target", {}).get("pose", {})
                    if target.get("frame") in {"object", "object_link"}:
                        motion["grasp_object"] = target["object"]
        actor = {"robot": action["robot"]}
        rewritten = {"type": "custom", "motions": motions}
        if "special" in action:
            rewritten["special"] = action["special"]
        # Pure one-step goals need no recipe knobs and have exact standard equivalents.
        if len(motions) == 1 and "special" not in action:
            motion = motions[0]
            if action["type"] == "move" and motion.get("kind") == "pose" and set(motion) <= {
                "name", "kind", "arm", "solver_profile", "target",
            }:
                actor["arm"] = motion["arm"]
                if "solver_profile" in motion:
                    actor["solver_profile"] = motion["solver_profile"]
                rewritten = {"type": "move", "pose": motion["target"]}
            elif action["type"] == "move_to_joint_state" and set(motion) <= {
                "name", "kind", "arm", "solver_profile", "joints",
            }:
                actor["arm"] = motion["arm"]
                if "solver_profile" in motion:
                    actor["solver_profile"] = motion["solver_profile"]
                rewritten = {"type": "move_to_joint_state", "joints": motion["joints"]}
        selected = next((name for name, candidate in actors.items() if candidate == actor), None)
        if selected is None:
            index = len(actors) + 1
            while f"actor_{index}" in actors:
                index += 1
            selected = f"actor_{index}"
            actors[selected] = actor
        node["actor"] = selected
        node["action"] = rewritten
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
                raise ValueError("legacy binding has no minimal Action equivalent")
    if not actors:
        result.pop("actors", None)
    if "subgraphs" in result:
        result["subgraphs"] = {name: convert_actions(value) for name, value in result["subgraphs"].items()}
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
