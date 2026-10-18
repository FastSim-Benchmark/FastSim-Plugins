"""Lower typed pick/release operations into the existing atomic scoring contract.

External goal poses must already be staged locally. Auxiliary control motions
are not scored as additional manipulation tasks. Other task goals must have
explicit evaluation atoms; their success cannot be inferred from action names.
"""

from __future__ import annotations

import copy
import json
from pathlib import Path

from .atomic_spec import compile_spec, graph


def compile_typed(source, *, sample_id, duration_s, robot_manifests, asset_root, extra_atoms=(), grasp_overrides=None):
    raw = copy.deepcopy(source)
    task = raw["scenario"]["behavior"]["task"]
    nodes, forward, _ = graph(task)
    ordered = []
    cursor = task["entry"]
    while cursor:
        if cursor in ordered or cursor not in nodes:
            raise ValueError("Typed atomic lowering requires an acyclic success path")
        ordered.append(cursor)
        following = forward[cursor]
        if len(following) > 1:
            raise ValueError("Branches require explicit atomic definitions")
        cursor = following[0] if following else None

    scene = raw["scenario"]["scene"]
    atoms = []
    pairs = []
    asset_root = Path(asset_root).resolve()

    def motions(action):
        if action["type"] == "custom":
            return action.get("motions", [])
        if action["type"] == "move":
            return [dict(kind="pose", target=action["pose"], ee=action["ee"])]
        return []

    def entity(alias):
        matches = [group + "." + alias for group in ("objects", "articulations") if alias in scene.get(group, {})]
        if len(matches) != 1:
            raise ValueError("Unbound/ambiguous task object: " + alias)
        return matches[0]

    def goal_data(pose):
        data = pose["data"]
        if isinstance(data, str):
            if not data.startswith("asset://"):
                raise ValueError("External goal must use a staged asset URI")
            path = (asset_root / data.removeprefix("asset://")).resolve()
            if not path.is_relative_to(asset_root):
                raise ValueError("Goal escapes asset root")
            data = json.loads(path.read_text())
            if isinstance(data, dict):
                data = data.get("poses", data.get("data", data))
        if not isinstance(data, list) or not data:
            raise ValueError("Atomic placement needs authored goal candidates")
        from ..task.pose.models import PoseEntry

        for entry in data:
            PoseEntry(entry.get("name", "goal"), tuple(entry["position"]), tuple(entry["quaternion"]))
        return data

    for index, key in enumerate(ordered):
        action = nodes[key]["action"]
        if action["type"] != "pick":
            continue
        obj = action["pose"]["pose"].get("object")
        object_entity = entity(obj)
        robot = action["robot"]
        robot_entity = "robots." + raw.get("plugins", {}).get("mission", {}).get("bindings", {}).get(robot, robot)
        grasp = dict(
            id=key,
            kind="grasp",
            label=obj + " · 抓取",
            object_entity_id=object_entity,
            robot_entity_id=robot_entity,
            ee_frame=action["ee"],
            source_nodes=[key],
            source_pointer="scenario.behavior.task." + key,
        )
        atoms.append(grasp)
        pose_motion = None
        pose_id = None
        for following in ordered[index + 1 :]:
            candidate = nodes[following]["action"]
            for motion in motions(candidate):
                if motion.get("kind") == "pose" and motion.get("target", {}).get("name") == "world_to_" + obj:
                    pose_motion, pose_id = motion, following
            ms = motions(candidate)
            detach = any(
                m.get("kind") == "physical_attachment" and m.get("operation") == "detach" and m.get("object") == obj
                for m in ms
            )
            releases = [m for m in ms if m.get("kind") == "joints" and len(m.get("joints", {})) == 1]
            if not detach:
                continue
            if pose_motion is None or len(releases) != 1:
                raise ValueError("Release lacks a unique object goal or opening joint: " + following)
            target = pose_motion["target"]["pose"]
            goals = goal_data(target)
            goal = goals[0]
            w, x, y, z = goal["quaternion"]
            joint, position = next(iter(releases[0]["joints"].items()))
            place = dict(
                id=following,
                kind="place",
                label=obj + " · 放置",
                object_entity_id=object_entity,
                robot_entity_id=robot_entity,
                ee_frame=pose_motion["ee"],
                source_nodes=[pose_id, following],
                source_pointer="scenario.behavior.task." + following,
                goal_xyz_m=goal["position"],
                goal_quat_xyzw=[x, y, z, w],
                release_joint=joint,
                release_position_m=position,
            )
            place["goal_candidates"] = [
                dict(xyz_m=g["position"], quat_xyzw=[*g["quaternion"][1:], g["quaternion"][0]]) for g in goals
            ]
            if target["frame"] in {"object", "object_link"}:
                place["goal_reference_entity_id"] = entity(target["object"])
                place["goal_reference_link"] = target.get("link")
            elif target["frame"] != "world":
                raise ValueError("Unsupported object goal frame: " + target["frame"])
            atoms.append(place)
            pairs.append((key, grasp, place))
            break
        else:
            raise ValueError("Pick has no declared release: " + key)
    atoms.extend(copy.deepcopy(list(extra_atoms)))
    # Repeated picks are distinct physical gripper attempts. An unsuccessful
    # placement must not suppress the later pick's independent score. Count
    # authored opening/closing intents, including non-object tool closures,
    # then match them against observed joint transitions during evaluation.
    grippers = {(g["robot_entity_id"], p["release_joint"]): p["release_position_m"] for _, g, p in pairs}
    picks = {key: (g, p) for key, g, p in pairs}
    closed, epochs = {}, {}
    for key in ordered:
        action = nodes[key]["action"]
        robot = action.get("robot")
        robot_entity = "robots." + raw.get("plugins", {}).get("mission", {}).get("bindings", {}).get(robot, str(robot))
        if key in picks:
            grasp, place = picks[key]
            identity = (robot_entity, place["release_joint"])
            if closed.get(identity, False):
                raise ValueError("A repeated pick must have an authored gripper opening: " + key)
            epochs[identity] = epochs.get(identity, 0) + 1
            closed[identity] = True
            attempt = dict(
                joint=identity[1], open_position_m=grippers[identity], tolerance_m=0.005, ordinal=epochs[identity]
            )
            grasp["gripper_attempt"] = copy.deepcopy(attempt)
            place["gripper_attempt"] = copy.deepcopy(attempt)
            continue
        commands = [action] if action["type"] == "grasp" else motions(action)
        for motion in commands:
            for joint, value in motion.get("joints", {}).items():
                identity = (robot_entity, joint)
                if identity not in grippers:
                    continue
                now_closed = abs(value - grippers[identity]) > 0.005
                if now_closed and not closed.get(identity, False):
                    epochs[identity] = epochs.get(identity, 0) + 1
                closed[identity] = now_closed
    atoms.sort(
        key=lambda atom: min(
            (ordered.index(k) for k in atom.get("source_nodes", []) if k in ordered), default=len(ordered)
        )
    )
    if not atoms:
        raise ValueError("No typed manipulation goals; provide evaluation.atomic_tasks")
    raw["evaluation"] = dict(atomic_tasks=atoms)
    spec = compile_spec(
        raw,
        sample_id=sample_id,
        duration_s=duration_s,
        robot_manifests=robot_manifests,
        grasp_overrides=grasp_overrides,
    )
    spec["parser"] = "typed_pick_release_goals_and_explicit_other_atoms"
    spec["source_graph_node_count"] = len(nodes)
    return spec
