"""Explicit atomic YAML and conservative legacy Mission lowering; no dataset assumptions."""

from __future__ import annotations

import copy
import inspect
import math
from pathlib import Path

import yaml

from fastsim_plugin_mission.evaluation.action_graph import PLACE_TIERS_M, ActionGraphTracker
from fastsim_plugin_mission.evaluation.config import EvaluationProgram
from fastsim_plugin_mission.evaluation.grasp_motion import GraspMotionConfig

from .time_budget import MAX_SIM_DURATION_S

SUPPORTED = {"grasp", "place", "metrics", "button"}


def defaults():
    p = inspect.signature(ActionGraphTracker).parameters
    return dict(
        position_tolerance_m=p["position_tolerance_m"].default,
        angle_tolerance_rad=p["angle_tolerance_rad"].default,
        release_tolerance_m=p["joint_tolerance"].default,
        place_tiers_m=[list(x) for x in PLACE_TIERS_M],
        stable_release_hold_s=0.1,
    )


def graph(task):
    nodes = {k: v for k, v in task.items() if isinstance(v, dict) and v.get("kind") == "action"}
    forward = {k: list(v.get("next", {}).get("success", [])) for k, v in nodes.items()}
    reverse = {k: [] for k in nodes}
    for k, targets in forward.items():
        for target in targets:
            if target not in nodes:
                raise ValueError("Unsupported/dangling success edge: " + target)
            reverse[target].append(k)
    return nodes, forward, reverse


def nearest(start, edges, predicate):
    seen = {start}
    layer = list(edges.get(start, []))
    while layer:
        candidates = []
        following = []
        for key in layer:
            if key in seen:
                continue
            seen.add(key)
            value = predicate(key)
            if value is not None:
                candidates.append((key, value))
            following.extend(edges.get(key, []))
        if candidates:
            if len(candidates) != 1:
                raise ValueError("Ambiguous atomic source binding near " + start)
            return candidates[0]
        layer = following
    raise ValueError("Missing atomic source binding near " + start)


def lower_legacy(raw):
    task = raw["scenario"]["behavior"]["task"]
    nodes, forward, reverse = graph(task)
    scene = raw["scenario"]["scene"]
    aliases = raw.get("plugins", {}).get("mission", {}).get("bindings", {})
    atoms = []
    last_intent = {}
    ordered = []
    cursor = task.get("entry")
    visited = set()
    while cursor:
        if cursor in visited or cursor not in nodes:
            raise ValueError("Legacy atomic lowering requires an acyclic declared success path")
        visited.add(cursor)
        ordered.append(cursor)
        following = forward[cursor]
        if len(following) > 1:
            raise ValueError("Branched custom tasks require explicit evaluation.atomic_tasks")
        cursor = following[0] if following else None

    def motions(key):
        return nodes[key]["action"].get("motions", [])

    def owner(alias):
        entity = aliases.get(alias, alias)
        if entity not in scene["robots"]:
            raise ValueError("Unbound source robot: " + str(alias))
        return "robots." + entity

    def ee_for(start, robot):
        def find(key):
            matches = [
                m["ee"]
                for m in motions(key)
                if m.get("robot", nodes[key]["action"].get("robot")) == robot and m.get("ee")
            ]
            return matches[0] if len(set(matches)) == 1 else None

        return nearest(start, reverse, find)

    for key in ordered:
        node = nodes[key]
        for motion in motions(key):
            if motion.get("kind") != "joints" or motion.get("name") not in {"close", "open"}:
                continue
            joints = motion.get("joints", {})
            if len(joints) != 1:
                raise ValueError("Atomic gripper command must identify exactly one joint: " + key)
            robot = motion.get("robot", node["action"].get("robot"))
            joint, value = next(iter(joints.items()))
            identity = (robot, joint)
            if last_intent.get(identity) == motion["name"]:
                continue
            last_intent[identity] = motion["name"]
            if motion["name"] == "close":

                def attachment(k, robot=robot):
                    matches = [
                        m
                        for m in motions(k)
                        if m.get("kind") == "curobo_attachment"
                        and m.get("operation") == "attach"
                        and m.get("robot", nodes[k]["action"].get("robot")) == robot
                    ]
                    return matches[0] if len(matches) == 1 else None

                attach_id, attach = nearest(key, forward, attachment)
                obj = attach.get("object")
                ee_id, ee = ee_for(key, robot)
                if obj not in scene.get("objects", {}):
                    raise ValueError("Unknown grasp object " + str(obj))
                atoms.append(
                    dict(
                        id=key,
                        kind="grasp",
                        label=obj + " · 抓取",
                        object_entity_id="objects." + obj,
                        robot_entity_id=owner(robot),
                        ee_frame=ee,
                        source_nodes=[ee_id, key, attach_id],
                        source_pointer="scenario.behavior.task." + key,
                    )
                )
            else:

                def object_pose(k, robot=robot):
                    matches = []
                    for m in motions(k):
                        t = m.get("target", {})
                        name = t.get("name", "")
                        if (
                            m.get("kind") == "pose"
                            and m.get("robot", nodes[k]["action"].get("robot")) == robot
                            and name.startswith("world_to_")
                            and name[len("world_to_") :] in scene.get("objects", {})
                        ):
                            matches.append(m)
                    return matches[0] if len(matches) == 1 else None

                pose_id, pose = nearest(key, reverse, object_pose)
                target = pose["target"]
                data = target["pose"]
                if data.get("frame") != "world" or len(data.get("data", [])) != 1:
                    raise ValueError("Placement needs one world object goal: " + pose_id)
                goal = data["data"][0]
                w, x, y, z = goal["quaternion"]
                obj = target["name"][len("world_to_") :]
                atoms.append(
                    dict(
                        id=key,
                        kind="place",
                        label=obj + " · 放置",
                        object_entity_id="objects." + obj,
                        robot_entity_id=owner(robot),
                        ee_frame=pose["ee"],
                        source_nodes=[pose_id, key],
                        goal_xyz_m=goal["position"],
                        goal_quat_xyzw=[x, y, z, w],
                        release_joint=joint,
                        release_position_m=value,
                        source_pointer="scenario.behavior.task." + key,
                    )
                )
    if not atoms:
        raise ValueError("YAML has no supported atomic definitions; declare evaluation.atomic_tasks explicitly")
    return atoms, "legacy_custom_structural_lowering", len(nodes)


def lower_typed(raw):
    """Lower explicit object-relative pick and world-object move/release semantics.

    Motion names are labels, not semantics. A release must match the single joint
    and open target declared by the outstanding pick; arbitrary joint moves are ignored.
    """
    task = raw["scenario"]["behavior"]["task"]
    nodes, forward, _ = graph(task)
    scene = raw["scenario"]["scene"]
    aliases = raw.get("plugins", {}).get("mission", {}).get("bindings", {})
    cursor, visited, active, goals, atoms = task.get("entry"), set(), {}, {}, []
    while cursor:
        if cursor in visited or cursor not in nodes or len(forward[cursor]) > 1:
            raise ValueError("Typed atomic lowering requires an acyclic single success path")
        visited.add(cursor)
        action = nodes[cursor]["action"]
        robot = action.get("robot")
        entity = aliases.get(robot, robot)
        kind = action.get("type")
        if kind == "pick":
            pose = action.get("pose", {}).get("pose", {})
            obj = pose.get("object")
            gripper = action.get("gripper", {})
            opening, closing = gripper.get("open", {}), gripper.get("close", {})
            if (
                pose.get("frame") != "object"
                or obj not in scene.get("objects", {})
                or entity not in scene.get("robots", {})
                or not action.get("ee")
                or len(opening) != 1
                or set(opening) != set(closing)
            ):
                raise ValueError("Typed pick needs an explicit object, robot, EE and one gripper joint")
            joint = next(iter(opening))
            identity = (robot, joint)
            if identity in active or opening[joint] == closing[joint]:
                raise ValueError("Ambiguous outstanding pick or gripper targets")
            active[identity] = dict(object=obj, ee=action["ee"], opening=opening[joint], entity="robots." + entity)
            goals.pop((robot, obj), None)
            atoms.append(
                dict(
                    id=cursor,
                    kind="grasp",
                    object_entity_id="objects." + obj,
                    robot_entity_id="robots." + entity,
                    ee_frame=action["ee"],
                    source_nodes=[cursor],
                    source_pointer="scenario.behavior.task." + cursor,
                )
            )
        elif kind == "move":
            target = action.get("pose", {})
            name = target.get("name", "")
            if (
                name.startswith("world_to_")
                and name[9:] in scene.get("objects", {})
                and any(r == robot and held["object"] == name[9:] for (r, _), held in active.items())
            ):
                data = target.get("pose", {})
                rows = data.get("data")
                if data.get("frame") != "world" or not isinstance(rows, list) or len(rows) != 1:
                    goals.pop((robot, name[9:]), None)
                else:
                    goals[(robot, name[9:])] = (cursor, action.get("ee"), rows[0])
        elif kind == "custom":
            for motion in action.get("motions", []):
                if motion.get("kind") != "joints":
                    continue
                motion_robot = motion.get("robot", robot)
                for joint, value in motion.get("joints", {}).items():
                    identity = (motion_robot, joint)
                    held = active.get(identity)
                    if held is None or value != held["opening"]:
                        continue
                    obj = held["object"]
                    goal = goals.get((motion_robot, obj))
                    if goal is None or goal[1] != held["ee"]:
                        raise ValueError("Typed release lacks a matching object goal and EE")
                    pose_id, ee, pose = goal
                    w, x, y, z = pose["quaternion"]
                    atoms.append(
                        dict(
                            id=cursor,
                            kind="place",
                            object_entity_id="objects." + obj,
                            robot_entity_id=held["entity"],
                            ee_frame=ee,
                            goal_xyz_m=pose["position"],
                            goal_quat_xyzw=[x, y, z, w],
                            release_joint=joint,
                            release_position_m=value,
                            source_nodes=[pose_id, cursor],
                            source_pointer="scenario.behavior.task." + cursor,
                        )
                    )
                    del active[identity]
        elif kind not in {"navigate", "move_to_joint_state"}:
            raise ValueError("Unsupported typed action; declare evaluation.atomic_tasks explicitly")
        following = forward[cursor]
        cursor = following[0] if following else None
    if not atoms:
        raise ValueError("No supported typed atomic definitions")
    return atoms, "typed_pick_move_structural_lowering", len(nodes)


def parse_document(raw, robot_manifests):
    evaluation = raw.get("evaluation", raw.get("scenario", {}).get("behavior", {}).get("evaluation", {}))
    if "atomic_tasks" in evaluation:
        if not isinstance(evaluation["atomic_tasks"], list):
            raise ValueError("evaluation.atomic_tasks must be a list")
        atoms = copy.deepcopy(evaluation["atomic_tasks"])
        mode = "explicit_atomic_tasks"
        nodecount = len(raw.get("scenario", {}).get("behavior", {}).get("task", {}))
    else:
        task = raw["scenario"]["behavior"]["task"]
        typed = any(
            isinstance(node, dict) and node.get("kind") == "action" and node["action"].get("type") == "pick"
            for node in task.values()
        )
        atoms, mode, nodecount = lower_typed(raw) if typed else lower_legacy(raw)
    if not atoms:
        raise ValueError("An evaluation must declare at least one atomic task")
    ids = []
    rules = defaults()
    for atom in atoms:
        key = atom.get("id")
        if not isinstance(key, str) or not key or key in ids:
            raise ValueError("Atomic ids must be unique nonempty strings")
        if atom.get("kind") not in SUPPORTED:
            raise ValueError("Unsupported atomic task type: " + str(atom.get("kind")))
        ids.append(key)
        atom.setdefault("label", key)
        atom.setdefault("source_nodes", [])
        atom.setdefault("source_pointer", "evaluation.atomic_tasks." + str(len(ids) - 1))
        for dep in atom.get("after", []):
            if dep not in ids[:-1]:
                raise ValueError("after must refer to an earlier declared atomic id")
        if atom["kind"] == "metrics":
            if not atom.get("metrics"):
                raise ValueError("Metric atom needs explicit physical metrics: " + key)
            EvaluationProgram.from_document(dict(schema="mission-evaluation/2", metrics=atom["metrics"]))
            atom.setdefault("hold_s", 0.0)
            atom.setdefault("transition", False)
            continue
        if atom["kind"] == "button":
            if not atom.get("entity_id") or not atom.get("joint_id"):
                raise ValueError("Button atom requires an explicit articulation and joint")
            atom.setdefault("press_threshold_m", 0.0002)
            atom.setdefault("rebound_threshold_m", 0.00005)
            for field in ("press_threshold_m", "rebound_threshold_m"):
                if type(atom[field]) not in (int, float) or not math.isfinite(atom[field]) or atom[field] <= 0:
                    raise ValueError("Button thresholds must be finite and positive")
            continue
        entity = atom.get("robot_entity_id")
        robot = robot_manifests.get(entity)
        if not atom.get("gripper_owner_link"):
            if robot is None:
                raise ValueError("Missing robot component manifest for " + str(entity))
            frames = robot["semantics"]["planning_frames"]["entries"]
            ee = atom.get("ee_frame")
            if ee not in frames:
                raise ValueError("Unbound gripper frame: " + str(ee))
            atom["gripper_owner_link"] = frames[ee]["owner_link"]
        if not atom.get("object_entity_id"):
            raise ValueError("Atomic object binding is required")
        attempt = atom.get("gripper_attempt")
        if attempt is not None:
            if not isinstance(attempt, dict) or set(attempt) != {"joint", "ordinal", "open_position_m", "tolerance_m"}:
                raise ValueError("Invalid physical gripper attempt rule")
            if (
                not isinstance(attempt["joint"], str)
                or not attempt["joint"]
                or type(attempt["ordinal"]) is not int
                or attempt["ordinal"] < 1
            ):
                raise ValueError("Gripper attempt needs a joint and positive ordinal")
            if (
                any(
                    type(attempt[k]) not in (int, float) or not math.isfinite(attempt[k])
                    for k in ("open_position_m", "tolerance_m")
                )
                or attempt["tolerance_m"] <= 0
            ):
                raise ValueError("Gripper attempt positions require finite SI values")
        if atom["kind"] == "grasp":
            config_defaults = {
                k: p.default
                for k, p in inspect.signature(GraspMotionConfig).parameters.items()
                if p.default is not inspect.Parameter.empty
            }
            atom.setdefault("grasp_rule", config_defaults)
            if set(atom["grasp_rule"]) - set(config_defaults):
                raise ValueError("Unknown grasp rule field")
        if atom["kind"] == "place":
            for k, v in rules.items():
                atom.setdefault(k, copy.deepcopy(v))
            for field in ("goal_xyz_m", "goal_quat_xyzw", "release_joint", "release_position_m"):
                if field not in atom:
                    raise ValueError("Placement missing " + field)
        for dep in atom.get("after", []):
            if dep not in ids[:-1]:
                raise ValueError("after must refer to an earlier declared atomic id")
    return dict(
        schema="atomic-task-evaluation/1",
        atoms=atoms,
        atomic_task_count=len(atoms),
        parser=mode,
        source_graph_node_count=nodecount,
        aggregation=dict(score="mean", success="all_atoms_pass"),
    )


def compile_spec(source, *, sample_id, duration_s, robot_manifests=None, grasp_overrides=None):
    """Compile staged YAML or a mapping; the caller owns URI access and integrity checks."""
    if not isinstance(sample_id, str) or not sample_id:
        raise ValueError("sample_id must be nonempty")
    if type(duration_s) not in (int, float) or not math.isfinite(duration_s) or duration_s <= 0:
        raise ValueError("duration_s must be positive")
    raw = yaml.safe_load(Path(source).read_text()) if isinstance(source, (str, Path)) else source
    robots = {
        k: yaml.safe_load(Path(v).read_text()) if isinstance(v, (str, Path)) else v
        for k, v in (robot_manifests or {}).items()
    }
    spec = parse_document(raw, robots)
    for atom in spec["atoms"]:
        if atom["kind"] == "grasp":
            atom["grasp_rule"].update(grasp_overrides or {})
            GraspMotionConfig(
                atom["object_entity_id"], atom["robot_entity_id"], atom["gripper_owner_link"], **atom["grasp_rule"]
            )
        if atom["kind"] == "place":
            xyz = atom["goal_xyz_m"]
            q = atom["goal_quat_xyzw"]
            if (
                len(xyz) != 3
                or len(q) != 4
                or not all(type(v) in (int, float) and math.isfinite(v) for v in [*xyz, *q])
            ):
                raise ValueError("Invalid placement pose")
            if abs(sum(v * v for v in q) - 1) > 1e-5:
                raise ValueError("Placement quaternion must be unit xyzw")
            for key in ("position_tolerance_m", "angle_tolerance_rad", "release_tolerance_m", "stable_release_hold_s"):
                value = atom[key]
                if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                    raise ValueError("Invalid placement threshold " + key)
    spec.update(
        sample_id=sample_id,
        expected_duration_s=float(duration_s),
        max_sim_duration_s=MAX_SIM_DURATION_S,
        evaluation_deadline_s=min(float(duration_s), MAX_SIM_DURATION_S),
        provenance={},
        aggregation=dict(
            score="mean",
            success="all_atoms_pass_within_simulation_deadline_and_no_controller_failure",
            atomic_completion="latch_first_verified_completion",
            controller_failure="preserve_completed_atoms_and_settle_unfinished_atoms_as_failed",
            simulation_time_limit="preserve_completed_atoms_and_settle_unfinished_atoms_as_failed",
        ),
    )
    return spec
