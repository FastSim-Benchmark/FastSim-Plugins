"""Source semantic tasks, explicit metrics and legacy compatibility; no dataset names."""

from __future__ import annotations

import copy
import inspect
import math
from collections.abc import Mapping
from pathlib import Path
from typing import Any

import yaml

from fastsim_plugin_mission.evaluation.action_graph import ActionGraphTracker, NAVIGATION_POSITION_TOLERANCE_M
from fastsim_plugin_mission.evaluation.config import EvaluationProgram
from fastsim_plugin_mission.evaluation.grasp_motion import (
    BOTTOM_LIFT_POLICY, LIFT_POLICIES, GraspMotionConfig, DEFAULT_GRASP_POLICY, DEFAULT_MINIMUM_LIFT_M,
    DEFAULT_LIFT_ONCE_MINIMUM_M,
)

from .time_budget import MAX_SIM_DURATION_S

SUPPORTED = {"grasp", "place", "metrics", "button", "navigation", "coffee"}


def defaults():
    p = inspect.signature(ActionGraphTracker).parameters
    return dict(
        position_tolerance_m=0.10,
        position_only=True,
        angle_tolerance_rad=p["angle_tolerance_rad"].default,
        release_tolerance_m=p["joint_tolerance"].default,
        place_tiers_m=[[0.05, 100], [0.08, 80], [0.10, 60]],
        stable_release_hold_s=0.1,
    )


def graph(task):
    nodes = {k: v for k, v in task.items() if isinstance(v, dict) and v.get("kind") == "action"}
    forward = {k: list(v.get("next", {}).get("success", [])) for k, v in nodes.items()}
    reverse = {k: [] for k in nodes}
    for k, targets in forward.items():
        kept = []
        for target in targets:
            if target not in nodes:
                terminal = task.get(target, {})
                if isinstance(terminal, dict) and terminal.get("kind") == "success" and not terminal.get("next"):
                    continue
                raise ValueError("Unsupported/dangling success edge: " + target)
            kept.append(target)
            reverse[target].append(k)
        forward[k] = kept
    return nodes, forward, reverse


def reject_multi_pose_lowering(nodes: Mapping[str, Mapping[str, Any]]) -> None:
    for key, node in nodes.items():
        action = node["action"]
        motions = action.get("motions", ())
        if isinstance(motions, Mapping):
            motions = motions.values()
        if "targets" in action or any(
            motion.get("kind") == "multi_pose" for motion in motions
        ):
            raise ValueError(
                "Atomic semantic lowering does not support multi-pose targets at "
                + key
                + "; use Action graph evaluation or explicit evaluation.atomic_tasks"
            )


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
    reject_multi_pose_lowering(nodes)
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


def parse_document(raw, robot_manifests, *, place_overrides=None):
    from .source_actions import semantic_settings

    evaluation = semantic_settings(raw)
    if "atomic_tasks" in evaluation:
        if not isinstance(evaluation["atomic_tasks"], list):
            raise ValueError("evaluation.atomic_tasks must be a list")
        atoms = copy.deepcopy(evaluation["atomic_tasks"])
        mode = "explicit_atomic_tasks"
        nodecount = len(raw.get("scenario", {}).get("behavior", {}).get("task", {}))
    else:
        atoms, mode, nodecount = lower_legacy(raw)
    if not atoms:
        raise ValueError("An evaluation must declare at least one atomic task")
    if place_overrides is not None:
        if not isinstance(place_overrides, dict) or set(place_overrides) - {"placement_policy", "position_only"}:
            raise ValueError("place_overrides allows only placement_policy and position_only")
        for atom in atoms:
            if atom.get("kind") == "place":
                atom.update(copy.deepcopy(place_overrides))
    ids = []
    rules = defaults()
    retry_policy = evaluation.get('grasp_retry_policy')
    if retry_policy not in (None, 'until_source_place/1'):
        raise ValueError('Unsupported semantic grasp retry policy')
    if retry_policy:
        for atom in atoms:
            if atom.get('kind') == 'grasp':
                atom['grasp_retry_policy'] = retry_policy
    from .container_place import POLICY as CONTAINER_POLICY, validate as validate_container
    from .placement_policy import CONTROLLED_CONTAINER_POLICY, LEVEL_CONTAINER_POLICY, LEVEL_WEIGHTED_CONTAINER_POLICY
    for region in evaluation.get('container_placements', []):
        validate_container(region)
        matches = [a for a in atoms if a.get('kind') == 'place'
                   and a.get('object_entity_id') == region['object_entity_id']
                   and a.get('goal_reference_entity_id') == region['target_entity_id']
                   and (a.get('goal_reference_link') == region['target_link']
                        or (a.get('goal_reference_link') is None and region.get('bind_source_root') is True
                            and region.get('root_reference_binding') == 'identity_fixed_root_body/1'))]
        if len(matches) != 1:
            raise ValueError('Container placement must bind one source object/target link')
        policy = region.get('placement_policy', CONTAINER_POLICY)
        if policy not in {CONTAINER_POLICY, CONTROLLED_CONTAINER_POLICY, LEVEL_CONTAINER_POLICY, LEVEL_WEIGHTED_CONTAINER_POLICY}:
            raise ValueError('Unsupported container placement policy')
        matches[0].update(placement_policy=policy, position_only=True,
                          goal_reference_link=region['target_link'],
                          container_region=copy.deepcopy(region))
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
        if "after_any" in atom:
            raise ValueError("after_any requires an explicit versioned relationships activation")
        if "heading_required" in atom and (atom["kind"] != "navigation" or type(atom["heading_required"]) is not bool):
            raise ValueError("heading_required is a boolean navigation policy")
        if not evaluation.get("relationships"):
            for dep in atom.get("after", []):
                if dep not in ids[:-1]:
                    raise ValueError("after must refer to an earlier declared atomic id")
        if atom["kind"] == "coffee":
            from .coffee import validate_atom

            atom.update(validate_atom(atom))
            continue
        if atom["kind"] == "place":
            from .placement_policy import ROOT_DISTANCE_POLICY, SETTLED_POSITION_POLICY, LEGACY_ROOT_DISTANCE_POLICY, POSITION_ONLY_POLICY, requires_surface

            for name, value in rules.items():
                atom.setdefault(name, copy.deepcopy(value))
            if type(atom["position_only"]) is not bool:
                raise ValueError("Placement position_only must be a boolean")
            explicit_policy = "placement_policy" in atom
            atom.setdefault("placement_policy", ROOT_DISTANCE_POLICY if atom["position_only"] else "pose_and_release/1")
            if atom["placement_policy"] not in {ROOT_DISTANCE_POLICY, SETTLED_POSITION_POLICY, LEGACY_ROOT_DISTANCE_POLICY, POSITION_ONLY_POLICY, CONTAINER_POLICY, CONTROLLED_CONTAINER_POLICY, LEVEL_CONTAINER_POLICY, LEVEL_WEIGHTED_CONTAINER_POLICY, "position_only/1", "pose_and_release/1"}:
                raise ValueError("Unsupported placement policy")
            if atom['placement_policy'] in {CONTAINER_POLICY, CONTROLLED_CONTAINER_POLICY, LEVEL_CONTAINER_POLICY, LEVEL_WEIGHTED_CONTAINER_POLICY}:
                validate_container(atom.get('container_region'))
                if not atom['position_only'] or not atom.get('completion_rule'):
                    raise ValueError('Container placement requires release stability and no orientation gate')
            if atom["placement_policy"] in {ROOT_DISTANCE_POLICY, SETTLED_POSITION_POLICY, POSITION_ONLY_POLICY} and not atom["position_only"]:
                raise ValueError("Root-distance placement cannot require orientation")
            surface = atom.get("support_surface")
            if not requires_surface(atom):
                atom.pop("support_surface", None)
                surface = None
            elif surface is None:
                reference = atom.get("goal_reference_entity_id")
                surface = dict(
                    support_entity_id=reference,
                    support_link_id=atom.get("goal_reference_link") if reference else None,
                    binding_source="source_goal_reference" if reference else "support_target_unavailable",
                )
            if requires_surface(atom) and (not isinstance(surface, dict) or set(surface) - {
                "support_entity_id", "support_link_id", "binding_source", "threshold_m",
            }):
                raise ValueError("Placement support_surface must declare a target entity/link and SI gap")
            if requires_surface(atom):
                surface = copy.deepcopy(surface)
                surface.setdefault("threshold_m", .005)
                surface.setdefault("binding_source", "explicit_evaluation_binding")
                for name in ("support_entity_id", "support_link_id"):
                    if surface.get(name) is not None and (type(surface[name]) is not str or not surface[name]):
                        raise ValueError("Placement support identifiers must be nonempty strings")
                if (type(surface["threshold_m"]) not in (int, float)
                        or not math.isfinite(surface["threshold_m"]) or surface["threshold_m"] <= 0
                        or type(surface["binding_source"]) is not str or not surface["binding_source"]):
                    raise ValueError("Placement support gap requires finite positive metres and provenance")
                if surface.get("support_entity_id") == atom.get("object_entity_id"):
                    raise ValueError("A placed object cannot be its own support")
                atom["support_surface"] = surface
                # FK reconstructs the release waypoint, before gravity settles
                # the object. Its height is not a resting object-root target.
                if (not explicit_policy and atom["placement_policy"] == ROOT_DISTANCE_POLICY
                        and (atom.get("goal_provenance") or {}).get("derived") is True
                        and surface.get("support_entity_id")):
                    atom["placement_policy"] = SETTLED_POSITION_POLICY
            if (atom["placement_policy"] == SETTLED_POSITION_POLICY
                    and ((atom.get("goal_provenance") or {}).get("derived") is not True
                         or not (atom.get("support_surface") or {}).get("support_entity_id"))):
                raise ValueError("Settled placement requires a derived release goal and bound support")
        if atom["kind"] == "navigation":
            if not atom.get("robot_entity_id"):
                raise ValueError("Navigation atom requires a robot")
            goals = atom.get("goal_candidates_xy_yaw")
            if (
                not isinstance(goals, list)
                or not goals
                or any(
                    not isinstance(g, (list, tuple))
                    or len(g) != 3
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in g)
                    for g in goals
                )
            ):
                raise ValueError("Navigation requires finite world x/y/yaw candidates")
            names = atom.get("base_joints")
            if names is not None and (
                not isinstance(names, list)
                or len(names) != 3
                or len(set(names)) != 3
                or any(type(v) is not str or not v for v in names)
            ):
                raise ValueError("Navigation base_joints must be an ordered distinct triple")
            atom["position_tolerance_m"] = NAVIGATION_POSITION_TOLERANCE_M
            atom["heading_required"] = False
            atom.setdefault("yaw_tolerance_rad", 0.20)
            atom.setdefault("hold_s", 0.1)
            for field in ("position_tolerance_m", "yaw_tolerance_rad", "hold_s"):
                if type(atom[field]) not in (int, float) or not math.isfinite(atom[field]) or atom[field] < 0:
                    raise ValueError("Navigation thresholds must be finite and nonnegative")
            continue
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
            atom.setdefault("require_rebound", True)
            if type(atom["require_rebound"]) is not bool:
                raise ValueError("Button rebound policy must be boolean")
            atom.setdefault("press_threshold_m", 0.0002)
            atom.setdefault("rebound_threshold_m", 0.00005)
            for field in ("press_threshold_m", "rebound_threshold_m"):
                if type(atom[field]) not in (int, float) or not math.isfinite(atom[field]) or atom[field] <= 0:
                    raise ValueError("Button thresholds must be finite and positive")
            continue
        entity = atom.get("robot_entity_id")
        robot = robot_manifests.get(entity)
        if not atom.get("gripper_owner_link"):
            from .placement_policy import distance_only

            if robot is None and distance_only(atom):
                # Position-only standalone tasks need no gripper resources.
                # Without an EE identity their grasp binding remains unbound.
                pass
            elif robot is None:
                raise ValueError("Missing robot component manifest for " + str(entity))
            else:
                frames = robot["semantics"]["planning_frames"]["entries"]
                ee = atom.get("ee_frame")
                if ee not in frames:
                    raise ValueError("Unbound gripper frame: " + str(ee))
                atom["gripper_owner_link"] = frames[ee]["owner_link"]
        if not atom.get("object_entity_id"):
            raise ValueError("Atomic object binding is required")
        attempt = atom.get("gripper_attempt")
        if attempt is not None:
            if not isinstance(attempt, dict) or set(attempt) - {"close_position_m"} != {"joint", "ordinal", "open_position_m", "tolerance_m"}:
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
        if attempt is not None and "close_position_m" in attempt:
            close = attempt["close_position_m"]
            if (type(close) not in (int, float) or not math.isfinite(close)
                    or close == attempt["open_position_m"]):
                raise ValueError("Gripper closing reference requires a distinct finite SI position")
        if atom["kind"] == "grasp":
            config_defaults = {
                k: p.default
                for k, p in inspect.signature(GraspMotionConfig).parameters.items()
                if p.default is not inspect.Parameter.empty
            }
            authored_rule = atom.get("grasp_rule", {})
            if set(authored_rule) - set(config_defaults):
                raise ValueError("Unknown grasp rule field")
            atom["grasp_rule"] = dict(config_defaults, **authored_rule)
            atom.setdefault("grasp_policy", DEFAULT_GRASP_POLICY)
            if atom["grasp_policy"] == BOTTOM_LIFT_POLICY and not atom.get("bottom_lift_collision_points_m"):
                raise ValueError("Bottom-lift grasp requires object-local collision hull points")
            if atom["grasp_policy"] in LIFT_POLICIES:
                default_lift = (DEFAULT_LIFT_ONCE_MINIMUM_M if atom["grasp_policy"] == "lift_once/1"
                                else DEFAULT_MINIMUM_LIFT_M)
                atom["grasp_rule"]["minimum_lift_m"] = authored_rule.get("minimum_lift_m", default_lift)
                if not (type(atom["grasp_rule"]["minimum_lift_m"]) in (int, float)
                        and math.isfinite(atom["grasp_rule"]["minimum_lift_m"])
                        and atom["grasp_rule"]["minimum_lift_m"] > 0):
                    raise ValueError("Lift-aware grasp requires positive minimum_lift_m")
            elif atom["grasp_policy"] != "relative_stability/2":
                raise ValueError("Unsupported newly compiled grasp policy")
            elif atom["grasp_rule"]["minimum_lift_m"] != 0:
                raise ValueError("Lift requirement must use a versioned lift-aware grasp policy")
        if atom["kind"] == "place":
            from .placement_policy import distance_only

            if "completion_rule" in atom:
                from .place_completion import default_rule
                rule = atom["completion_rule"]
                if (not isinstance(rule, dict) or set(rule) != set(default_rule())
                        or rule.get("policy") != "released_stable/1"
                        or any(type(rule[k]) not in (int, float) or not math.isfinite(rule[k]) or rule[k] <= 0
                               for k in default_rule() if k != "policy")):
                    raise ValueError("Invalid released-stable placement completion rule")
            if distance_only(atom):
                atom.setdefault("goal_quat_xyzw", [0, 0, 0, 1])
            required = ("goal_xyz_m",) if distance_only(atom) else ("goal_xyz_m", "goal_quat_xyzw", "release_joint", "release_position_m")
            for field in required:
                if field not in atom:
                    raise ValueError("Placement missing " + field)
        if "after_any" in atom:
            raise ValueError("after_any requires an explicit versioned relationships activation")
        if "heading_required" in atom and (atom["kind"] != "navigation" or type(atom["heading_required"]) is not bool):
            raise ValueError("heading_required is a boolean navigation policy")
        if not evaluation.get("relationships"):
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
        terminal_policy="physical_completion_before_controller_failure/1",
        post_failure_observation_s=1.0,
    )


def compile_spec(
    source, *, sample_id, duration_s, robot_manifests=None, grasp_overrides=None, read_goal=None,
    source_uri=None, read_resource=None, geometry_inputs=None, place_overrides=None,
):
    """Compile staged YAML or a mapping; the caller owns URI access and integrity checks."""
    if not isinstance(sample_id, str) or not sample_id:
        raise ValueError("sample_id must be nonempty")
    if type(duration_s) not in (int, float) or not math.isfinite(duration_s) or duration_s <= 0:
        raise ValueError("duration_s must be positive")
    raw = yaml.safe_load(Path(source).read_text()) if isinstance(source, (str, Path)) else source
    from .flip_box import compile_flip_spec, source_identity

    origin = source_uri if source_uri is not None else source if isinstance(source, (str, Path)) else None
    identity = source_identity(raw, origin)
    if identity is not None:
        result = compile_flip_spec(raw, sample_id=sample_id, duration_s=duration_s, identity=identity)
        from .source_actions import semantic_settings
        config = semantic_settings(raw).get("relationships")
        if config is not None:
            from .relationships import bind_relationships
            result = bind_relationships(result, config)
        return result
    from .fruit import compile_fruit_spec
    from .fruit import source_identity as fruit_identity

    identity = fruit_identity(raw, origin)
    if identity is not None:
        result = compile_fruit_spec(raw, sample_id=sample_id, duration_s=duration_s,
                                    identity=identity, geometry_inputs=geometry_inputs)
        from .source_actions import semantic_settings
        config = semantic_settings(raw).get("relationships")
        if config is not None:
            from .relationships import bind_relationships
            result = bind_relationships(result, config)
        return result
    robots = {
        k: yaml.safe_load(Path(v).read_text()) if isinstance(v, (str, Path)) else v
        for k, v in (robot_manifests or {}).items()
    }
    from .source_actions import semantic_settings

    evaluation = semantic_settings(raw)
    nodes = raw.get("scenario", {}).get("behavior", {}).get("task", {})
    if "atomic_tasks" not in evaluation and raw.get("schema") == "fastsim/2":
        from .unified_spec import compile_unified

        return compile_unified(
            raw, sample_id=sample_id, duration_s=duration_s, robot_manifests=robots,
            read_goal=read_goal, read_resource=read_resource or getattr(read_goal, "read_resource", None),
            extra_atoms=evaluation.get("semantic_tasks", []), grasp_overrides=grasp_overrides,
            place_overrides=place_overrides,
        )
    typed = any(
        isinstance(n, dict) and n.get("kind") == "action" and n.get("action", {}).get("type") in {"pick", "navigate"}
        for n in nodes.values()
    )
    if "atomic_tasks" not in evaluation and (typed or "semantic_tasks" in evaluation):
        from .typed_spec import compile_typed

        return compile_typed(
            raw,
            sample_id=sample_id,
            duration_s=duration_s,
            robot_manifests=robots,
            read_goal=read_goal,
            extra_atoms=evaluation.get("semantic_tasks", []),
            grasp_overrides=grasp_overrides,
            place_overrides=place_overrides,
        )
    spec = parse_document(raw, robots, place_overrides=place_overrides)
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
    from .placement_policy import compile_bindings
    if evaluation.get("relationships") is not None:
        from .relationships import bind_relationships
        spec = bind_relationships(spec, evaluation["relationships"])

    compile_bindings(spec["atoms"])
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
    if "scene019_profile" in evaluation:
        from .scene019_3d import LAST_ACTION_NODE, LEGACY_PROFILE, PROFILE
        from .source_actions import semantic_audit
        from .time_budget import simulation_duration_cap_s

        scene = raw.get("scenario", {}).get("scene", {})
        environment = scene.get("environment", {}).get("use", "")
        if evaluation["scene019_profile"] not in {LEGACY_PROFILE, PROFILE} or environment.split("@")[0] != "scene://milk22/scene019":
            raise ValueError("Invalid Scene019 profile or source scene")
        spec["scene019_profile"] = evaluation["scene019_profile"]
        spec["max_sim_duration_s"] = simulation_duration_cap_s(spec)
        spec["evaluation_deadline_s"] = min(float(duration_s), spec["max_sim_duration_s"])
        spec["source_action_audit"] = semantic_audit(raw, spec["atoms"], through_action=LAST_ACTION_NODE)
        spec["provenance"]["source_motion_range"] = [0, 99]
    return spec
