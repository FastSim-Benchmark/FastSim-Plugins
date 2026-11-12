"""Lower source navigation and manipulation goals into the atomic contract.

External goal poses use the caller's native FastSim resource reader. Auxiliary control motions
are not scored as additional manipulation tasks. Other task goals must have
explicit evaluation atoms; their success cannot be inferred from action names.
"""

from __future__ import annotations

import copy

from .atomic_spec import compile_spec, graph, reject_multi_pose_lowering


def compile_typed(
    source, *, sample_id, duration_s, robot_manifests, read_goal=None, extra_atoms=(), grasp_overrides=None,
    place_overrides=None,
):
    if source.get("schema") == "fastsim/2":
        from .unified_spec import compile_unified

        return compile_unified(
            source, sample_id=sample_id, duration_s=duration_s, robot_manifests=robot_manifests,
            read_goal=read_goal, read_resource=getattr(read_goal, "read_resource", None),
            extra_atoms=extra_atoms, grasp_overrides=grasp_overrides,
            place_overrides=place_overrides,
        )
    raw = copy.deepcopy(source)
    task = raw["scenario"]["behavior"]["task"]
    nodes, forward, _ = graph(task)
    reject_multi_pose_lowering(nodes)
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

    def robot_entity(alias):
        name = raw.get("plugins", {}).get("mission", {}).get("bindings", {}).get(alias, alias)
        if name not in scene.get("robots", {}):
            raise ValueError("Unbound source robot: " + str(alias))
        return "robots." + name

    def motions(action):
        if action["type"] == "custom":
            return action.get("motions", [])
        if action["type"] in {"move", "place"}:
            result = [dict(kind="pose", target=action["pose"], ee=action["ee"])]
            if action["type"] == "place":
                result.append(dict(kind="joints", joints=action["gripper"]["open"]))
            return result
        if action["type"] == "release":
            return [dict(kind="joints", joints=action["joints"])]
        return []

    def entity(alias):
        matches = [group + "." + alias for group in ("objects", "articulations") if alias in scene.get(group, {})]
        if len(matches) != 1:
            raise ValueError("Unbound/ambiguous task object: " + alias)
        return matches[0]

    def goal_data(pose):
        data = pose["data"]
        if isinstance(data, str):
            if read_goal is None:
                raise ValueError("External task goal requires a FastSim resource reader: " + data)
            data = read_goal(data)
            if isinstance(data, dict):
                data = data.get("poses", data.get("data", data))
        if not isinstance(data, list) or not data:
            raise ValueError("Atomic placement needs authored goal candidates")
        from ..task.pose.models import PoseEntry

        for entry in data:
            PoseEntry(entry.get("name", "goal"), tuple(entry["position"]), tuple(entry["quaternion"]))
        return data

    previous_navigation, navigation_count = {}, {}
    for index, key in enumerate(ordered):
        action = nodes[key]["action"]
        if action["type"] == "navigate":
            from ..task.actions.authoring import compile_action
            from ..task.motions import NavigationMotion

            compiled = compile_action(action, name=key, path="scenario.behavior.task." + key + ".action")
            motion = compiled.motion_list[0]
            if not isinstance(motion, NavigationMotion):
                raise ValueError("navigate Action must compile to a NavigationMotion")
            robot = robot_entity(action["robot"])
            semantics = robot_manifests.get(robot, {}).get("semantics", {})
            declaration = semantics.get("embedded_base_joints")
            base_joints = None
            if declaration is not None:
                base_joints = semantics.get("groups", {}).get(declaration.get("group"))
                if (
                    not base_joints
                    or len(base_joints) != 3
                    or [semantics.get("joint_units", {}).get(name) for name in base_joints] != ["m", "m", "rad"]
                ):
                    raise ValueError("Navigation needs a declared ordered m/m/rad base resource group: " + key)
            navigation_count[robot] = navigation_count.get(robot, 0) + 1
            atoms.append(
                dict(
                    id=key,
                    kind="navigation",
                    label=action["robot"] + " · 导航 " + str(navigation_count[robot]),
                    robot_entity_id=robot,
                    goal_candidates_xy_yaw=[list(goal.row) for goal in motion.goals],
                    base_joints=base_joints,
                    after=[previous_navigation[robot]] if robot in previous_navigation else [],
                    source_nodes=[key],
                    source_pointer="scenario.behavior.task." + key,
                )
            )
            previous_navigation[robot] = key
            continue
        if action["type"] != "pick":
            continue
        obj = action["pose"]["pose"].get("object")
        object_entity = entity(obj)
        robot = action["robot"]
        owner = robot_entity(robot)
        grasp = dict(
            id=key,
            kind="grasp",
            label=obj + " · 抓取",
            object_entity_id=object_entity,
            robot_entity_id=owner,
            ee_frame=action["ee"],
            source_nodes=[key],
            source_pointer="scenario.behavior.task." + key,
        )
        atoms.append(grasp)
        authored_open = action.get("gripper", {}).get("open", {})
        if authored_open and len(authored_open) != 1:
            raise ValueError("Pick needs one declared gripper opening joint: " + key)
        pose_motion = None
        pose_id = None
        for following in ordered[index + 1 :]:
            candidate = nodes[following]["action"]
            if candidate.get("robot", robot) != robot:
                continue
            if candidate["type"] == "pick" and candidate["pose"]["pose"].get("object") == obj:
                raise ValueError("Pick has no declared release before a subsequent pick: " + key)
            for motion in motions(candidate):
                target = motion.get("target", {})
                bound_object = any(t.get("from_object") == obj for t in target.get("trans", []))
                if motion.get("kind") == "pose" and (bound_object or target.get("name") == "world_to_" + obj):
                    pose_motion, pose_id = motion, following
            ms = motions(candidate)
            detach = any(
                m.get("kind") == "physical_attachment" and m.get("operation") == "detach" and m.get("object") == obj
                for m in ms
            ) or candidate["type"] in {"place", "release"}
            releases = [m for m in ms if m.get("kind") == "joints" and len(m.get("joints", {})) == 1]
            if authored_open:
                opening_joint, opening_position = next(iter(authored_open.items()))
                matching = [m for m in releases if opening_joint in m["joints"] and
                            abs(m["joints"][opening_joint] - opening_position) <= 1e-9]
                # Pure physical grasp production has no attachment to detach.
                # Its declared opening at the object-bound goal is a release.
                if pose_motion is not None and matching:
                    detach = True
                    releases = matching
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
                robot_entity_id=owner,
                ee_frame=pose_motion["ee"],
                source_nodes=list(dict.fromkeys([pose_id, following])),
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
    for atom in extra_atoms:
        if not atom.get("source_nodes") or any(k not in nodes for k in atom["source_nodes"]):
            raise ValueError("Semantic task bindings must reference existing source Action nodes")
        atoms.append(copy.deepcopy(atom))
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
        owner = robot_entity(robot) if robot else None
        if key in picks:
            grasp, place = picks[key]
            identity = (owner, place["release_joint"])
            if closed.get(identity, False):
                raise ValueError("A repeated pick must have an authored gripper opening: " + key)
            epochs[identity] = epochs.get(identity, 0) + 1
            closed[identity] = True
            attempt = dict(
                joint=identity[1], open_position_m=grippers[identity], tolerance_m=0.005, ordinal=epochs[identity]
            )
            closing = action.get("gripper", {}).get("close", {})
            if identity[1] in closing:
                attempt["close_position_m"] = closing[identity[1]]
            grasp["gripper_attempt"] = copy.deepcopy(attempt)
            place["gripper_attempt"] = copy.deepcopy(attempt)
            continue
        commands = [action] if action["type"] == "grasp" else motions(action)
        for motion in commands:
            for joint, value in motion.get("joints", {}).items():
                identity = (owner, joint)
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
    from .place_completion import default_rule
    for atom in atoms:
        if atom["kind"] == "place":
            atom.setdefault("completion_rule", default_rule())
            atom["stable_release_hold_s"] = atom["completion_rule"]["hold_s"]
    from .source_actions import semantic_settings
    relationship_config = copy.deepcopy(semantic_settings(raw).get("relationships"))
    raw["evaluation"] = dict(atomic_tasks=atoms)
    if relationship_config is not None:
        raw["evaluation"]["relationships"] = relationship_config
    spec = compile_spec(
        raw,
        sample_id=sample_id,
        duration_s=duration_s,
        robot_manifests=robot_manifests,
        grasp_overrides=grasp_overrides,
        place_overrides=place_overrides,
    )
    spec["parser"] = "typed_pick_release_goals_and_explicit_other_atoms"
    spec["source_graph_node_count"] = len(nodes)
    from .source_actions import semantic_audit

    spec["source_action_audit"] = semantic_audit(source, spec["atoms"])
    spec["parser"] = "yaml_semantic_tasks/1"
    return spec
