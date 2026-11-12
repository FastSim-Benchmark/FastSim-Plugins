"""Full Run semantic lowering over one canonical mixed Action/Motion tape."""

from __future__ import annotations

import copy

from ..task.motions.models import NavigationMotion, PoseMotion
from ..task.pose.codec import decode_target
from .source_actions import semantic_audit
from .source_motion_ir import analyze_manipulation_cycles, flatten_source_motions


def compile_unified(
    source, *, sample_id, duration_s, robot_manifests, read_goal=None, read_resource=None,
    extra_atoms=(), grasp_overrides=None, place_overrides=None,
):
    from .atomic_spec import compile_spec
    from .source_targets import SourceTargetResolver

    analysis = analyze_manipulation_cycles(
        source, allow_derived_goals=True, robot_manifests=robot_manifests, read_resource=read_resource,
    )
    if not analysis["ready"]:
        raise ValueError("Source semantic decomposition is ambiguous: " + ", ".join(
            issue["code"] + " at " + issue["source_pointer"] for issue in analysis["issues"]))
    tape = flatten_source_motions(source)
    resolver = SourceTargetResolver(source, tape, read_resource=read_resource, read_goal=read_goal,
                                    robot_manifests=robot_manifests)
    atoms = []
    used = set()

    def identity(event, kind):
        key = event.node_id
        if key in used:
            key += ":" + kind + ":motion-" + str(event.motion_index)
        if key in used:
            raise ValueError("Source contains duplicate semantic task identity")
        used.add(key)
        return key

    previous_navigation, navigation_count = {}, {}
    for event in tape:
        motion = event.motion
        if not isinstance(motion, NavigationMotion):
            continue
        robot = event.robot_entity_id
        semantics = robot_manifests.get(robot, {}).get("semantics", {})
        declaration = semantics.get("embedded_base_joints")
        base_joints = None
        if declaration is not None:
            base_joints = semantics.get("groups", {}).get(declaration.get("group"))
            if (not base_joints or len(base_joints) != 3
                    or [semantics.get("joint_units", {}).get(name) for name in base_joints] != ["m", "m", "rad"]):
                raise ValueError("Navigation needs a declared ordered m/m/rad base resource group: " + event.node_id)
        navigation_count[robot] = navigation_count.get(robot, 0) + 1
        key = identity(event, "navigation")
        atoms.append(dict(
            id=key, kind="navigation", label=motion.robot+" · 导航 "+str(navigation_count[robot]),
            robot_entity_id=robot, goal_candidates_xy_yaw=[list(goal.row) for goal in motion.goals],
            base_joints=base_joints, after=[previous_navigation[robot]] if robot in previous_navigation else [],
            source_nodes=[event.node_id], source_pointer=event.source_pointer, source_motion_ordinal=event.ordinal,
        ))
        previous_navigation[robot] = key
    for cycle in analysis["cycles"]:
        close, release = tape[cycle["close_ordinal"]], tape[cycle["release_ordinal"]]
        obj = cycle["object_entity_id"].removeprefix("objects.")
        target = (decode_target(cycle["place_goal_target"], cycle["place_goal_source_pointer"])
                  if cycle["place_goal_target"] else None)
        goals = resolver.resolve_cycle(
            object_alias=obj, robot_alias=cycle["robot_alias"], ee_frame=cycle["ee_frame"],
            close_ordinal=cycle["close_ordinal"], release_ordinal=cycle["release_ordinal"],
            place_motion_ordinal=cycle["place_motion_ordinal"], explicit_target=target,
        )
        infer_receiver = getattr(read_goal, "infer_world_goal_receiver", None)
        if not goals.get("goal_reference_entity_id") and callable(infer_receiver):
            binding = infer_receiver(goals.get("goal_candidates", []),
                                     {item["object_entity_id"] for item in analysis["cycles"]})
            if binding is not None:
                receiver_provenance = binding.pop("provenance")
                goals["support_surface"] = binding
                goals.setdefault("goal_provenance", {})["derived_support_binding"] = receiver_provenance
        provenance = goals.get("goal_provenance")
        if not isinstance(provenance, dict) or type(provenance.get("derived")) is not bool:
            raise ValueError("Every object goal must state its explicit/derived provenance")
        cycle["goal_derived"] = goals["goal_provenance"]["derived"]
        cycle["goal_provenance"] = goals["goal_provenance"]
        attempt = dict(
            joint=cycle["gripper_joint"], open_position_m=cycle["open_position_m"], tolerance_m=.005,
            ordinal=cycle["attempt_ordinal"], close_position_m=cycle["close_position_m"],
        )
        common = dict(
            object_entity_id=cycle["object_entity_id"], robot_entity_id=cycle["robot_entity_id"],
            ee_frame=cycle["ee_frame"], gripper_attempt=attempt,
        )
        atoms.append(dict(
            id=identity(close, "grasp"), kind="grasp", label=obj+" · 抓取", **copy.deepcopy(common),
            source_nodes=list(dict.fromkeys([close.node_id, *cycle["object_binding_nodes"]])),
            source_pointer=close.source_pointer, source_motion_ordinal=close.ordinal,
        ))
        goal_event = tape[cycle["place_motion_ordinal"]] if cycle["place_motion_ordinal"] is not None else release
        frames = robot_manifests.get(cycle["robot_entity_id"], {}).get("semantics", {}).get(
            "planning_frames", {}).get("entries", {})
        owner = frames.get(cycle["ee_frame"], {}).get("owner_link")
        approach_nodes = [event.node_id for event in tape
                          if close.ordinal < event.ordinal <= release.ordinal
                          and event.robot_entity_id == cycle["robot_entity_id"]
                          and isinstance(event.motion, PoseMotion)
                          and event.motion.ee in {cycle["ee_frame"], owner}]
        atoms.append(dict(
            id=identity(release, "place"), kind="place", label=obj+" · 放置", **copy.deepcopy(common),
            source_nodes=list(dict.fromkeys([*approach_nodes, goal_event.node_id, release.node_id])),
            source_pointer=release.source_pointer, source_motion_ordinal=release.ordinal,
            release_joint=cycle["gripper_joint"], release_position_m=cycle.get("release_position_m", cycle["open_position_m"]),
            **goals,
        ))
    nodes = source["scenario"]["behavior"]["task"]
    for atom in extra_atoms:
        if not atom.get("source_nodes") or any(key not in nodes for key in atom["source_nodes"]):
            raise ValueError("Semantic task bindings must reference existing source Action nodes")
        if atom["id"] in used:
            raise ValueError("Duplicate explicit semantic task identity")
        used.add(atom["id"])
        atoms.append(copy.deepcopy(atom))
    order = {event.node_id: event.ordinal for event in reversed(tape)}
    atoms.sort(key=lambda atom: atom.get("source_motion_ordinal", min(
        (order[key] for key in atom["source_nodes"]), default=len(tape))))
    from .source_control_dag import analyze_control_dag, declared_gripper_joints

    control_audit = analyze_control_dag(
        source["scenario"]["behavior"]["task"],
        robot_bindings=source.get("plugins", {}).get("mission", {}).get("bindings", {}),
        gripper_joints=declared_gripper_joints(source),
    )
    if control_audit["decisions"]:
        # Dependencies follow authored reachability, not the arbitrary order
        # between independent branches in a topological serialization.
        following = {key: set() for key in control_audit["node_order"]}
        for edge in control_audit["edges"]:
            following[edge["source"]].add(edge["target"])
        reaches = {}
        for key in reversed(control_audit["node_order"]):
            reaches[key] = set(following[key]).union(*(reaches[k] for k in following[key]))

        def ends(atom, *, start=False):
            keys = set(atom["source_nodes"])
            return {key for key in keys if not any(
                (key in reaches[other] if start else other in reaches[key])
                for other in keys if other != key)}

        for index, atom in enumerate(atoms):
            required = []
            for earlier in atoms[:index]:
                if all(last in reaches[first] for first in ends(earlier) for last in ends(atom, start=True)):
                    required.append(earlier["id"])
            if required:
                # Source control order is not a prerequisite that an earlier
                # physical outcome earned a passing score. Activation of
                # repeated manipulations uses gripper_attempt, while each
                # independent button/fluid outcome keeps its own evidence.
                atom["control_dependencies"] = list(dict.fromkeys(required))
    from .source_actions import semantic_settings

    supports = semantic_settings(source).get("place_supports", {})
    places = {a["id"]: a for a in atoms if a["kind"] == "place"}
    if not isinstance(supports, dict) or set(supports) - set(places):
        raise ValueError("evaluation.place_supports must reference compiled source placement IDs")
    for key, support in supports.items():
        places[key]["support_surface"] = copy.deepcopy(support)
    if not atoms:
        raise ValueError("No semantic task outcomes; provide explicit evaluation.atomic_tasks")
    raw = copy.deepcopy(source)
    from .place_completion import default_rule
    for atom in atoms:
        if atom["kind"] == "place":
            atom.setdefault("completion_rule", default_rule())
            atom["stable_release_hold_s"] = atom["completion_rule"]["hold_s"]
    from .source_actions import semantic_settings
    container_placements = copy.deepcopy(semantic_settings(raw).get('container_placements', []))
    grasp_retry_policy = semantic_settings(raw).get('grasp_retry_policy')
    from .source_actions import semantic_settings
    relationship_config = copy.deepcopy(semantic_settings(raw).get("relationships"))
    raw["evaluation"] = dict(atomic_tasks=atoms)
    if relationship_config is not None:
        raw["evaluation"]["relationships"] = relationship_config
    if grasp_retry_policy:
        raw['evaluation']['grasp_retry_policy'] = grasp_retry_policy
    if container_placements:
        raw['evaluation']['container_placements'] = container_placements
    spec = compile_spec(raw, sample_id=sample_id, duration_s=duration_s,
                        robot_manifests=robot_manifests, grasp_overrides=grasp_overrides,
                        place_overrides=place_overrides)
    spec["parser"] = "yaml_semantic_tasks/2"
    spec["source_graph_node_count"] = analysis["source_action_count"]
    spec["source_action_audit"] = semantic_audit(source, spec["atoms"])
    spec["source_action_audit"]["policy"] = "semantic_tasks/2"
    spec["source_motion_audit"] = analysis
    spec["source_control_audit"] = control_audit
    return spec
