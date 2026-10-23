import copy

import pytest

from fastsim_plugin_mission.evaluation.source_motion_ir import (
    analyze_manipulation_cycles,
    flatten_source_motions,
    require_manipulation_cycles,
)


def pose(obj, *, grasp=False):
    return dict(
        kind="pose", name="arbitrary-pose-label", robot="unit", ee="tool",
        **({"grasp_object": obj} if grasp else {}),
        target=dict(
            name="world_to_tool" if grasp else "world_to_" + obj,
            pose=dict(source="inline", frame="object" if grasp else "world",
                      **({"object": obj} if grasp else {}),
                      data=[dict(name="candidate", position=[1, 2, 3], quaternion=[1, 0, 0, 0])]),
            trans=[] if grasp else [dict(name=obj + "_to_tool", position=[0, 0, .1], quaternion=[1, 0, 0, 0])],
        ),
    )


def jaw(value, label="arbitrary-joint-label"):
    return dict(kind="joints", name=label, robot="unit", joints={"jaw": value})


def custom(*motions):
    motions = copy.deepcopy(list(motions))
    used = set()
    for index, motion in enumerate(motions):
        if motion["name"] in used:
            motion["name"] += "-" + str(index)
        used.add(motion["name"])
    return dict(type="custom", robot="unit", motions=motions)


def source():
    actions = [
        custom(jaw(0)),
        custom(pose("alpha", grasp=True), jaw(-.02)),
        custom(dict(kind="curobo_attachment", name="arbitrary-payload-label", robot="unit", solver_profile="planner",
                    operation="attach", object="alpha", link="tool")),
        custom(pose("alpha")),
        custom(jaw(-.016), jaw(-.0085), jaw(0)),
        custom(jaw(0), jaw(0)),
        dict(type="pick", robot="unit", ee="tool", pose=pose("beta", grasp=True)["target"],
             gripper=dict(open={"jaw": 0}, close={"jaw": -.01})),
        custom(pose("beta")),
        custom(jaw(0)),
    ]
    task = dict(schema="mission-blueprint/3", entry="arbitrary-0")
    for i, action in enumerate(actions):
        task["arbitrary-" + str(i)] = dict(kind="action", action=action,
                                            next=dict(success=["arbitrary-" + str(i+1)]) if i+1 < len(actions) else {})
    return dict(schema="fastsim/2", name="unrelated-task-name", scenario=dict(
        scene=dict(robots={"unit": {}}, objects={"alpha": {}, "beta": {}}), behavior=dict(task=task)))


def test_mixed_actions_compile_one_tape_and_preserve_same_node_pose_close_order():
    raw = source()
    tape = flatten_source_motions(raw)
    same = [e for e in tape if e.node_id == "arbitrary-1"]
    assert [e.motion.kind.value for e in same] == ["pose", "joints"]
    assert [e.motion_index for e in same] == [0, 1]
    result = require_manipulation_cycles(raw)
    assert [c["object_entity_id"] for c in result["cycles"]] == ["objects.alpha", "objects.beta"]
    assert result["runtime_llm_required"] is False
    assert len(result["cycles"]) == 2
    assert [c["attempt_ordinal"] for c in result["cycles"]] == [1, 2]
    assert result["cycles"][0]["release_source_pointer"].endswith("motions[2]")
    assert raw == source()


def test_empty_repeated_and_staged_opening_are_not_new_tasks_or_label_based():
    result = require_manipulation_cycles(source())
    assert len(result["cycles"]) == 2
    reasons = [r["reason"] for r in result["auxiliary_commands"]]
    assert reasons.count("empty_or_repeated_opening") == 3
    assert reasons.count("closed_gripper_adjustment") == 2


def test_node_and_motion_renaming_does_not_change_cycles_when_open_reference_is_explicit():
    raw = source()
    before = require_manipulation_cycles(raw)
    task = raw["scenario"]["behavior"]["task"]
    mapping = {k: "new-" + str(i*31) for i, (k, v) in enumerate(task.items())
               if isinstance(v, dict) and v.get("kind") == "action"}
    renamed = dict(schema="mission-blueprint/3", entry=mapping[task["entry"]])
    for old, new in mapping.items():
        node = copy.deepcopy(task[old])
        for index, motion in enumerate(node["action"].get("motions", [])):
            motion["name"] = "unrelated-label-" + str(len(renamed)) + "-" + str(index)
        if node["next"]:
            node["next"]["success"] = [mapping[k] for k in node["next"]["success"]]
        renamed[new] = node
    raw["scenario"]["behavior"]["task"] = renamed
    after = require_manipulation_cycles(raw)
    assert [c["object_entity_id"] for c in before["cycles"]] == [c["object_entity_id"] for c in after["cycles"]]


def test_missing_object_goal_is_explicitly_rejected_without_fk_permission():
    raw = source()
    raw["scenario"]["behavior"]["task"]["arbitrary-3"]["action"] = custom(dict(
        kind="joints", name="placement-branch", robot="unit", joints={"arm": 1.0}, solver_profile="planner"))
    analysis = analyze_manipulation_cycles(raw)
    assert analysis["ready"] is False
    assert any(i["code"] == "explicit_object_placement_goal_missing" for i in analysis["issues"])
    with pytest.raises(ValueError, match="explicit_object_placement_goal_missing"):
        require_manipulation_cycles(raw)
    assert len(analyze_manipulation_cycles(raw, allow_derived_goals=True)["cycles"]) == 2


def test_missing_open_reference_is_not_inferred_from_joint_values_or_motion_labels():
    raw = source()
    task = raw["scenario"]["behavior"]["task"]
    task["arbitrary-6"]["action"] = custom(pose("beta", grasp=True), jaw(-.01))
    analysis = analyze_manipulation_cycles(raw)
    assert analysis["ready"] is False
    assert any(i["code"] == "gripper_open_reference_missing" for i in analysis["issues"])


def test_conflicting_grasp_and_payload_object_is_not_silently_selected():
    raw = source()
    raw["scenario"]["behavior"]["task"]["arbitrary-2"]["action"]["motions"][0]["object"] = "beta"
    with pytest.raises(ValueError, match="conflicting_object_binding"):
        require_manipulation_cycles(raw)


def test_explicit_gripper_binding_supports_all_custom_without_open_close_labels():
    raw = source()
    raw["scenario"]["behavior"]["task"]["arbitrary-6"]["action"] = custom(pose("beta", grasp=True), jaw(-.01))
    raw["evaluation"] = dict(gripper_bindings=[dict(robot="unit", ee="tool", joint="jaw", open_position_m=0)])
    result = require_manipulation_cycles(raw)
    assert len(result["cycles"]) == 2
    assert all(c["open_reference_source"].startswith("evaluation.gripper_bindings") for c in result["cycles"])


@pytest.mark.parametrize("fault", ["branch", "loop", "unreachable"])
def test_ambiguous_control_paths_are_rejected(fault):
    raw = source()
    task = raw["scenario"]["behavior"]["task"]
    if fault == "branch":
        task["arbitrary-0"]["next"]["success"].append("arbitrary-2")
    elif fault == "loop":
        task["arbitrary-8"]["next"] = dict(success=["arbitrary-0"])
    else:
        task["hidden"] = copy.deepcopy(task["arbitrary-8"])
    with pytest.raises(ValueError):
        flatten_source_motions(raw)


def test_full_run_integrates_navigation_mixed_grasps_and_explicit_button_without_irrelevant_fk():
    from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec

    raw = source()
    task = raw["scenario"]["behavior"]["task"]
    task["entry"] = "travel"
    task["travel"] = dict(kind="action", action=dict(
        type="navigate", robot="unit", solver_profile="nav", position=[1, 2], yaw=.2,
    ), next=dict(success=["arbitrary-0"]))
    task["arbitrary-8"]["next"] = dict(success=["effect"])
    task["effect"] = dict(kind="action", action=custom(dict(
        kind="joints", name="arbitrary-button-drive", robot="unit", joints={"button_axis": -.001},
    )))
    raw["scenario"]["scene"]["articulations"] = {"switch": {}}
    raw["evaluation"] = dict(semantic_tasks=[dict(
        id="button-effect", kind="button", label="explicit physical effect", entity_id="articulations.switch",
        joint_id="axis", source_nodes=["effect"],
    )])
    robot = dict(semantics=dict(
        planning_frames=dict(entries={"tool": dict(owner_link="physical-tool")}),
        groups=dict(travel=["base_x", "base_y", "base_yaw"]),
        embedded_base_joints=dict(group="travel"), joint_units=dict(base_x="m", base_y="m", base_yaw="rad"),
    ))

    def forbidden(*args, **kwargs):
        pytest.fail("explicit object goals must not require unrelated source FK assets")

    compiled = compile_spec(raw, sample_id="mixed-full-run", duration_s=300,
                            robot_manifests={"robots.unit": robot}, read_resource=forbidden)
    assert compiled["parser"] == "yaml_semantic_tasks/2"
    assert [a["kind"] for a in compiled["atoms"]] == ["navigation", "grasp", "place", "grasp", "place", "button"]
    audit = compiled["source_action_audit"]
    assert audit["source_action_node_count"] == 11
    assert audit["silently_omitted_nodes"] == [] and audit["runtime_llm_required"] is False
    assert audit["task_kind_counts"] == {"navigation": 1, "grasp": 2, "place": 2, "button": 1}
    assert all(a["goal_provenance"]["derived"] is False for a in compiled["atoms"] if a["kind"] == "place")


def test_full_run_unknown_action_is_rejected_instead_of_silently_disappearing():
    from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec

    raw = source()
    raw["scenario"]["behavior"]["task"]["arbitrary-0"]["action"] = dict(type="pour", robot="unit")
    with pytest.raises(ValueError, match="unsupported Action type"):
        compile_spec(raw, sample_id="unknown", duration_s=300)


def test_declared_gripper_ee_wins_over_legacy_open_label_on_shared_robot_alias():
    from fastsim_plugin_mission.evaluation.source_motion_ir import declared_grippers

    raw = source()
    raw["scenario"]["behavior"]["task"]["arbitrary-0"]["action"] = custom(jaw(0, "open"))
    # Another production frame on the same actor must not confuse an already
    # explicit typed jaw/tool declaration.
    raw["scenario"]["behavior"]["task"]["arbitrary-5"]["action"] = custom(dict(
        kind="pose", name="unrelated-other-tool", robot="unit", ee="other-tool",
        target=dict(name="world_to_other-tool", trans=[], pose=dict(source="inline", frame="world",
                    data=[dict(name="candidate", position=[0, 0, 0], quaternion=[1, 0, 0, 0])])),
    ))
    binding = declared_grippers(raw)[0]
    assert binding.ee_frame == "tool" and binding.joint == "jaw"
