import copy

import pytest

from fastsim_plugin_mission.evaluation.source_control_dag import analyze_control_dag, ordered_action_nodes
from fastsim_plugin_mission.evaluation.source_motion_ir import analyze_manipulation_cycles
from test_source_motion_ir import source, custom, pose, jaw


def adjustment(joint="wrist", value=.1):
    return dict(kind="action", action=dict(type="move_to_joint_state", robot="unit", joints={joint:value}))


def alternative():
    return dict(entry="first", first=dict(kind="evaluation", mode="check", next=dict(success=["adjust"],failure=["done"])),
                adjust=dict(**adjustment(), next=dict(success=["done"])), done=dict(kind="success"))


def parallel():
    return dict(entry="fork", fork=dict(kind="success", next=dict(success=["flow", "adjust"])),
                flow=dict(kind="action", action=dict(type="custom",robot="unit",motions=[dict(kind="fluid",emitter="outlet")]),
                          next=dict(success=[dict(node="join",input="fluid")])),
                adjust=dict(**adjustment(), next=dict(success=[dict(node="join",input="arm")])),
                join=dict(kind="join",mode="and",fork=dict(node="fork",port="success"),inputs=["fluid","arm"],next=dict(success=["done"])),
                done=dict(kind="success"))


def test_check_and_await_nodes_are_transparent_without_name_heuristics():
    task=alternative()
    assert ordered_action_nodes(task)==("adjust",)
    task["first"]["mode"]="await"
    assert ordered_action_nodes(task)==("adjust",)
    assert analyze_control_dag(task)["decisions"][0]["mode"]=="equivalent_tasks_with_joint_adjustments"


def test_parallel_fluid_and_joint_adjustment_preserve_explicit_join_inputs():
    result=analyze_control_dag(parallel())
    assert set(result["action_order"])=={"flow","adjust"}
    assert result["decisions"]==[dict(node_id="fork",mode="parallel_disjoint_resources",join="join")]
    assert {x["input"] for x in result["edges"] if x["target"]=="join"}=={"fluid","arm"}


@pytest.mark.parametrize("fault", ["dangling","unreachable","cycle","input","missing-join"])
def test_malformed_control_graphs_fail_closed(fault):
    task=parallel()
    if fault=="dangling":task["flow"]["next"]["success"]=["absent"]
    elif fault=="unreachable":task["unused"]=adjustment()
    elif fault=="cycle":task["done"]["next"]=dict(success=["fork"])
    elif fault=="input":task["flow"]["next"]["success"][0]["input"]="wrong"
    else:task["join"].pop("fork")
    with pytest.raises(ValueError):ordered_action_nodes(task)


def test_conditional_gripper_change_is_not_misclassified_as_posture():
    task=alternative();task["adjust"]["action"]["joints"]={"jaw":-.02}
    task["done"]=dict(kind="action",action=dict(type="release",robot="unit",joints={"jaw":0}))
    with pytest.raises(ValueError,match="ambiguous semantic"):
        ordered_action_nodes(task)


def test_conditional_navigation_or_pose_goal_cannot_be_unioned_as_one_task():
    for kind in ["navigate","pick","move"]:
        task=alternative();task["adjust"]["action"]=dict(type=kind,robot="unit")
        with pytest.raises(ValueError,match="ambiguous semantic"):
            ordered_action_nodes(task)


def test_parallel_aliases_cannot_hide_shared_joint_control():
    task=parallel();task["flow"]["action"]=dict(type="move_to_joint_state",robot="other-alias",joints={"wrist":.2})
    with pytest.raises(ValueError,match="overlapping resources"):
        ordered_action_nodes(task,robot_bindings={"other-alias":"unit"})


def test_custom_close_gets_object_only_from_declared_payload_not_node_names():
    raw=source();task=raw["scenario"]["behavior"]["task"]
    p=pose("beta",grasp=True);p.pop("grasp_object")
    task["arbitrary-6"]["action"]=custom(p,jaw(-.01))
    task["arbitrary-6"]["next"]=dict(success=["opaque-binding"])
    task["opaque-binding"]=dict(kind="action",action=custom(dict(
        kind="curobo_attachment",name="unrelated",robot="unit",solver_profile="planner",operation="attach",object="beta",link="tool")),
        next=dict(success=["arbitrary-7"]))
    raw["evaluation"]=dict(gripper_bindings=[dict(robot="unit",ee="tool",joint="jaw",open_position_m=0)])
    result=analyze_manipulation_cycles(raw)
    assert result["ready"] and [c["object_entity_id"]for c in result["cycles"]]==["objects.alpha","objects.beta"]
    assert result["cycles"][1]["object_binding_nodes"]==["opaque-binding"]
    invalid=copy.deepcopy(raw);invalid["scenario"]["behavior"]["task"]["opaque-binding"]["action"]["motions"][0]["link"]="foreign"
    assert not analyze_manipulation_cycles(invalid)["ready"]


def test_a_reachable_join_cannot_hide_a_branch_that_bypasses_it():
    task=parallel()
    task["flow"]["next"]["failure"]=["done"]
    with pytest.raises(ValueError):
        ordered_action_nodes(task)


def test_place_overrides_are_normalized_before_bindings_without_mutating_source():
    from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
    raw=source()
    robot=dict(semantics=dict(planning_frames=dict(entries={"tool":dict(owner_link="physical-tool")})))
    before=copy.deepcopy(raw)
    spec=compile_spec(raw,sample_id="override",duration_s=1,robot_manifests={"robots.unit":robot},
                      place_overrides=dict(placement_policy="position_only/2",position_only=True))
    assert len(spec["atoms"])==4 and raw==before
    places=[a for a in spec["atoms"]if a["kind"]=="place"]
    assert all(a["placement_policy"]=="position_only/2" and "support_surface" not in a for a in places)
    assert all(a["placement_grasp_binding"]["status"]=="bound" for a in places)
    with pytest.raises(ValueError,match="place_overrides"):
        compile_spec(raw,sample_id="invalid",duration_s=1,robot_manifests={"robots.unit":robot},
                     place_overrides=dict(unknown=True))


def test_explicit_custom_gripper_contract_rejects_optional_close_in_compile_pipeline():
    from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
    task=dict(entry="open",open=dict(kind="action",action=custom(jaw(0)),next=dict(success=["approach"])),
              approach=dict(kind="action",action=custom(pose("item",grasp=True)),next=dict(success=["check"])),
              check=dict(kind="evaluation",mode="check",next=dict(success=["close"],failure=["place"])),
              close=dict(kind="action",action=custom(jaw(-.02)),next=dict(success=["place"])),
              place=dict(kind="action",action=custom(pose("item")),next=dict(success=["release"])),
              release=dict(kind="action",action=custom(jaw(0))))
    raw=dict(schema="fastsim/2",scenario=dict(scene=dict(robots={"unit":{}},objects={"item":{}}),behavior=dict(task=task)),
             evaluation=dict(gripper_bindings=[dict(robot="unit",ee="tool",joint="jaw",open_position_m=0)]))
    robot=dict(semantics=dict(planning_frames=dict(entries={"tool":dict(owner_link="physical-tool")})))
    with pytest.raises(ValueError,match="ambiguous semantic"):
        compile_spec(raw,sample_id="conditional-close",duration_s=1,robot_manifests={"robots.unit":robot})


def test_control_order_does_not_erase_coffee_score_after_an_earlier_failed_place():
    from test_coffee_physical import atom, catalog, snapshot
    from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
    from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
    from fastsim_plugin_mission.evaluation.completion_policy import physical_completion
    first=dict(id="earlier-place",kind="place",object_entity_id="objects.cup",robot_entity_id="robots.unit",
               placement_policy="position_only/2",position_only=True,goal_xyz_m=[1,0,0])
    coffee=atom();coffee["control_dependencies"]=["earlier-place"]
    spec=compile_spec(dict(evaluation=dict(atomic_tasks=[first,coffee])),sample_id="independent-outcomes",duration_s=.3)
    evaluator=AtomicEvaluator(spec,catalog())
    evaluator.update(snapshot())
    point=evaluator.update(snapshot(.1,press=.0003))
    assert point["actions"]["coffee"]["score"]==100
    assert not physical_completion(spec,point["actions"])
    evaluator.update(snapshot(.2,press=.0003))
    evaluator.update(snapshot(.3,press=.0003))
    final=evaluator.report(dict(status="simulation_budget_exhausted",sim_duration_s=.3))
    assert final["actions"]["earlier-place"]["score"]==0
    assert final["actions"]["coffee"]["score"]==100
    assert final["total_score"]==50 and final["success"] is False
