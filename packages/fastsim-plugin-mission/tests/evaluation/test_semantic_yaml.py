import copy
from collections import Counter
from types import SimpleNamespace

import pytest
import yaml

from fastsim_plugin_mission.evaluation.analyze import analyze_batch
from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, JointFact, PoseFact


def robot():
    return dict(
        semantics=dict(
            planning_frames=dict(entries={"tool": dict(owner_link="physical_tool")}),
            groups={"travel": ["linear_one", "linear_two", "heading"]},
            embedded_base_joints=dict(group="travel"),
            joint_units={"linear_one": "m", "linear_two": "m", "heading": "rad"},
        )
    )


def source():
    # Node IDs deliberately carry no action-name semantics.
    actions = [
        dict(type="navigate", robot="unit", solver_profile="nav", position=[1, 2], yaw=0),
        dict(type="pick", robot="unit", ee="tool", pose=dict(pose=dict(object="payload"))),
        dict(type="move_to_joint_state", robot="unit", joints={"arm_axis": 0.3}),
        dict(type="navigate", robot="unit", solver_profile="nav", goalset=dict(poses=[dict(x=4, y=5, yaw=0)])),
        dict(
            type="move",
            robot="unit",
            ee="tool",
            pose=dict(
                name="arbitrary_relation",
                trans=[dict(from_object="payload", to_link="tool")],
                pose=dict(frame="world", data=[dict(position=[4, 5, 1], quaternion=[1, 0, 0, 0])]),
            ),
        ),
        dict(
            type="custom",
            robot="unit",
            motions=[
                dict(kind="physical_attachment", operation="detach", object="payload"),
                dict(kind="joints", joints={"finger": 0}),
            ],
        ),
        dict(type="custom", robot="unit", motions=[dict(kind="joints", joints={"finger": 0})] * 3),
    ]
    keys = ["n" + str(i) for i in range(len(actions))]
    task = dict(entry=keys[0])
    for index, action in enumerate(actions):
        task[keys[index]] = dict(kind="action", action=action)
        if index + 1 < len(keys):
            task[keys[index]]["next"] = dict(success=[keys[index + 1]])
    return dict(scenario=dict(scene=dict(robots={"unit": {}}, objects={"payload": {}}), behavior=dict(task=task)))


def compile_source(raw):
    return compile_spec(raw, sample_id="arbitrary", duration_s=1, robot_manifests={"robots.unit": robot()})


def test_unbound_articulated_interaction_requires_semantics_instead_of_silent_omission():
    raw = source()
    raw["scenario"]["scene"]["articulations"] = {"machine": {}}
    raw["scenario"]["behavior"]["task"]["n2"]["action"] = dict(
        type="move", robot="unit", ee="tool", pose=dict(name="arbitrary", trans=[],
        pose=dict(frame="object_link", object="machine", link="housing", data=[dict(
            position=[0,0,0], quaternion=[1,0,0,0])]))
    )
    with pytest.raises(ValueError, match="Unbound articulated-object interaction"):
        compile_source(raw)
    raw["scenario"]["evaluation"] = dict(schema="mission-semantic-evaluation/1", auxiliary_nodes=["n2"])
    assert len(compile_source(raw)["atoms"]) == 4


def test_production_scenario_can_declare_button_semantics_without_node_name_inference():
    raw = source()
    raw["scenario"]["scene"]["articulations"] = {"machine": {}}
    raw["scenario"]["evaluation"] = dict(schema="mission-semantic-evaluation/1", semantic_tasks=[dict(
        id="physical-effect", label="按下并回弹", kind="button", entity_id="articulations.machine",
        joint_id="axis", press_threshold_m=.0002, rebound_threshold_m=.00005, source_nodes=["n2"],
    )])
    spec = compile_source(raw)
    assert len(spec["atoms"]) == 5 and sum(a["kind"] == "button" for a in spec["atoms"]) == 1


def test_source_yaml_drives_variable_counts_and_auxiliary_audit():
    raw = source()
    spec = compile_source(raw)
    assert [a["kind"] for a in spec["atoms"]] == ["navigation", "grasp", "navigation", "place"]
    audit = spec["source_action_audit"]
    assert audit["source_action_node_count"] == 7
    assert audit["runtime_llm_required"] is False and audit["silently_omitted_nodes"] == []
    rows = {r["node_id"]: r for r in audit["nodes"]}
    assert rows["n2"]["disposition"] == rows["n6"]["disposition"] == "production_auxiliary"
    assert rows["n4"]["atomic_ids"] == ["n5"]  # Object pose and release form one placement.
    assert spec["atoms"][0]["base_joints"] == ["linear_one", "linear_two", "heading"]
    assert raw == source()  # Admission does not mutate the production YAML.
    task = raw["scenario"]["behavior"]["task"]
    task["entry"] = "n1"
    task["n2"]["next"] = dict(success=["n4"])
    del task["n0"], task["n3"]
    assert Counter(a["kind"] for a in compile_source(raw)["atoms"]) == {"grasp": 1, "place": 1}


def test_existing_nested_explicit_metrics_remain_an_explicit_opt_in():
    raw = source()
    raw["scenario"]["behavior"]["evaluation"] = dict(atomic_tasks=[dict(
        id="authored", kind="metrics", metrics={"at_goal": dict(
            kind="position_error", entity_id="payload", target=[1, 0, 0], tolerance=0.1,
        )},
    )])
    spec = compile_source(raw)
    assert spec["parser"] == "explicit_atomic_tasks" and len(spec["atoms"]) == 1


def test_renaming_nodes_does_not_change_task_classification():
    raw = source()
    task = raw["scenario"]["behavior"]["task"]
    mapping = {key: "renamed_" + str(31 * index) for index, key in enumerate(task) if key != "entry"}
    renamed = {"entry": mapping[task["entry"]]}
    for key, new in mapping.items():
        node = copy.deepcopy(task[key])
        if "next" in node:
            node["next"]["success"] = [mapping[k] for k in node["next"]["success"]]
        renamed[new] = node
    raw["scenario"]["behavior"]["task"] = renamed
    assert [a["kind"] for a in compile_source(raw)["atoms"]] == ["navigation", "grasp", "navigation", "place"]


def test_terminal_success_node_does_not_become_a_scored_task():
    raw = source()
    task = raw["scenario"]["behavior"]["task"]
    task["n6"]["next"] = dict(success=["done"])
    task["done"] = dict(kind="success")
    assert len(compile_source(raw)["atoms"]) == 4


def test_typed_place_is_one_placement_without_attachment_or_custom_node():
    raw = source()
    task = raw["scenario"]["behavior"]["task"]
    task["n4"]["action"].update(type="place", gripper=dict(open={"finger": 0}))
    task["n4"]["next"] = dict(success=["n6"])
    del task["n5"]
    spec = compile_source(raw)
    places = [a for a in spec["atoms"] if a["kind"] == "place"]
    assert len(places) == 1 and places[0]["source_nodes"] == ["n4"]


@pytest.mark.parametrize('planning_detach', [False, True])
def test_physical_pick_releases_by_authored_open_without_physical_attachment(planning_detach):
    raw = source()
    task = raw['scenario']['behavior']['task']
    task['n1']['action']['gripper'] = dict(open={'finger': 0}, close={'finger': -.02})
    task['n5']['action']['motions'] = [dict(kind='joints', joints={'finger': 0})]
    if planning_detach:
        task['n5']['action']['motions'].insert(0, dict(kind='curobo_attachment', operation='detach', object='payload'))
    spec = compile_source(raw)
    assert [a['kind'] for a in spec['atoms']] == ['navigation', 'grasp', 'navigation', 'place']
    assert spec['atoms'][-1]['source_nodes'] == ['n4','n5']


def test_unhandled_task_or_bad_explicit_binding_never_disappears():
    raw = source()
    raw["scenario"]["behavior"]["task"]["n2"]["action"] = dict(type="pour", robot="unit")
    with pytest.raises(ValueError, match="no semantic evaluator"):
        compile_source(raw)
    raw = source()
    raw["evaluation"] = dict(semantic_tasks=[dict(id="hint", kind="button", source_nodes=["missing"])])
    with pytest.raises(ValueError, match="existing source"):
        compile_source(raw)


def test_embedded_navigation_requires_component_axis_units():
    bad = robot()
    bad["semantics"]["joint_units"]["heading"] = "m"
    with pytest.raises(ValueError, match="m/m/rad"):
        compile_spec(source(), sample_id="s", duration_s=1, robot_manifests={"robots.unit": bad})


def nav_snapshot(t, *, heading=0, missing=False):
    stamp = EvidenceStamp("new-run", 1, round(t * 60), t, round(t * 60) + 1, 1, 1, "a" * 64, 1, 0)
    return EvaluationSnapshot(
        stamp,
        ("robots.unit",),
        (),
        (PoseFact("robots.unit", None, "world", (10, 20, 0), (0, 0, 0, 1), (0, 0, 0)),),
        ()
        if missing
        else (
            JointFact("robots.unit", "j1", 1, "m"),
            JointFact("robots.unit", "j2", 2, "m"),
            JointFact("robots.unit", "j3", heading, "rad"),
        ),
        (),
    )


def nav_engine():
    atom = dict(
        id="travel",
        kind="navigation",
        robot_entity_id="robots.unit",
        base_joints=["linear_one", "linear_two", "heading"],
        goal_candidates_xy_yaw=[[11, 22, 2], [11, 22, 0]],
        position_tolerance_m=0.15,
        heading_required=True,
    )
    spec = compile_spec(dict(evaluation=dict(atomic_tasks=[atom])), sample_id="s", duration_s=0.2)
    joints = tuple(
        SimpleNamespace(authored_name=name, joint_id="j" + str(i + 1), position_unit=unit)
        for i, (name, unit) in enumerate(zip(atom["base_joints"], ["m", "m", "rad"]))
    )
    catalog = SimpleNamespace(links=(), articulations=(SimpleNamespace(entity_id="robots.unit", joints=joints),))
    return AtomicEvaluator(spec, catalog)


def test_navigation_uses_physical_declared_base_and_one_complete_candidate():
    engine = nav_engine()
    assert engine.update(nav_snapshot(0))["coverage"]["scored"] == 0
    engine.update(nav_snapshot(0.1))
    engine.update(nav_snapshot(0.2, heading=1))
    report = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=0.2))
    action = report["actions"]["travel"]
    assert action["score"] == 100 and action["success"] is True
    assert action["metrics"]["actual_xy_yaw"] == (11, 22, 0)
    assert action["current_conditions_passed"] is True
    assert action["current_metrics"]["diagnostic_yaw_error_rad"] == pytest.approx(1)
    assert action["completed_at_sim_time_s"] == 0.1


def test_navigation_missing_evidence_is_unknown_not_model_failure():
    engine = nav_engine()
    for t in (0, 0.1, 0.2):
        engine.update(nav_snapshot(t, missing=True))
    report = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=0.2))
    assert report["total_score"] is None and report["actions"]["travel"]["status"] == "unknown"


@pytest.mark.parametrize(("distance", "passes"), [(0.50, True), (0.501, False)])
def test_navigation_uses_shared_xy_limit_and_ignores_heading(distance, passes):
    engine = nav_engine()
    atom = engine.states["travel"]["atom"]
    assert atom["position_tolerance_m"] == 0.50
    assert atom["heading_required"] is False
    atom["goal_candidates_xy_yaw"] = [[11 + distance, 22, 2], [100, 100, 0]]
    for t in (0, 0.1, 0.2):
        engine.update(nav_snapshot(t))
    report = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=0.2))
    assert report["success"] is passes
    assert report["total_score"] == (100 if passes else 0)
    assert report["actions"]["travel"]["metrics"]["diagnostic_yaw_error_rad"] == pytest.approx(2)

def test_position_only_navigation_can_score_with_no_measured_base_yaw():
    from dataclasses import replace

    engine = nav_engine()
    for t in (0, 0.1, 0.2):
        snapshot = nav_snapshot(t)
        engine.update(replace(snapshot, joints=snapshot.joints[:2]))
    report = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=0.2))
    assert report["success"] is True
    assert report["actions"]["travel"]["metrics"]["diagnostic_yaw_error_rad"] is None


def test_semantic_mode_rejects_old_fixed_list_that_omits_navigation(tmp_path):
    from fastsim_plugin_mission.evaluation.batch_config import admit, load_config

    for name, doc in [
        ("source", source()),
        ("robot", robot()),
        ("run", {"name": "never-runs"}),
        ("rules", {"atomic_tasks": []}),
    ]:
        (tmp_path / (name + ".yaml")).write_text(yaml.safe_dump(doc))
    episode = dict(
        id="s",
        source_yaml="source.yaml",
        run_yaml="run.yaml",
        evaluation_yaml="rules.yaml",
        duration_s=1,
        robot_manifests={"robots.unit": "robot.yaml"},
    )
    cfg = dict(
        schema="fastsim-evaluation-batch/1",
        project="project.yaml",
        output_directory="run",
        scoring=dict(decomposition="semantic_tasks"),
        episodes=[episode],
    )
    (tmp_path / "batch.yaml").write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError, match="cannot replace"):
        admit(episode, load_config(tmp_path / "batch.yaml"))


def test_analysis_and_batch_admission_compile_source_without_any_model_service(tmp_path):
    (tmp_path / "source.yaml").write_text(yaml.safe_dump(source()))
    (tmp_path / "robot.yaml").write_text(yaml.safe_dump(robot()))
    (tmp_path / "run.yaml").write_text("name: no-inference\n")
    cfg = dict(
        schema="fastsim-evaluation-batch/1",
        project="project.yaml",
        output_directory="run",
        scoring=dict(decomposition="semantic_tasks"),
        episodes=[
            dict(
                id="sample",
                run_yaml="run.yaml",
                source_yaml="source.yaml",
                duration_s=1,
                robot_manifests={"robots.unit": "robot.yaml"},
                atomic_namespace="group",
            )
        ],
    )
    (tmp_path / "batch.yaml").write_text(yaml.safe_dump(cfg))
    result = analyze_batch(tmp_path / "batch.yaml", tmp_path / "analysis")
    assert result["episodes"][0]["atomic_task_count"] == 4
    assert (tmp_path / "analysis/001-decomposition.md").is_file()
    data = yaml.safe_load((tmp_path / "analysis/001-spec.yaml").read_text())
    assert data["atoms"][2]["after"] == ["group:n0"]
    assert data["source_action_audit"]["nodes"][0]["atomic_ids"] == ["group:n0"]
