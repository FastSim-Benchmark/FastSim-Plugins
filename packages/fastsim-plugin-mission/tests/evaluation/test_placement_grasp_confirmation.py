"""Alternative placement evidence binds one source grasp, never a future use."""

from copy import deepcopy
from types import SimpleNamespace

import pytest
from place_surface_fixtures import surface_fact

from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, JointFact, PoseFact


def grasp(key="g1", *, obj="item", ordinal=None, robot="robot", ee="tcp"):
    # These fixtures exercise the frozen legacy placement-confirmation policy.
    atom = dict(id=key, kind="grasp", object_entity_id=obj, robot_entity_id=robot, gripper_owner_link=ee,
                grasp_policy="relative_stability/2")
    if ordinal:
        atom["gripper_attempt"] = dict(joint="finger", ordinal=ordinal, open_position_m=0, tolerance_m=.005)
    return atom


def place(key="p1", *, obj="item", goal=1, ordinal=None, robot="robot", ee="tcp", **extra):
    atom = dict(id=key, kind="place", object_entity_id=obj, robot_entity_id=robot,
                gripper_owner_link=ee, goal_xyz_m=[goal, 0, 0],
                support_surface=dict(support_entity_id="support", binding_source="explicit_evaluation_binding"), **extra)
    if ordinal:
        atom["gripper_attempt"] = dict(joint="finger", ordinal=ordinal, open_position_m=0, tolerance_m=.005)
    return atom


def engine(atoms, *, duration=.3):
    spec = compile_spec(dict(evaluation=dict(atomic_tasks=atoms)), sample_id="confirmation", duration_s=duration)
    catalog = SimpleNamespace(links=[SimpleNamespace(entity_id="robot", authored_name="tcp", link_id="tcp-id")],
                              articulations=[SimpleNamespace(entity_id="robot", joints=[SimpleNamespace(
                                  authored_name="finger", joint_id="finger-id", position_unit="m")])])
    return spec, AtomicEvaluator(spec, catalog)


def test_lift_standard_cannot_be_bypassed_by_sliding_to_placement_goal():
    atom = grasp(ordinal=1)
    atom.pop('grasp_policy')  # Newly compiled tasks use the lift-aware standard.
    spec, evaluator = engine([atom, place(ordinal=1)])
    assert spec['atoms'][0]['grasp_policy'] == 'lifted_relative_stability/1'
    evaluator.update(point(0, 0))
    evaluator.update(point(.1, 1))
    evaluator.update(point(.3, 1))
    actions = evaluator.report(dict(status='simulation_budget_exhausted', sim_duration_s=.3))['actions']
    assert actions['p1']['success'] is True
    assert actions['g1']['success'] is False and actions['g1']['score'] == 0
    assert 'placement_confirmation' not in actions['g1']


def point(t, x, *, opening=-.02, missing_tcp=False, other=0, second_place_object="item"):
    stamp = EvidenceStamp("confirmation", 1, round(t*60), t, round(t*60)+1, 1, 1, "a"*64, 1, 0)
    poses = [PoseFact("item", None, "world", (x, 0, 0), (0, 0, 1, 0), (0, 0, 0)),
             PoseFact("other", None, "world", (other, 0, 0), (0, 0, 0, 1), (0, 0, 0))]
    if not missing_tcp:
        poses.append(PoseFact("robot", "tcp-id", "world", (0, 0, 0), (0, 0, 0, 1), (0, 0, 0)))
    return EvaluationSnapshot(stamp, ("item", "other", "robot", "support"), (("tcp-id", "robot"),), tuple(poses),
                              (JointFact("robot", "finger-id", opening, "m"),), (), surface_evidence=tuple(
                                  surface_fact(stamp, key, obj, "support")
                                  for key, obj in (("p", "item"), ("p1", "item"), ("p2", second_place_object))))


@pytest.mark.parametrize("distance,score,passed", [(.05,100,True), (.08,80,True), (.10,60,True), (.10001,0,False)])
def test_root_distance_needs_no_gripper_catalog_joint_release_orientation_or_hold(distance, score, passed):
    spec = compile_spec(dict(evaluation=dict(atomic_tasks=[dict(id="p", kind="place", object_entity_id="item",
                       robot_entity_id="robot", goal_xyz_m=[0,0,0], support_surface=dict(
                           support_entity_id="support", binding_source="explicit_evaluation_binding"))])), sample_id="root-only", duration_s=.1)
    evaluator = AtomicEvaluator(spec, SimpleNamespace(links=(), articulations=()))
    evaluator.update(point(0, distance))
    evaluator.update(point(.1, distance))
    result = evaluator.report(dict(status="simulation_budget_exhausted", sim_duration_s=.1))
    action = result["actions"]["p"]
    assert action["score"] == score and action["success"] is passed
    assert action["placement_policy"] == "root_distance_and_surface_gap/3"
    assert set(action["metrics"]) == {"position", "place_region", "surface_proximity"}
    assert "stable_release_observed" not in action


@pytest.mark.parametrize("independent", ["pending", "failed", "unavailable"])
def test_same_attempt_placement_confirms_pending_failed_or_unavailable_independent_grasp(independent):
    _spec, evaluator = engine([grasp(ordinal=1), place(ordinal=1, after=["g1"])])
    evaluator.update(point(0, 0, missing_tcp=independent == "unavailable"))
    if independent == "failed":
        evaluator.states["g1"]["detector"].state = "failed"
        evaluator.states["g1"]["detector"].last_result = dict(state="failed", reason="relative_pose_not_stable")
    evaluator.update(point(.1, 1))
    evaluator.update(point(.2, 2))
    evaluator.update(point(.3, 2))
    result = evaluator.report(dict(status="simulation_budget_exhausted", sim_duration_s=.3))
    action = result["actions"]["g1"]
    assert action["score"] == 100 and action["success"] is True
    assert action["success_basis"] == "placement_confirmation" and action["confirmed_by_place_id"] == "p1"
    assert action["placement_confirmation"]["attempt_ordinal"] == 1
    assert action["placement_confirmation"]["distance_m"] == 0
    assert "independent_grasp_metrics" in action
    if independent == "unavailable":
        assert action["independent_grasp_evidence_errors"] == ["required_pose_unavailable"]
    assert result["total_score"] == 100 and result["success"] is True
    assert result["actions"]["p1"]["completion_locked"] is True


def test_other_object_and_future_source_grasp_are_not_confirmed_by_one_placement():
    _spec, evaluator = engine([grasp(), place(), grasp("other-g", obj="other"),
                               grasp("g2", ordinal=2), place("p2", ordinal=2)])
    evaluator.update(point(0, 1))
    actions = evaluator.report()["actions"]
    assert actions["g1"]["success_basis"] == "placement_confirmation"
    assert actions["other-g"]["status"] != "completed"
    assert actions["g2"]["status"] != "completed"
    assert actions["p2"]["status"] != "completed"
    evaluator.update(point(.1, 1))
    assert evaluator.report()["actions"]["g2"]["status"] != "completed"


def test_repeated_same_object_can_begin_next_source_cycle_after_leaving_previous_goal():
    _spec, evaluator = engine([grasp(), place(), grasp("g2"), place("p2", goal=2)])
    evaluator.update(point(0, 1))
    assert evaluator.report()["actions"]["g2"]["status"] != "completed"
    evaluator.update(point(.1, 1.2))
    evaluator.update(point(.2, 2))
    assert evaluator.report()["actions"]["g2"]["confirmed_by_place_id"] == "p2"


def test_later_source_attempt_with_same_goal_requires_actual_new_close_ordinal():
    _spec, evaluator = engine([grasp(ordinal=1), place(ordinal=1),
                               grasp("g2", ordinal=2), place("p2", ordinal=2)], duration=1)
    evaluator.update(point(0, 1))
    evaluator.update(point(.1, 1))
    assert evaluator.report()["actions"]["g2"]["status"] != "completed"
    evaluator.update(point(.2, 1, opening=0))
    evaluator.update(point(.45, 1, opening=0))
    evaluator.update(point(.5, 1, opening=-.02))
    assert evaluator.report()["actions"]["g2"]["confirmed_by_place_id"] == "p2"


@pytest.mark.parametrize("different", ["object_entity_id", "robot_entity_id", "gripper_owner_link", "ordinal"])
def test_binding_never_crosses_object_robot_ee_or_attempt(different):
    pick, put = grasp(ordinal=1), place(ordinal=1)
    if different == "ordinal":
        put["gripper_attempt"]["ordinal"] = 2
    else:
        put[different] = "different"
    spec = compile_spec(dict(evaluation=dict(atomic_tasks=[pick,put])), sample_id="binding", duration_s=1)
    assert spec["atoms"][1]["placement_grasp_binding"]["status"] == "unbound"


def test_ambiguous_and_tampered_source_bindings_fail_closed():
    with pytest.raises(ValueError, match="Ambiguous"):
        engine([grasp(), grasp("g2"), place()])
    spec, evaluator = engine([grasp(), place()])
    spec = deepcopy(spec)
    spec["atoms"][1]["placement_grasp_binding"]["grasp_atomic_id"] = "future"
    with pytest.raises(ValueError, match="inconsistent"):
        AtomicEvaluator(spec, SimpleNamespace(links=(), articulations=()))


def test_controller_failure_preserves_confirmed_pair_and_fails_unfinished_pair():
    _spec, evaluator = engine([grasp(), place(), grasp("g2", obj="other"), place("p2", obj="other")])
    evaluator.update(point(0, 0, second_place_object="other"))
    evaluator.update(point(.1, 1, second_place_object="other"))
    result = evaluator.report(dict(status="failed", sim_duration_s=.1, controller_failure=dict(kind="ik_rejection")))
    assert [a["score"] for a in result["actions"].values()] == [100,100,0,0]
    assert result["total_score"] == 50 and result["success"] is False
    assert result["actions"]["g1"]["settlement_reason"] == "preserved_verified_completion"


def test_new_runtime_requires_surface_and_distance_even_if_spec_omits_old_policy_tag():
    spec, _evaluator = engine([place(release_joint="finger", release_position_m=0)])
    frozen = deepcopy(spec)
    frozen["atoms"][0].pop("placement_policy")
    frozen["atoms"][0].pop("placement_grasp_binding")
    evaluator = AtomicEvaluator(frozen, SimpleNamespace(links=(), articulations=[SimpleNamespace(entity_id="robot",
        joints=[SimpleNamespace(authored_name="finger", joint_id="finger-id", position_unit="m")])]))
    evaluator.update(point(0,1))
    evaluator.update(point(.1,1))
    evaluator.update(point(.3,1))
    result = evaluator.report(dict(status="simulation_budget_exhausted", sim_duration_s=.3))
    assert result["actions"]["p1"]["score"] == 100 and result["success"] is True


def test_new_partial_grasp_rule_is_fully_serialized_but_old_frozen_partial_rule_keeps_five_degrees():
    import math

    atom = grasp()
    atom["grasp_rule"] = dict(position_tolerance_m=.003)
    spec, evaluator = engine([atom])
    assert spec["atoms"][0]["grasp_rule"]["rotation_tolerance_rad"] == pytest.approx(math.radians(30))
    frozen = deepcopy(spec)
    frozen["atoms"][0].pop("grasp_policy")
    frozen["atoms"][0]["grasp_rule"] = dict(position_tolerance_m=.003)
    old = AtomicEvaluator(frozen, SimpleNamespace(links=[SimpleNamespace(
        entity_id="robot", authored_name="tcp", link_id="tcp-id")], articulations=()))
    assert old.states["g1"]["detector"].config.rotation_tolerance_rad == pytest.approx(math.radians(5))


def test_confirmation_cannot_hide_an_incomplete_or_gapped_whole_evaluation_window():
    _spec, evaluator = engine([grasp(), place()], duration=1)
    evaluator.update(point(0,1))
    evaluator.update(point(1,1))
    result = evaluator.report(dict(status="simulation_budget_exhausted", sim_duration_s=1))
    assert result["validity"] == "invalid" and result["success"] is None and result["total_score"] is None
    assert "physical_snapshot_gap" in result["evidence_errors"]


def test_canonical_confirmation_roundtrips_through_csv_summary_and_readable_report(tmp_path):
    import csv
    import json

    from fastsim_plugin_mission.evaluation.artifacts import write_json
    from fastsim_plugin_mission.evaluation.batch import publish

    spec, evaluator = engine([grasp(ordinal=1), place(ordinal=1)])
    evaluator.update(point(0,0,missing_tcp=True))
    evaluator.update(point(.1,1))
    evaluator.update(point(.3,1))
    result = evaluator.report(dict(status="simulation_budget_exhausted", sim_duration_s=.3))
    result.update(episode_id=1, run_id="confirmation", scoring_directory=str(tmp_path))
    write_json(tmp_path / "official/001.json", result)
    summary = publish(tmp_path, dict(samples=[dict(sample_id="confirmation")],
                                    specs=dict(confirmation=spec), cameras={}))
    assert summary["mean_score"] == 100 and summary["atomic_tasks"]["g1"]["success_rate"] == 1
    with (tmp_path / "atomic-results.csv").open(newline="") as stream:
        rows = {row["id"]: row for row in csv.DictReader(stream)}
    pick = rows["g1"]
    assert pick["success_basis"] == "placement_confirmation" and pick["confirmed_by_place_id"] == "p1"
    confirmation = json.loads(pick["placement_confirmation"])
    assert confirmation["object_entity_id"] == "item" and confirmation["robot_entity_id"] == "robot"
    assert confirmation["gripper_owner_link"] == "tcp" and confirmation["attempt_ordinal"] == 1
    assert json.loads(pick["independent_grasp_metrics"])["state"] != "passed"
    assert json.loads(rows["p1"]["placement_grasp_binding"])["grasp_atomic_id"] == "g1"
    assert rows["p1"]["placement_policy"] == "root_distance_and_surface_gap/3"
    report = (tmp_path / "report.md").read_text()
    assert "抓取补判依据" in report and "p1" in report and "100.00" in report


def test_verified_completion_is_not_overwritten_by_later_ik_failure():
    spec, evaluator = engine([grasp(), place()])
    assert spec['terminal_policy'] == 'physical_completion_before_controller_failure/1'
    evaluator.update(point(0, 0))
    evaluator.update(point(.1, 1))
    result = evaluator.report(dict(status='failed', sim_duration_s=.1,
                                  controller_failure=dict(kind='ik_rejection')))
    assert result['validity'] == 'valid' and result['total_score'] == 100
    assert result['success'] is True and result['controller_failure'] is True
    assert result['completed_before_controller_failure'] is True
    assert result['terminal_failure_settled'] is False


def test_frozen_terminal_policy_still_replays_legacy_failure():
    spec, evaluator = engine([grasp(), place()])
    spec.pop('terminal_policy')
    evaluator.update(point(0, 0))
    evaluator.update(point(.1, 1))
    result = evaluator.report(dict(status='failed', sim_duration_s=.1,
                                  controller_failure=dict(kind='ik_rejection')))
    assert result['success'] is False and result['total_score'] == 100
    assert result['completed_before_controller_failure'] is False
