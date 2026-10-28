"""Historical two-box specifications remain readable; new tasks select one box."""

import json
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from test_flip_box import feed, snapshot, source

from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_observer import AtomicEvaluationObserver
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.batch_statistics import aggregate
from fastsim_plugin_mission.evaluation.completion_policy import ANY_FLIP_SUCCESS


def spec(duration=300):
    path = Path(__file__).parent / "fixtures/flip_box_two_box_v1.json"
    result = json.loads(path.read_text())
    result.update(expected_duration_s=duration, evaluation_deadline_s=min(duration, 300))
    return result


def engine(duration=300):
    return AtomicEvaluator(spec(duration), SimpleNamespace(links=(), articulations=()))


@pytest.mark.parametrize("left,right,total", [(180, 0, 50), (0, 180, 50), (180, 90, 75)])
def test_any_one_box_normal_early_completion_settles_both_contributions(left, right, total):
    evaluator = engine()
    feed(evaluator, left, right)
    report = evaluator.report(dict(status="mission.completed", sim_duration_s=1))
    assert report["validity"] == "valid" and report["success"] is True
    assert report["total_score"] == total and report["coverage"] == dict(scored=2, eligible=2)
    assert report["success_policy"] == ANY_FLIP_SUCCESS
    assert all(a["status"] in {"completed", "failed"} for a in report["actions"].values())
    assert sum(a["success"] for a in report["actions"].values()) == 1
    summary = aggregate([dict(sample_id="flip-sample")], {"flip-sample": spec()}, [report])
    assert summary["success_rate"] == 1 and summary["mean_score"] == total
    assert summary["success_policy_by_sample"]["flip-sample"] == ANY_FLIP_SUCCESS


def observer(tmp_path, specification):
    value = AtomicEvaluationObserver(dict(
        output_directory=str(tmp_path), complete_run_at_deadline=True, specification=specification,
    ))
    calls = []
    value.lifecycle = SimpleNamespace(request_completion=lambda request: calls.append(request) or dict(won=True))
    value.lifecycle_document = dict(run_id="run")
    return value, calls


def test_one_box_requests_normal_completion_once_and_two_90s_do_not(tmp_path):
    evaluator = engine(1)
    feed(evaluator, 90, 90)
    report = evaluator.report(dict(status="simulation_budget_exhausted", sim_duration_s=1))
    assert report["total_score"] == 50 and report["success"] is False
    watching, calls = observer(tmp_path, spec())
    stamp = snapshot(1).evidence
    watching._complete_at_deadline(stamp, evaluator.report())
    assert calls == []
    evaluator = engine()
    feed(evaluator, 180, 0)
    watching._complete_at_deadline(stamp, evaluator.report())
    watching._complete_at_deadline(stamp, evaluator.report())
    assert len(calls) == 1
    assert calls[0].outcome == "succeeded"
    assert calls[0].summary["status"] == "mission.completed"
    assert calls[0].request_id == "mission-evaluation:tasks-completed"


@pytest.mark.parametrize("legacy_policy", [None, "all_atoms_pass_within_simulation_deadline_and_no_controller_failure"])
def test_old_specs_preserve_all_boxes_success_and_early_completion_requirement(legacy_policy, tmp_path):
    old = spec()
    if legacy_policy is None:
        old["aggregation"].pop("success")
    else:
        old["aggregation"]["success"] = legacy_policy
    evaluator = AtomicEvaluator(old, SimpleNamespace(links=(), articulations=()))
    feed(evaluator, 180, 0)
    result = evaluator.report(dict(status="mission.completed", sim_duration_s=1))
    assert result["success"] is None and result["validity"] == "invalid"
    watching, calls = observer(tmp_path, old)
    watching._complete_at_deadline(snapshot(1).evidence, evaluator.report())
    assert calls == []


def test_controller_failure_before_success_remains_failure_with_partial_contribution():
    evaluator = engine()
    feed(evaluator, 90, 0)
    result = evaluator.report(dict(status="failed", sim_duration_s=1, controller_failure={"kind": "ik_rejection"}))
    assert result["success"] is False and result["total_score"] == 25


def test_one_box_pass_does_not_mask_other_box_evidence_fault_or_end_run(tmp_path):
    evaluator = engine()
    evaluator.update(snapshot(0))
    point = snapshot(.25, 180)
    evaluator.update(replace(point, poses=point.poses[:1]))
    for t in (.5, .75, 1):
        live = evaluator.update(snapshot(t, 180))
    watching, calls = observer(tmp_path, spec())
    watching._complete_at_deadline(snapshot(1).evidence, live)
    assert calls == []
    result = evaluator.report(dict(status="mission.completed", sim_duration_s=1))
    assert result["validity"] == "invalid" and result["success"] is None


def test_one_box_verified_at_deadline_does_not_fail_due_to_other_box():
    evaluator = engine()
    evaluator.update(snapshot(0))
    for i in range(1, 1201):
        evaluator.update(snapshot(i / 4, 180 if i >= 1197 else 0, 0))
    result = evaluator.report(dict(status="simulation_time_limit", sim_duration_s=300))
    assert result["success"] is True and result["total_score"] == 50
    assert result["time_limit_exceeded"] is False


@pytest.mark.parametrize("angle,total,success", [(90, 50, False), (180, 100, True)])
def test_new_single_source_box_uses_full_100_point_scale_without_invented_second_box(angle, total, success):
    raw = source()
    del raw["scenario"]["scene"]["objects"]["box_right"]
    single = compile_spec(raw, sample_id="single", duration_s=1)
    assert len(single["atoms"]) == single["atomic_task_count"] == 1
    assert single["aggregation"]["max_score"] == 100
    assert single["source_action_audit"]["task_kind_counts"] == {"flip": 1}
    evaluator = AtomicEvaluator(single, SimpleNamespace(links=(), articulations=()))
    feed(evaluator, angle, 0)
    report = evaluator.report(dict(status="mission.completed" if success else "simulation_budget_exhausted",
                                  sim_duration_s=1))
    assert report["total_score"] == total and report["success"] is success
    assert report["max_score"] == 100 and list(report["actions"]) == ["flip.box_left"]
