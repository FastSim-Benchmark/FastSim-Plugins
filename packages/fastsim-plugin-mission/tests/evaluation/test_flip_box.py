"""Named flip task, physical orientation tiers and terminal score preservation."""

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.batch_statistics import aggregate
from fastsim_plugin_mission.evaluation.flip_box import FlipDetector, source_identity
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, PoseFact


def source(name="flip_box-receiver85-layout000-appearance00"):
    return dict(
        schema="fastsim/2", name=name,
        scenario=dict(scene=dict(objects={
            "box_left": dict(use="object://station/flip_box-box_left-appearance-00@1.0.0"),
            "box_right": dict(use="object://station/flip_box-box_left-appearance-01@1.0.0"),
            "table": dict(use="object://station/table@1.0.0", static=True),
        }), behavior=dict(task=dict(
            name="flip-two-cardboard-boxes-label-up", entry="expert",
            expert=dict(kind="action", action=dict(type="custom", motions=[])),
        ))),
    )


def spec(duration=300):
    raw = source()
    raw["scenario"]["evaluation"] = dict(
        schema="mission-semantic-evaluation/1", flip_box=dict(target_entity="objects.box_left"),
    )
    return compile_spec(raw, sample_id="flip-sample", duration_s=duration)


def quaternion(degrees, axis="x"):
    values = [0.0, 0.0, 0.0, math.cos(math.radians(degrees) / 2)]
    values["xyz".index(axis)] = math.sin(math.radians(degrees) / 2)
    return tuple(values)


def snapshot(t, left=0, right=0, *, run="run", initial_inverted=False, yaw=False):
    # Production boxes begin with q=(1, 0, 0, 0), so an extra 180 degree x
    # rotation represents their actual initial mesh orientation.
    offset = 180 if initial_inverted else 0
    poses = tuple(
        PoseFact(
            "objects." + name, None, "world", (1, 2, .9), quaternion(angle + offset, "z" if yaw else "x"), (0, 0, 0),
        )
        for name, angle in (("box_left", left), ("box_right", right))
    )
    stamp = EvidenceStamp(run, 1, round(t * 60), t, round(t * 60) + 1, 1, 1, "a" * 64, 1, 0)
    return EvaluationSnapshot(stamp, ("objects.box_left", "objects.box_right"), (), poses, (), ())


def engine(duration=300):
    return AtomicEvaluator(spec(duration), SimpleNamespace(links=(), articulations=()))


def feed(e, left, right, *, initial_inverted=False):
    e.update(snapshot(0, initial_inverted=initial_inverted))
    for t in (.25, .5, .75, 1.0):
        e.update(snapshot(t, left, right, initial_inverted=initial_inverted))


def test_authored_flip_name_bypasses_expert_graph_and_scores_only_explicit_box():
    result = spec()
    assert result["parser"] == "flip_box_single_object_orientation/2"
    assert result["aggregation"]["score"] == "mean"
    assert result["atomic_task_count"] == 1
    assert [a["object_entity_id"] for a in result["atoms"]] == ["objects.box_left"]
    assert [a["max_score"] for a in result["atoms"]] == [100]
    assert all(a["source_nodes"] == [] for a in result["atoms"])
    audit = result["source_action_audit"]
    assert audit["source_action_node_count"] == 1 and audit["task_kind_counts"] == {"flip": 1}
    assert audit["runtime_llm_required"] is False and audit["silently_omitted_nodes"] == []
    assert audit["nodes"][0]["disposition"] == "replaced_by_named_physical_rule"


def test_only_source_name_or_exact_uri_segment_routes_and_conflicts_fail():
    assert source_identity(source("unclassified"), "s3://bucket/tasks/flip_box/layout.yaml")["field"] == "source_uri"
    assert source_identity(source("move_box-layout000"), "s3://bucket/tasks/move_box/layout.yaml") is None
    assert source_identity(source("not_flip_box"), "s3://bucket/tasks/not_flip_box/layout.yaml") is None
    for name, uri in (("fruit-layout", "s3://bucket/flip_box/layout.yaml"),
                      ("flip_box-layout", "s3://bucket/move_box/layout.yaml")):
        with pytest.raises(ValueError, match="different tasks"):
            source_identity(source(name), uri)


@pytest.mark.parametrize("count", [0, 2, 3])
def test_ambiguous_box_set_is_rejected(count):
    raw = source()
    raw["scenario"]["scene"]["objects"] = {f"box_{i}": {} for i in range(count)}
    with pytest.raises(ValueError, match="exactly one dynamic box"):
        compile_spec(raw, sample_id="sample", duration_s=300)


def test_sole_dynamic_source_box_is_selected_without_alias_or_side_assumptions():
    raw = source()
    objects = raw["scenario"]["scene"]["objects"]
    objects["parcel_opaque"] = objects.pop("box_right")
    objects.pop("box_left")
    compiled = compile_spec(raw, sample_id="single", duration_s=300)
    assert compiled["atomic_task_count"] == 1
    assert compiled["atoms"][0]["object_entity_id"] == "objects.parcel_opaque"
    assert compiled["atoms"][0]["max_score"] == 100
    assert compiled["source_action_audit"]["target_selection"] == {
        "policy": "sole_source_dynamic_box", "target_entity": "objects.parcel_opaque",
    }


@pytest.mark.parametrize("configuration", [
    {"target_entity": "box_left"}, {"target_entity": "objects.table"},
    {"target_entity": "objects.missing"}, {"target_entity": True},
    {"target_entity": None}, {"target_entity": "objects.box_left", "unknown": 1}, [],
])
def test_invalid_or_ambiguous_target_selection_is_rejected(configuration):
    raw = source()
    raw["evaluation"] = {"flip_box": configuration}
    with pytest.raises(ValueError, match="flip_box"):
        compile_spec(raw, sample_id="selected", duration_s=300)


def test_other_box_does_not_contribute_and_selected_right_box_scores_50_then_100():
    raw = source()
    raw["evaluation"] = {"flip_box": {"target_entity": "objects.box_right"}}
    compiled = compile_spec(raw, sample_id="selected", duration_s=300)
    evaluator = AtomicEvaluator(compiled, SimpleNamespace(links=(), articulations=()))
    feed(evaluator, 180, 0)
    assert evaluator.report()["provisional_score"] == 0
    for t in (1.25, 1.5, 1.75, 2.):
        evaluator.update(snapshot(t, 180, 90))
    assert evaluator.report()["provisional_score"] == 50
    assert evaluator.report()["task_completion_satisfied"] is False
    for t in (2.25, 2.5, 2.75, 3.):
        evaluator.update(snapshot(t, 0, 180))
    report = evaluator.report(dict(status="mission.completed", sim_duration_s=3.))
    assert report["total_score"] == 100 and report["success"] is True
    assert list(report["actions"]) == ["flip.box_right"]


def test_initially_inverted_boxes_start_at_zero_and_both_flipped_score_100():
    e = engine()
    e.update(snapshot(0, initial_inverted=True))
    assert e.report()["provisional_score"] == 0
    for t in (.25, .5, .75, 1.0):
        live = e.update(snapshot(t, 180, 180, initial_inverted=True))
    assert live["provisional_score"] == 100
    report = e.report(dict(status="mission.completed", sim_duration_s=1.0))
    assert report["success"] is True and report["total_score"] == 100
    assert report["score_aggregation"] == "mean"
    assert all(a["metrics"]["initial_stamp"]["sim_time_s"] == 0 for a in report["actions"].values())
    assert all(a["metrics"]["initial_quat_xyzw"][0] == pytest.approx(1) for a in report["actions"].values())


def test_pure_world_yaw_180_is_not_overturning():
    e = engine(1.0)
    e.update(snapshot(0))
    for t in (.25, .5, .75, 1.0):
        e.update(snapshot(t, 180, 180, yaw=True))
    result = e.report(dict(status="simulation_budget_exhausted", sim_duration_s=1.0))
    assert result["total_score"] == 0 and result["success"] is False
    assert all(a["metrics"]["angle_deg"] == pytest.approx(0) for a in result["actions"].values())


def test_yaw_of_initially_inverted_box_is_still_zero_flip():
    d = FlipDetector(spec()["atoms"][0])
    d.update(snapshot(0, initial_inverted=True))
    for t in (.25, .5, .75, 1):
        point = snapshot(t, initial_inverted=True)
        # q_z(180) * q_x(180) = q_y(180), a world-yaw-only change.
        point = replace(point, poses=(replace(point.poses[0], quat_xyzw=(0, 1, 0, 0)), point.poses[1]))
        value = d.update(point)
    assert value["angle_deg"] == pytest.approx(0) and value["earned_score"] == 0


@pytest.mark.parametrize("angle,score", [(79.99, 0), (80, 50), (90, 50), (100, 50), (100.01, 0),
                                         (169.99, 0), (170, 100), (180, 100)])
def test_tolerance_bands_require_continuous_075_second_hold(angle, score):
    detector = FlipDetector(spec()["atoms"][0])
    detector.update(snapshot(0))
    for t in (.25, .5, .75):
        result = detector.update(snapshot(t, angle))
        assert result["earned_score"] == 0
    assert detector.update(snapshot(1.0, angle))["earned_score"] == score


def test_90_degree_out_and_back_does_not_accumulate_180_or_short_holds():
    d = FlipDetector(spec()["atoms"][0])
    d.update(snapshot(0))
    for t, angle in ((.25, 90), (.5, 90), (.75, 0), (1, 90), (1.25, 90), (1.5, 0)):
        assert d.update(snapshot(t, angle))["earned_score"] == 0
    for t in (1.75, 2, 2.25, 2.5):
        value = d.update(snapshot(t, 90))
    assert value["earned_score"] == 50 and value["passed"] is False
    assert d.update(snapshot(2.75, 0))["earned_score"] == 50


def test_controller_failure_retains_selected_box_partial_score():
    e = engine()
    feed(e, 90, 180)
    result = e.report(dict(status="failed", sim_duration_s=1, controller_failure={"kind": "ik_rejection"}))
    assert result["total_score"] == 50 and result["success"] is False
    assert [a["score"] for a in result["actions"].values()] == [50]
    assert [a["success"] for a in result["actions"].values()] == [False]
    summary = aggregate([dict(sample_id="flip-sample")], {"flip-sample": spec()}, [result])
    assert summary["mean_score"] == 50 and summary["success_rate"] == 0
    assert [a["mean_score"] for a in summary["atomic_tasks"].values()] == [50]
    assert "arithmetic mean" in summary["policy"]["episode_score"]


def test_300_second_timeout_retains_partial_score_and_fails_unfinished():
    e = engine()
    e.update(snapshot(0))
    for i in range(1, 1201):
        e.update(snapshot(i / 4, 90, 0))
    result = e.report(dict(status="simulation_time_limit", sim_duration_s=300))
    assert result["total_score"] == 50 and result["success"] is False
    assert result["time_limit_exceeded"] and result["validity"] == "valid"


@pytest.mark.parametrize("fault", ["missing", "quaternion", "gap"])
def test_missing_invalid_or_gapped_physical_evidence_is_unknown(fault):
    e = engine(1)
    e.update(snapshot(0))
    point = snapshot(.25)
    if fault == "missing":
        point = replace(point, poses=point.poses[1:])
    elif fault == "quaternion":
        point = replace(point, poses=(replace(point.poses[0], quat_xyzw=(0, 0, 0, 0)), point.poses[1]))
    if fault != "gap":
        e.update(point)
    e.update(snapshot(.5))
    e.update(snapshot(.75))
    e.update(snapshot(1))
    result = e.report(dict(status="simulation_budget_exhausted", sim_duration_s=1))
    assert result["total_score"] is None and result["success"] is None
    assert result["validity"] == "invalid"


def test_first_pose_and_latched_tiers_never_cross_run_identity():
    e = engine()
    feed(e, 180, 180)
    with pytest.raises(ValueError, match="Run/generation changed"):
        e.update(snapshot(1.25, 180, 180, run="another-run"))
    new = engine()
    value = new.update(snapshot(0, 180, 180, run="another-run"))
    assert value["provisional_score"] == 0
    assert all(a["metrics"]["initial_stamp"]["run_id"] == "another-run" for a in value["actions"].values())


def test_stability_reached_after_deadline_is_not_credited():
    e = engine(.9)
    feed(e, 180, 180)
    result = e.report(dict(status="simulation_budget_exhausted", sim_duration_s=1))
    assert result["total_score"] == 0 and result["success"] is False


def test_batch_admission_routes_original_uri_without_expert_semantic_resources(tmp_path, monkeypatch):
    import yaml

    from fastsim_plugin_mission.evaluation.batch_config import admit

    original = tmp_path / "source.yaml"
    raw = source("unclassified")
    rules = tmp_path / "evaluation.yaml"
    rules.write_text(yaml.safe_dump(dict(semantic_tasks=[], flip_box=dict(target_entity="objects.box_right"))))
    original.write_text(yaml.safe_dump(raw))

    def forbidden(*args, **kwargs):
        pytest.fail("flip source routing must not need expert action-library bindings")

    monkeypatch.setattr("fastsim_plugin_mission.evaluation.native_binding.semantic_inputs", forbidden)
    uri = "s3://bucket/production/flip_box/layout_000.yaml"
    episode = dict(
        id="sample", source_yaml=dict(uri=uri, local=str(original)), duration_s=300,
        robot_manifests={"robots.g2": "missing-expert-manifest.yaml"}, evaluation_yaml=str(rules),
    )
    cfg = dict(
        config_path=str(tmp_path / "batch.yaml"), config_sha256="a" * 64, output_directory=str(tmp_path / "output"),
        project=str(tmp_path / "normal.project.yaml"), model_plugin=dict(use="plugin://fastsim/model-paused@0.1.0"),
    )
    admitted = admit(episode, cfg)
    compiled = admitted["specification"]
    assert compiled["parser"] == "flip_box_single_object_orientation/2"
    assert compiled["source_action_audit"]["identity"] == dict(field="source_uri", value=uri)
    assert admitted["provenance"]["source_yaml"]["uri"] == uri


def test_real_analyze_batch_accepts_flip_audit_and_exports_one_atom_without_llm(tmp_path, monkeypatch):
    import json

    import yaml

    from fastsim_plugin_mission.evaluation import analyze

    config = tmp_path / "batch.yaml"
    config.write_text(yaml.safe_dump(dict(
        schema="fastsim-evaluation-batch/1", output_directory="results", project="project.yaml",
        episodes=[dict(id="flip-sample", source_yaml="flip_box/source.yaml", duration_s=300)],
    )))
    compiled = spec()
    monkeypatch.setattr(analyze, "admit", lambda episode, cfg: dict(
        specification=compiled, provenance={"source_yaml": {"uri": "s3://bucket/flip_box/source.yaml"}},
        source_yaml="s3://bucket/flip_box/source.yaml", project=cfg["project"],
    ))
    output = tmp_path / "analysis"
    report = analyze.analyze_batch(config, output)
    assert report["runtime_llm_required"] is False
    assert report["episodes"][0]["atomic_task_count"] == 1
    assert report["episodes"][0]["task_kind_counts"] == {"flip": 1}
    assert report["episodes"][0]["source_action_node_count"] == 1
    decomposition = json.loads((output / "001-decomposition.json").read_text())
    assert [atom["kind"] for atom in decomposition["atoms"]] == ["flip"]
    assert decomposition["source_action_audit"]["nodes"][0]["node_id"] == "expert"
    assert "不调用大模型" in (output / "001-decomposition.md").read_text()
