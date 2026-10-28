# Chinese UI text intentionally uses Chinese punctuation.
# ruff: noqa: RUF001

import csv
import json
import os
import shutil
from pathlib import Path
from types import SimpleNamespace

import pytest
from place_surface_fixtures import surface_fact

from fastsim_plugin_mission.evaluation import dashboard, dashboard_capture
from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.batch import publish
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, JointFact, PoseFact


def _physical_case(tmp_path, derived):
    provenance = dict(derived=derived,
                      method="source_urdf_fk_and_rigid_grasp" if derived else "explicit_source_object_target",
                      close_source_pointer="source.close", release_source_pointer="source.release")
    spec = compile_spec(dict(evaluation=dict(atomic_tasks=[dict(
        id="place", kind="place", label="payload placement", object_entity_id="objects.payload",
        robot_entity_id="robots.unit", gripper_owner_link="tcp", goal_xyz_m=[0, 0, 0],
        goal_quat_xyzw=[0, 0, 0, 1], release_joint="jaw", release_position_m=0, goal_provenance=provenance,
        support_surface=dict(support_entity_id="objects.support", binding_source="explicit_evaluation_binding"),
    )])), sample_id="source-goal", duration_s=.3)
    catalog = SimpleNamespace(links=(), articulations=[SimpleNamespace(
        entity_id="robots.unit", joints=[SimpleNamespace(authored_name="jaw", joint_id="jaw-id", position_unit="m")],
    )])
    engine = AtomicEvaluator(spec, catalog)
    for time, opening in ((0, -.02), (.1, 0), (.2, 0), (.3, 0)):
        stamp = EvidenceStamp("goal-run", 1, round(time*60), time, round(time*60)+1, 1, 1, "a"*64, 1, 0)
        engine.update(EvaluationSnapshot(
            stamp, ("objects.payload", "robots.unit", "objects.support"), (),
            (PoseFact("objects.payload", None, "world", (.09, 0, 0), (0, 0, 0, 1), (0, 0, 0)),),
            (JointFact("robots.unit", "jaw-id", opening, "m"),), (),
            surface_evidence=(surface_fact(stamp, "place", "objects.payload", "objects.support"),),
        ))
    result = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=.3))
    assert result["total_score"] == 60 and result["success"] is True
    action = result["actions"]["place"]
    assert action["goal_provenance"] == provenance and action["goal_derived"] is derived
    output = tmp_path / "results" / "batch"
    (output / "official").mkdir(parents=True)
    result.update(episode_id=1, scoring_directory=str(output / "episode-001"))
    (output / "official/001.json").write_text(json.dumps(result))
    manifest = dict(samples=[dict(sample_id="source-goal")], specs={"source-goal": spec}, episodes=[], cameras={},
                    batch_id="goal-provenance-batch", results_root=str(output.parent))
    summary = publish(output, manifest)
    assert summary["success_rate"] == 1 and summary["mean_score"] == 60
    with (output / "atomic-results.csv").open() as stream:
        row = next(csv.DictReader(stream))
    assert row["goal_derived"] == str(derived)
    assert row["goal_source"] == ("kinematic_derived" if derived else "source_yaml_explicit")
    text = (output / "report.md").read_text()
    assert "运动学推导（derived）" in text if derived else "源YAML显式物体目标" in text
    assert "admission/evaluation-spec.yaml" in text

    return action


@pytest.mark.parametrize("derived", [False, True])
def test_goal_provenance_survives_surface_score_batch_csv_and_report(tmp_path, derived):
    action = _physical_case(tmp_path, derived)
    assert action["metrics"]["surface_proximity"]["passed"] is True


@pytest.mark.skipif(os.environ.get("FASTSIM_TEST_BROWSER") != "1",
                    reason="Optional DOM check requires FASTSIM_TEST_BROWSER=1 in a browser-enabled environment")
@pytest.mark.parametrize("derived", [False, True])
def test_goal_provenance_display_keeps_source_and_derived_labels(tmp_path, derived):
    action = _physical_case(tmp_path, derived)
    pytest.importorskip("playwright.sync_api")
    executable = shutil.which("google-chrome") or shutil.which("chromium")
    if not executable:
        pytest.skip("Optional dashboard browser is not installed")
    template = Path(dashboard.__file__).with_name("web").joinpath("dashboard.html").read_text()
    with dashboard_capture.renderer(dict(browser_executable=executable, browser_sandbox=False)) as page:
        page.set_content(template)
        rendered = page.evaluate("a => metricText(a)", action)
        assert ("目标：运动学推导（derived）" if derived else "目标：源YAML显式") in rendered
        assert "9.00 cm / 10.00 cm" in rendered and "undefined" not in rendered
