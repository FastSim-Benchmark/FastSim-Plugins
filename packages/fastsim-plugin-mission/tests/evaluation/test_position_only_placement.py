# ruff: noqa: RUF001
"""Explicit distance-only opt-in leaves all other surface-gated places intact."""

import json
import shutil
from dataclasses import replace
from types import SimpleNamespace

import pytest
from PIL import Image
from test_place_surface_atomic import engine, settle, snapshot
from test_place_surface_display import action, direct_javascript_metric

from fastsim_plugin_mission.evaluation import atomic_video
from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.place_surface import PlaceSurfaceReader
from fastsim_plugin_mission.evaluation.place_surface_source import PlaceSurfaceSnapshotSource
from fastsim_plugin_mission.evaluation.placement_policy import POSITION_ONLY_POLICY, requires_surface


def position_engine(*, grasp=False):
    original = engine(binding=False, grasp=grasp)
    raw = original.spec["atoms"]
    for atom in raw:
        if atom["kind"] == "place":
            atom["placement_policy"] = POSITION_ONLY_POLICY
            atom.pop("support_surface", None)
    spec = compile_spec(dict(evaluation=dict(atomic_tasks=raw)), sample_id="arbitrary-task", duration_s=.3)
    catalog = SimpleNamespace(links=[SimpleNamespace(entity_id="robot", authored_name="tcp", link_id="tcp-id")],
                              articulations=())
    return AtomicEvaluator(spec, catalog)


@pytest.mark.parametrize("distance,score,success", [
    (0., 100, True), (.05, 100, True), (.050001, 80, True), (.08, 80, True),
    (.080001, 60, True), (.10, 60, True), (.100001, 0, False),
])
def test_explicit_position_policy_scores_without_surface_release_rotation_or_hold(distance, score, success):
    evaluator = position_engine()
    result = settle(evaluator, distance=distance, proof=False)
    current = result["actions"]["put"]
    assert (current["score"], current["success"], current["validity"]) == (score, success, "valid")
    assert result["total_score"] == score and result["success"] is success
    assert set(current["metrics"]) == {"position", "place_region"}
    assert current["place_goal_criteria"] == "position_only"
    assert set(current["rule"]) == {"position_only", "position_tolerance_m"}
    assert "surface_proximity" not in evaluator.states["put"]


def test_default_and_legacy_policies_do_not_silently_lose_surface_gate():
    for policy in (None, "root_distance_only/2", "pose_and_release/1", "position_only/1"):
        assert requires_surface(dict(kind="place", placement_policy=policy))
    result = settle(engine(), proof=False)
    assert result["actions"]["put"]["status"] == "unknown"
    assert result["total_score"] is None


def test_position_policy_does_not_use_surface_as_alternative_grasp_proof():
    evaluator = position_engine(grasp=True)
    evaluator.update(snapshot(proof=True))
    assert evaluator.states["put"]["completion"]["score"] == 100
    assert evaluator.states["pick"]["completion"] is None
    assert not any(e["event"] == "atomic.grasp_confirmed_by_placement" for e in evaluator.events)


def test_position_policy_rejects_orientation_gate_instead_of_silently_reinterpreting_it():
    raw = position_engine().spec["atoms"]
    raw[0]["position_only"] = False
    with pytest.raises(ValueError, match=r"orientation|position_only|position-only|Root-distance"):
        compile_spec(dict(evaluation=dict(atomic_tasks=raw)), sample_id="contradictory-rule", duration_s=.3)


def test_missing_object_pose_stays_unknown_instead_of_zero_or_success():
    evaluator = position_engine()
    for t in (0, .1, .2, .3):
        point = snapshot(t, proof=False)
        evaluator.update(replace(point, poses=tuple(p for p in point.poses if p.entity_id != "item")))
    action = evaluator.report(dict(status="simulation_budget_exhausted", sim_duration_s=.3))["actions"]["put"]
    assert (action["status"], action["score"], action["success"]) == ("unknown", None, None)


def test_controller_failure_preserves_earned_position_score_and_completion_time():
    evaluator = position_engine()
    evaluator.update(snapshot(0, distance=.07, proof=False))
    evaluator.update(snapshot(.1, distance=1, proof=False))
    result = evaluator.report(dict(status="failed", sim_duration_s=.1,
                                  controller_failure=dict(kind="ik_rejection")))
    action = result["actions"]["put"]
    assert action["score"] == 80 and action["success"] is True
    assert action["completed_at_sim_time_s"] == 0 and action["completion_locked"]
    assert result["total_score"] == 80 and result["success"] is True
    assert result["completed_before_controller_failure"] is True


@pytest.mark.asyncio
async def test_all_position_only_wrapper_and_reader_never_access_public_geometry_services():
    class Forbidden:
        def __getattr__(self, name):
            pytest.fail("Position-only evaluation accessed geometry service: " + name)

    point = snapshot(proof=False)

    class Base:
        async def snapshot(self):
            return point

    atoms = position_engine().spec["atoms"]
    wrapper = PlaceSurfaceSnapshotSource(Base(), Forbidden(), Forbidden(), Forbidden(), atoms,
                                        run_id=point.evidence.run_id, plan_digest="b"*64)
    await wrapper.prepare()
    assert await wrapper.snapshot() is point
    assert wrapper.atoms == ()
    reader = PlaceSurfaceReader(Forbidden(), atoms)
    await reader.prepare()
    assert reader.catalog is None and reader.atoms == ()
    assert reader.read(None, None, None) == ()


def position_action():
    item = action()
    item.update(placement_policy=POSITION_ONLY_POLICY, place_goal_criteria="position_only")
    item["metrics"] = dict(position=dict(value=.071))
    item["rule"] = dict(position_only=True, position_tolerance_m=.1)
    return item


def test_shipped_position_formatter_has_only_distance_and_tiers():
    text = direct_javascript_metric(position_action())
    assert "7.10 cm / 10.00 cm" in text and "≤8cm 80分" in text
    assert not any(word in text for word in ("表面", "间隙", "松爪", "稳定", "角度", "姿态", "undefined"))


@pytest.mark.skipif(not shutil.which("ffmpeg") or not shutil.which("ffprobe"), reason="video encoder unavailable")
def test_position_video_export_omits_unused_surface_metrics(tmp_path, monkeypatch):
    run, scoring = tmp_path/"run", tmp_path/"scoring"
    run.mkdir()
    scoring.mkdir()
    final = dict(actions={"put": position_action()}, total_score=80, success=True,
                 scoring_contract="Explicit position_only/2 source-root distance tiers")
    (run/"run-result.json").write_text(json.dumps(dict(sample_id="arbitrary-task", sim_duration_s=4/60)))
    (scoring/"scoring-final.json").write_text(json.dumps(final))
    (scoring/"scoring-timeline.jsonl").write_text(json.dumps(dict(final, sim_time_s=0))+"\n")
    captures = []
    for tick in (0, 2, 4):
        path = run/f"head-{tick}.png"
        Image.new("RGB", (64, 48), "#336699").save(path)
        captures.append(dict(camera="head", tick=tick, path=str(path)))
    (run/"rgb-timestamps.jsonl").write_text("".join(json.dumps(row)+"\n" for row in captures))
    captions = []
    factory = atomic_video.ImageDraw.Draw

    class CaptureDraw:
        def __init__(self, *args, **kwargs):
            self.draw = factory(*args, **kwargs)

        def text(self, xy, text, **kwargs):
            captions.append(text)
            return self.draw.text(xy, text, **kwargs)

    monkeypatch.setattr(atomic_video.ImageDraw, "Draw", CaptureDraw)
    audit = atomic_video.export(run, scoring, tmp_path/"position-only.mp4", cameras=["head"])
    assert audit["frames"] == 2 and audit["decoded_without_errors"]
    assert "物体根位置3D误差 7.10 cm / 10 cm；仅位置判定" in captions
    assert not any("表面" in text or "间隙" in text for text in captions)


def test_frozen_legacy_terminal_policy_keeps_controller_failure_unsuccessful():
    evaluator = position_engine()
    evaluator.spec.pop("terminal_policy", None)
    evaluator.update(snapshot(0, distance=.07, proof=False))
    result = evaluator.report(dict(status="failed", sim_duration_s=.1, controller_failure=dict(kind="ik_rejection")))
    assert result["total_score"] == 80 and result["success"] is False
