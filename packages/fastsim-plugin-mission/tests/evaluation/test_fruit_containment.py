"""Current-state containment, whole projection, physical support and named routing."""

import math
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.batch_statistics import aggregate
from fastsim_plugin_mission.evaluation.completion_policy import FRUIT_CURRENT_SUCCESS
from fastsim_plugin_mission.evaluation.fruit import _projection_clearance, source_identity
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, PoseFact


def source(name="fruit-layout000"):
    return dict(schema="fastsim/2", name=name, scenario=dict(scene=dict(objects={
        **{name: dict(use="object://test/fruit-"+name) for name in ("apple", "pear", "banana", "lemon")},
        "plate": dict(use="object://test/fruit-plate"),
    }), behavior=dict(task=dict(name="production", entry="aux",
                                aux=dict(kind="action", action=dict(type="custom", motions=[]))))))


def geometry():
    vertices = [[x, y, z] for x in (-.02, .02) for y in (-.02, .02) for z in (0, .04)]
    faces = [[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
             [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]]
    return dict(plate=dict(
        entity_id="objects.plate", inner_polygon_xy_m=[[-.2, -.2], [.2, -.2], [.2, .2], [-.2, .2]],
        support_grid=dict(origin_xy_m=[-.25, -.25], spacing_xy_m=[.05, .05],
                          values_z_m=[[.02]*11 for _ in range(11)]),
    ), fruits={"objects."+name: dict(collision_vertices_m=vertices,
                                   support_parts=[dict(vertices_m=vertices, triangles=faces)])
               for name in ("apple", "pear", "banana", "lemon")})


def specification(duration=1):
    return compile_spec(source(), sample_id="fruit-sample", duration_s=duration, geometry_inputs=geometry())


def snapshot(t, *, positions=None, plate_xyz=(0, 0, 0), yaw=0):
    positions = positions or dict(apple=(0, .08, .02), banana=(0, -.08, .02),
                                  lemon=(.08, 0, .02), pear=(-.08, 0, .02))
    q = (0, 0, math.sin(yaw/2), math.cos(yaw/2))
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    poses = [PoseFact("objects.plate", None, "world", plate_xyz, q, (0, 0, 0))]
    for name, xyz in positions.items():
        world = rotation @ xyz + plate_xyz
        poses.append(PoseFact("objects."+name, None, "world", tuple(world), q, (0, 0, 0)))
    stamp = EvidenceStamp("fruit-run", 1, round(t*60), t, round(t*60)+1, 1, 1, "a"*64, 1, 0)
    return EvaluationSnapshot(stamp, tuple("objects."+name for name in ("plate", "apple", "pear", "banana", "lemon")),
                              (), tuple(poses), (), ())


def feed(evaluator, **kwargs):
    for t in (0, .25, .5, .75, 1):
        point = evaluator.update(snapshot(t, **kwargs))
    return point


def engine(duration=1):
    return AtomicEvaluator(specification(duration), SimpleNamespace(links=(), articulations=()))


def test_name_routing_geometry_required_and_four_25_point_atoms():
    assert source_identity(source("unclassified"), "s3://bucket/fruit/layout.yaml")["field"] == "source_uri"
    assert source_identity(source("fruits"), "s3://bucket/fruits/layout.yaml") is None
    for name, uri in (("fruit-layout", "s3://bucket/move_box/layout.yaml"),
                      ("cosmetics-layout", "s3://bucket/fruit/layout.yaml")):
        with pytest.raises(ValueError, match="different tasks"):
            source_identity(source(name), uri)
    with pytest.raises(ValueError, match="collision geometry"):
        compile_spec(source(), sample_id="fruit", duration_s=1)
    spec = specification()
    assert spec["parser"] == "fruit_plate_containment/2"
    assert [a["kind"] for a in spec["atoms"]] == ["containment"]*4
    assert [a["max_score"] for a in spec["atoms"]] == [25]*4
    assert spec["aggregation"]["success"] == FRUIT_CURRENT_SUCCESS
    assert spec["source_action_audit"]["task_kind_counts"] == {"containment": 4}


def test_four_current_fruits_succeed_100_in_live_translated_rotated_plate_frame():
    evaluator = engine(300)
    feed(evaluator, plate_xyz=(3, -2, .9), yaw=math.pi/2)
    report = evaluator.report(dict(status="mission.completed", sim_duration_s=1))
    assert report["validity"] == "valid" and report["success"] is True
    assert report["total_score"] == 100 and report["coverage"] == dict(scored=4, eligible=4)
    assert all(a["score"] == 25 and a["completion_locked"] is False for a in report["actions"].values())
    summary = aggregate([dict(sample_id="fruit-sample")], {"fruit-sample": specification(300)}, [report])
    assert summary["success_rate"] == 1 and all(a["max_score"] == 25 for a in summary["atomic_tasks"].values())


@pytest.mark.parametrize("apple", [(.19, 0, .02), (0, 0, .10), (0, 0, -.01)])
def test_plate_edge_overhang_hover_and_underfloor_do_not_pass(apple):
    evaluator = engine()
    positions = dict(apple=apple, banana=(0, -.08, .02), lemon=(.08, 0, .02), pear=(-.08, 0, .02))
    feed(evaluator, positions=positions)
    report = evaluator.report(dict(status="simulation_budget_exhausted", sim_duration_s=1))
    assert report["validity"] == "valid" and report["success"] is False and report["total_score"] == 75
    assert report["actions"]["fruit.apple.in_plate"]["success"] is False


def test_projection_edges_cannot_bridge_real_concave_rim_even_with_vertices_inside():
    ring = np.array([[-.2, -.2], [.2, -.2], [.2, .2], [.06, .2], [.06, .08],
                     [-.06, .08], [-.06, .2], [-.2, .2]])
    footprint = np.array([[-.1, .07], [.1, .07], [.1, .11], [-.1, .11]])
    assert _projection_clearance(footprint, ring) < 0


def test_fruit_leaving_plate_revokes_earned_25_and_controller_failure_uses_current_state():
    evaluator = engine(300)
    feed(evaluator)
    positions = dict(apple=(.4, 0, .02), banana=(0, -.08, .02), lemon=(.08, 0, .02), pear=(-.08, 0, .02))
    point = evaluator.update(snapshot(1.25, positions=positions))
    assert point["provisional_score"] == 75 and point["task_completion_satisfied"] is False
    report = evaluator.report(dict(status="failed", sim_duration_s=1.25,
                                  controller_failure={"kind": "ik_rejection"}))
    assert report["total_score"] == 75 and report["success"] is False
    assert report["actions"]["fruit.apple.in_plate"]["score"] == 0
    assert all(a["score"] == 25 for key, a in report["actions"].items() if "apple" not in key)


def test_missing_plate_pose_is_unknown_not_zero_and_short_stay_does_not_count():
    evaluator = engine()
    point = snapshot(0)
    evaluator.update(replace(point, poses=point.poses[1:]))
    for t in (.25, .5, .75, 1):
        evaluator.update(snapshot(t))
    report = evaluator.report(dict(status="simulation_budget_exhausted", sim_duration_s=1))
    assert report["validity"] == "invalid" and report["total_score"] is None and report["success"] is None
    report = evaluator.report(dict(status="failed", sim_duration_s=1, controller_failure={"kind": "ik_rejection"}))
    assert report["validity"] == "invalid" and report["success"] is None
    evaluator = engine(1)
    positions = dict(apple=(.4, 0, .02), banana=(.4, .08, .02), lemon=(.4, -.08, .02), pear=(.4, .16, .02))
    evaluator.update(snapshot(0, positions=positions))
    for t in (.25, .5, .75):
        assert evaluator.update(snapshot(t))["provisional_score"] == 0
    assert evaluator.update(snapshot(1))["provisional_score"] == 100


def test_human_report_explains_current_fruit_rule_without_flip_or_permanent_latch(tmp_path, monkeypatch):
    from fastsim_plugin_mission.evaluation import report as writer

    evaluator = engine(300)
    feed(evaluator)
    row = evaluator.report(dict(status="mission.completed", sim_duration_s=1))
    row["episode_id"] = 1
    specs = {"fruit-sample": specification(300)}
    summary = aggregate([dict(sample_id="fruit-sample")], specs, [row])
    monkeypatch.setattr(writer, "export_image", lambda *args: None)
    writer.export_report(tmp_path, summary, dict(specs=specs))
    text = (tmp_path / "report.md").read_text()
    assert "水果专用规则" in text and "掉出立即撤分" in text and "-5至+10毫米" in text
    assert "翻箱专用规则" not in text and "已完成原子任务锁存得分" not in text
