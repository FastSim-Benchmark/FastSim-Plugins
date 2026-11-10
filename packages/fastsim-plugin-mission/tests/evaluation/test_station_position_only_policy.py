"""Physical evidence regressions for position-only placement and retained safety gates."""

from copy import deepcopy
from dataclasses import replace
import math
from types import SimpleNamespace

import pytest
from place_surface_fixtures import surface_fact

from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, JointFact, PoseFact


def _quaternion(degrees):
    return (0.0, 0.0, math.sin(math.radians(degrees)/2), math.cos(math.radians(degrees)/2))


def _place_source(**overrides):
    atom = dict(id="place", kind="place", object_entity_id="objects.item", robot_entity_id="robots.arm",
                gripper_owner_link="tcp", goal_xyz_m=[0, 0, 0], goal_quat_xyzw=[0, 0, 0, 1],
                release_joint="finger", release_position_m=0,
                support_surface=dict(support_entity_id="objects.support", binding_source="explicit_evaluation_binding"))
    atom.update(overrides)
    return dict(evaluation=dict(atomic_tasks=[atom]))


def _catalog():
    return SimpleNamespace(links=(), articulations=[SimpleNamespace(
        entity_id="robots.arm", joints=[SimpleNamespace(authored_name="finger", joint_id="grip", position_unit="m")])])


def _place_snapshot(time_s, distance, *, degrees=0, opening=0):
    tick = round(time_s*60)
    stamp = EvidenceStamp("position-only-place-run", 1, tick, time_s, tick+1, 1, 1, "a"*64, 1, 0)
    return EvaluationSnapshot(stamp, ("objects.item", "robots.arm", "objects.support"), (),
        (PoseFact("objects.item", None, "world", (distance, 0, 0), _quaternion(degrees), (0, 0, 0)),),
        (JointFact("robots.arm", "grip", opening, "m"),), (),
        surface_evidence=(surface_fact(stamp, "place", "objects.item", "objects.support"),))


def _place_engine(**overrides):
    spec = compile_spec(_place_source(**overrides), sample_id="position-policy", duration_s=.3)
    return spec, AtomicEvaluator(spec, _catalog())


def _released_report(engine, distance, degrees):
    engine.update(_place_snapshot(0, distance, degrees=degrees, opening=-.02))
    for t in (.1, .2, .3):
        engine.update(_place_snapshot(t, distance, degrees=degrees))
    return engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=.3))


@pytest.mark.parametrize("degrees", [0, 90, 180])
@pytest.mark.parametrize("distance,score,passed", [
    (.05, 100, True), (.050001, 80, True), (.08, 80, True),
    (.080001, 60, True), (.10, 60, True), (.100001, 0, False),
])
def test_new_placements_score_only_distance_with_valid_arbitrary_orientation(distance, score, passed, degrees):
    spec, engine = _place_engine()
    assert spec["atoms"][0]["position_only"] is True
    report = _released_report(engine, distance, degrees)
    action = report["actions"]["place"]
    assert report["validity"] == "valid"
    assert action["score"] == report["total_score"] == score
    assert action["success"] is report["success"] is passed
    assert "orientation" not in engine.states["place"]["program"].metrics


@pytest.mark.parametrize("legacy_spec", [False, True])
def test_new_evaluations_apply_surface_and_distance_without_legacy_orientation_gate(legacy_spec):
    spec, _engine = _place_engine(position_only=False)
    if legacy_spec:
        spec = deepcopy(spec)
        del spec["atoms"][0]["position_only"]
    engine = AtomicEvaluator(spec, _catalog())
    report = _released_report(engine, .01, 180)
    assert report["validity"] == "valid"
    assert report["total_score"] == 100 and report["success"] is True
    assert "orientation" not in engine.states["place"]["program"].metrics


def test_position_only_goal_candidates_choose_nearest_position_even_when_far_goal_has_matching_angle():
    _spec, engine = _place_engine(goal_candidates=[
        dict(xyz_m=[0, 0, 0], quat_xyzw=list(_quaternion(180))),
        dict(xyz_m=[.5, 0, 0], quat_xyzw=list(_quaternion(0))),
    ])
    report = _released_report(engine, .02, 0)
    assert report["validity"] == "valid" and report["success"] is True
    assert report["total_score"] == 100
    assert report["actions"]["place"]["metrics"]["position"]["value"] == pytest.approx(.02)


def test_position_only_keeps_goal_reference_rotation_for_converting_the_target_position():
    _spec, engine = _place_engine(goal_xyz_m=[.05, 0, 0], goal_reference_entity_id="objects.anchor")
    for t in (0, .1, .2, .3):
        point = _place_snapshot(t, 0, degrees=180, opening=-.02 if t == 0 else 0)
        # Local target (.05,0,0) becomes (1,2.05,3) under a translated 90deg frame.
        point = replace(point, entities=point.entities+("objects.anchor",), poses=(
            replace(point.poses[0], xyz_m=(1.02, 2.05, 3)),
            PoseFact("objects.anchor", None, "world", (1, 2, 3), _quaternion(90), (0, 0, 0)),
        ))
        engine.update(point)
    report = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=.3))
    assert report["validity"] == "valid" and report["success"] is True
    assert report["total_score"] == 100
    assert report["actions"]["place"]["metrics"]["position"]["value"] == pytest.approx(.02)


def test_being_inside_position_tolerance_while_still_gripping_is_a_new_policy_placement():
    _spec, engine = _place_engine()
    for t in (0, .1, .2, .3):
        engine.update(_place_snapshot(t, .01, degrees=180, opening=-.02))
    report = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=.3))
    assert report["validity"] == "valid"
    assert report["total_score"] == 100 and report["success"] is True


def test_new_evaluation_uses_surface_gate_without_legacy_release_hold_requirement():
    _spec, engine = _place_engine(placement_policy="position_only/1")
    engine.update(_place_snapshot(0, .01, degrees=180, opening=-.02))
    engine.update(_place_snapshot(.1, .01, degrees=180, opening=0))
    for t in (.15, .2, .3):
        engine.update(_place_snapshot(t, .01, degrees=180, opening=-.02))
    report = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=.3))
    assert report["validity"] == "valid"
    assert report["total_score"] == 100 and report["success"] is True


def _grasp_snapshot(time_s, drift_m=0, degrees=0):
    tick = round(time_s*60)
    moved = .01 if time_s else 0
    stamp = EvidenceStamp("unchanged-grasp-rule", 1, tick, time_s, tick+1, 1, 1, "b"*64, 1, 0)
    poses = (PoseFact("objects.item", None, "world", (moved+drift_m, 0, .04 if time_s else 0), _quaternion(degrees), (0, 0, 0)),
             PoseFact("robots.arm", "tcp-link", "world", (moved, 0, .14 if time_s else .1), (0, 0, 0, 1), (0, 0, 0)))
    return EvaluationSnapshot(stamp, ("objects.item", "robots.arm"), (("tcp-link", "robots.arm"),), poses, (), ())


@pytest.mark.parametrize("drift_m,degrees,passed", [(.04999, 29.99, True), (.05001, 0, False), (0, 30.01, False)])
def test_new_grasp_policy_requires_fifty_mm_thirty_degree_full_stability(drift_m, degrees, passed):
    source = dict(evaluation=dict(atomic_tasks=[dict(id="grasp", kind="grasp", object_entity_id="objects.item",
        robot_entity_id="robots.arm", gripper_owner_link="tcp")]))
    spec = compile_spec(source, sample_id="grasp-policy", duration_s=2)
    atom = spec["atoms"][0]
    assert atom["grasp_rule"]["position_tolerance_m"] == .050
    assert atom["grasp_rule"]["rotation_tolerance_rad"] == pytest.approx(math.radians(30))
    assert atom["grasp_rule"]["stability_duration_s"] == .75
    catalog = SimpleNamespace(links=[SimpleNamespace(entity_id="robots.arm", authored_name="tcp", link_id="tcp-link")], articulations=())
    engine = AtomicEvaluator(spec, catalog)
    for t in (0, .25, .5, .75, 1, 1.25):
        engine.update(_grasp_snapshot(t))
    for t in (1.5, 1.75):
        engine.update(_grasp_snapshot(t, drift_m, degrees))
    assert engine.report()["actions"]["grasp"]["status"] != "completed"
    engine.update(_grasp_snapshot(2, drift_m, degrees))
    report = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=2))
    assert report["validity"] == "valid" and report["success"] is passed
    assert report["total_score"] == (100 if passed else 0)


def test_explicit_grasp_overrides_preserve_custom_tolerances():
    source = dict(evaluation=dict(atomic_tasks=[dict(id="grasp", kind="grasp", object_entity_id="objects.item",
        robot_entity_id="robots.arm", gripper_owner_link="tcp")]))
    custom_rule = dict(position_tolerance_m=.003, rotation_tolerance_rad=math.radians(1))
    spec = compile_spec(source, sample_id="custom-grasp-policy", duration_s=2, grasp_overrides=custom_rule)
    rule = spec["atoms"][0]["grasp_rule"]
    assert rule["position_tolerance_m"] == .003
    assert rule["rotation_tolerance_rad"] == pytest.approx(math.radians(1))
    assert rule["stability_duration_s"] == .75
