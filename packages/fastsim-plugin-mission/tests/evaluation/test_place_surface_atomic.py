"""The geometric support gate precedes all placement scores and earned latches."""

import json
from dataclasses import FrozenInstanceError, replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, PoseFact
from fastsim_plugin_mission.evaluation.place_surface import PlaceSurfaceEvidence, SurfaceStamp
from fastsim_plugin_mission.evaluation.snapshot_log import decode_snapshot, encode_snapshot


def engine(*, binding=True, pose_policy=False, grasp=False, grasp_policy=None):
    place = dict(id="put", kind="place", object_entity_id="item", robot_entity_id="robot",
                 gripper_owner_link="tcp", goal_xyz_m=[0, 0, 0], goal_quat_xyzw=[0, 0, 0, 1])
    if binding:
        place["support_surface"] = dict(support_entity_id="support", threshold_m=.005,
                                        binding_source="explicit_evaluation_binding")
    if pose_policy:
        place.update(position_only=False, release_joint="unused", release_position_m=0)
    atoms = [place]
    if grasp:
        atoms.insert(0, dict(id="pick", kind="grasp", object_entity_id="item", robot_entity_id="robot",
                             gripper_owner_link="tcp"))
    if grasp and grasp_policy:
        atoms[0]["grasp_policy"] = grasp_policy
    spec = compile_spec(dict(evaluation=dict(atomic_tasks=atoms)), sample_id="surface-gate", duration_s=.3)
    catalog = SimpleNamespace(links=[SimpleNamespace(entity_id="robot", authored_name="tcp", link_id="tcp-id")],
                              articulations=())
    return AtomicEvaluator(spec, catalog)


def snapshot(t=0, *, distance=.01, gap=.003, proof=True, available=True, penetration=0, change=None):
    tick = round(t*60)
    stamp = EvidenceStamp("surface-run", 1, tick, t, tick+1, 1, 1, "a"*64, 1, 0)
    surface_stamp = SurfaceStamp(stamp.run_id, "b"*64, stamp.generation, stamp.sim_tick, t, stamp.sequence,
                                 1, 1, 1, 1, 1, "c"*64)
    surface = PlaceSurfaceEvidence(
        "put", "item", "support", surface_id="d"*64, threshold_m=.005,
        gap_m=gap if available else None,
        passed=(gap <= .005 and penetration <= .005) if available else None,
        validity="valid" if available else "unavailable",
        reason=None if available else "collision_surface_unavailable",
        object_point_m=(0., 0., gap), support_point_m=(0., 0., 0.),
        geometry_id_sha256=(("body-shape", "e"*64), ("support-shape", "f"*64)),
        binding_source="explicit_evaluation_binding", stamp=surface_stamp,
        penetration_m=penetration,
    )
    if change:
        surface = replace(surface, **change)
    return EvaluationSnapshot(stamp, ("item", "support", "robot"), (("tcp-id", "robot"), ("sidewall", "support")),
        (PoseFact("item", None, "world", (distance, 0, 0), (0, 0, 1, 0), (0, 0, 0)),
         PoseFact("robot", "tcp-id", "world", (0, 0, .1), (0, 0, 0, 1), (0, 0, 0))),
        (), (), surface_evidence=(surface,) if proof else ())


def settle(evaluator, **kwargs):
    for t in (0, .1, .2, .3):
        evaluator.update(snapshot(t, **kwargs))
    return evaluator.report(dict(status="simulation_budget_exhausted", sim_duration_s=.3))


def test_current_scenequery_without_surface_proof_is_unknown_even_exactly_on_goal():
    evaluator = engine()
    result = settle(evaluator, distance=0, proof=False)
    action = result["actions"]["put"]
    assert (action["status"], action["validity"], action["score"], action["success"]) == (
        "unknown", "unavailable", None, None,
    )
    assert action["metrics"]["position"]["value"] == 0
    assert action["metrics"]["surface_proximity"]["reason"] == "surface_evidence_missing"
    assert result["total_score"] is result["success"] is None
    assert evaluator.states["put"]["completion"] is None
    assert not evaluator.events


def test_no_explicit_support_binding_is_unknown_and_never_guesses_nearest_object():
    result = settle(engine(binding=False))
    action = result["actions"]["put"]
    assert action["metrics"]["surface_proximity"]["reason"] == "source_support_binding_unavailable"
    assert action["status"] == "unknown" and action["score"] is None


@pytest.mark.parametrize("distance,score,success", [
    (0., 100, True), (.05, 100, True), (.050001, 80, True), (.08, 80, True),
    (.080001, 60, True), (.10, 60, True), (.100001, 0, False),
])
def test_valid_same_stamp_five_mm_surface_gate_preserves_distance_tiers(distance, score, success):
    evaluator = engine()
    result = settle(evaluator, distance=distance, gap=.005)
    action = result["actions"]["put"]
    assert action["score"] == result["total_score"] == score
    assert action["success"] is result["success"] is success
    assert action["metrics"]["surface_proximity"]["source"] == "geometry_surface_proximity"
    assert action["metrics"]["surface_proximity"]["contact_force_measured"] is False


@pytest.mark.parametrize("gap,penetration", [(.005001, 0), (.05, 0), (0, .006)])
def test_valid_geometry_outside_surface_gate_is_pending_then_zero_at_normal_deadline(gap, penetration):
    evaluator = engine()
    live = evaluator.update(snapshot(gap=gap, penetration=penetration))["actions"]["put"]
    assert live["status"] == "pending" and live["validity"] == "valid"
    assert live["score"] is None and live["success"] is None
    assert evaluator.states["put"]["completion"] is None
    result = settle(evaluator, gap=gap, penetration=penetration)
    assert result["actions"]["put"]["score"] == 0 and result["success"] is False


@pytest.mark.parametrize("pose_policy", [False, True])
def test_every_place_ignores_orientation_release_joint_and_release_hold(pose_policy):
    evaluator = engine(pose_policy=pose_policy)
    assert set(evaluator.states["put"]["program"].metrics) == {"position", "place_region"}
    result = settle(evaluator)
    assert result["total_score"] == 100 and result["success"] is True


def test_temporary_geometry_unavailability_recovers_without_permanent_error():
    evaluator = engine()
    first = evaluator.update(snapshot(0, available=False))["actions"]["put"]
    assert first["status"] == "unknown" and first["validity"] == "unavailable"
    assert not evaluator.states["put"]["errors"]
    current = evaluator.update(snapshot(.1))["actions"]["put"]
    assert current["status"] == "completed" and current["score"] == 100
    assert evaluator.states["put"]["completion"] is not None


@pytest.mark.parametrize("field,value", [
    ("run_id", "foreign-run"), ("generation", 2), ("sim_tick", 1), ("sim_time_s", .0001),
    ("sequence", 2), ("world_revision", 2), ("catalog_revision", 2), ("attachment_revision", 2),
])
def test_surface_fact_must_match_every_shared_authority_cut_field(field, value):
    evaluator = engine()
    point = snapshot()
    changed = replace(point.surface_evidence[0], stamp=replace(point.surface_evidence[0].stamp, **{field: value}))
    point = replace(point, surface_evidence=(changed,))
    action = evaluator.update(point)["actions"]["put"]
    assert action["status"] == "unknown" and action["score"] is None
    assert action["metrics"]["surface_proximity"]["reason"] == "surface_evidence_stamp_mismatch"
    assert evaluator.states["put"]["completion"] is None


def test_geometry_catalog_sha_is_not_confused_with_scene_catalog_sha():
    point = snapshot()
    assert point.evidence.catalog_sha256 != point.surface_evidence[0].stamp.catalog_content_sha256
    assert engine().update(point)["actions"]["put"]["score"] == 100


@pytest.mark.parametrize("change", [
    dict(object_entity_id="robot"), dict(support_entity_id="robot"), dict(support_link_id="sidewall"),
    dict(binding_source="guessed_nearest"), dict(threshold_m=.01),
])
def test_surface_proof_cannot_change_bound_object_support_link_source_or_threshold(change):
    evaluator = engine()
    action = evaluator.update(snapshot(change=change))["actions"]["put"]
    assert action["status"] == "unknown" and action["score"] is None
    assert evaluator.states["put"]["completion"] is None


@pytest.mark.parametrize("proof,available,gap", [(False, True, .003), (True, False, .003), (True, True, .02)])
def test_close_position_without_surface_gate_cannot_confirm_independent_grasp(proof, available, gap):
    evaluator = engine(grasp=True)
    evaluator.update(snapshot(proof=proof, available=available, gap=gap))
    assert evaluator.states["pick"]["completion"] is None
    assert evaluator.states["put"]["completion"] is None
    assert not any(e["event"] in {"atomic.completed", "atomic.grasp_confirmed_by_placement"}
                   for e in evaluator.events)


def test_only_verified_surface_and_distance_can_confirm_source_bound_grasp():
    evaluator = engine(grasp=True, grasp_policy="relative_stability/2")
    evaluator.update(snapshot(proof=False))
    evaluator.update(snapshot(.1))
    assert evaluator.states["put"]["completion"] is not None
    assert evaluator.states["pick"]["completion"] is not None
    assert any(e["event"] == "atomic.grasp_confirmed_by_placement" for e in evaluator.events)


def test_earned_completion_keeps_its_original_surface_proof_when_current_geometry_is_missing():
    evaluator = engine()
    evaluator.update(snapshot())
    for t in (.1, .2, .3):
        evaluator.update(snapshot(t, distance=1, proof=False))
    action = evaluator.report(dict(status="simulation_budget_exhausted", sim_duration_s=.3))["actions"]["put"]
    assert action["completion_locked"] is True and action["score"] == 100
    assert action["metrics"]["surface_proximity"]["passed"] is True
    assert action["current_metrics"]["surface_proximity"]["validity"] == "unavailable"


def test_snapshot_surface_evidence_is_optional_lossless_and_immutable():
    point = snapshot()
    assert decode_snapshot(encode_snapshot(point)) == point
    with pytest.raises(FrozenInstanceError):
        point.surface_evidence[0].gap_m = 0
    absent = snapshot(proof=False)
    assert "surface_evidence" not in json.loads(encode_snapshot(absent))
    assert decode_snapshot(encode_snapshot(absent)) == absent
    unknown = snapshot(available=False)
    assert decode_snapshot(encode_snapshot(unknown)) == unknown


def test_snapshot_rejects_mutable_or_duplicate_surface_facts():
    point = snapshot()
    with pytest.raises(ValueError, match="immutable tuple"):
        replace(point, surface_evidence=list(point.surface_evidence))
    with pytest.raises(ValueError, match="duplicate"):
        replace(point, surface_evidence=point.surface_evidence*2)
    with pytest.raises(ValueError, match="exact immutable"):
        replace(point, surface_evidence=({},))


@pytest.mark.parametrize("missing", ["item", "support"])
def test_valid_surface_proof_cannot_outlive_its_snapshot_entity_closure(missing):
    point = snapshot()
    # Omit related pose/link facts too, so the surface proof is the only
    # remaining reference to the removed entity.
    with pytest.raises(ValueError, match="known snapshot entities"):
        replace(point, entities=tuple(e for e in point.entities if e != missing),
                poses=tuple(p for p in point.poses if p.entity_id != missing),
                link_owners=tuple(p for p in point.link_owners if p[1] != missing))


def test_valid_surface_proof_must_name_a_link_owned_by_the_bound_support():
    point = snapshot(change=dict(support_link_id="sidewall"))
    with pytest.raises(ValueError, match="mismatched support link"):
        replace(point, link_owners=(("tcp-id", "robot"), ("sidewall", "robot")))


def test_unavailable_surface_keeps_missing_support_identity_as_diagnostics():
    point = snapshot(available=False)
    value = replace(point, entities=("item", "robot"), link_owners=(("tcp-id", "robot"),))
    assert value.surface_evidence[0].support_entity_id == "support"
    assert decode_snapshot(encode_snapshot(value)) == value


def test_new_lift_policy_cannot_be_confirmed_by_surface_placement_alone():
    evaluator = engine(grasp=True)
    evaluator.update(snapshot(.1))
    assert evaluator.states["put"]["completion"] is not None
    assert evaluator.states["pick"]["completion"] is None
