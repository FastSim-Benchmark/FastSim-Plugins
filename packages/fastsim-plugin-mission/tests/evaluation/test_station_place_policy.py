"""Independent physical-state boundary checks for the requested place policy."""
from types import SimpleNamespace

import pytest
from place_surface_fixtures import surface_fact

from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, JointFact, PoseFact


def observation(time_s, distance, open_position=0.0):
    tick = round(time_s * 60)
    stamp = EvidenceStamp("physical-place-run", 1, tick, time_s, tick + 1, 1, 1, "a" * 64, 1, 0)
    return EvaluationSnapshot(
        stamp, ("objects.item", "robots.arm", "objects.support"), (),
        (PoseFact("objects.item", None, "world", (distance, 0, 0), (0, 0, 0, 1), (0, 0, 0)),),
        (JointFact("robots.arm", "grip", open_position, "m"),), (),
        surface_evidence=(surface_fact(stamp, "place", "objects.item", "objects.support"),),
    )


@pytest.mark.parametrize("distance,score,success", [
    (0.0, 100, True), (0.05, 100, True), (0.050001, 80, True),
    (0.08, 80, True), (0.080001, 60, True), (0.10, 60, True),
    (0.100001, 0, False),
])
def test_actual_placement_distance_tiers_and_success(distance, score, success):
    source = {"evaluation": {"atomic_tasks": [{
        "id": "place", "kind": "place", "object_entity_id": "objects.item",
        "robot_entity_id": "robots.arm", "gripper_owner_link": "tcp",
        "goal_xyz_m": [0, 0, 0], "goal_quat_xyzw": [0, 0, 0, 1],
        "release_joint": "finger", "release_position_m": 0,
        "support_surface": dict(support_entity_id="objects.support", binding_source="explicit_evaluation_binding"),
    }]}}
    spec = compile_spec(source, sample_id="distance-boundary", duration_s=0.3)
    catalog = SimpleNamespace(links=(), articulations=[SimpleNamespace(
        entity_id="robots.arm", joints=[SimpleNamespace(authored_name="finger", joint_id="grip", position_unit="m")],
    )])
    engine = AtomicEvaluator(spec, catalog)
    engine.update(observation(0, distance, 0.02))
    for time_s in (0.1, 0.2, 0.3):
        engine.update(observation(time_s, distance))
    result = engine.report({"status": "simulation_budget_exhausted", "sim_duration_s": 0.3})
    assert result["validity"] == "valid"
    assert result["actions"]["place"]["score"] == score
    assert result["actions"]["place"]["success"] is success
    assert result["total_score"] == score
    assert result["success"] is success
