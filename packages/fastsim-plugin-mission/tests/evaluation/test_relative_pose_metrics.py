import math
from dataclasses import replace

import pytest
from tests.evaluation.test_metrics import snapshot

from fastsim_plugin_mission.evaluation import EvaluationConfigurationError, EvaluationProgram, PoseFact, evaluate_all


def program(parent="robot", **parent_fields):
    metrics = {
        "position": {"kind": "position_error", "target": [.3, .4, 0.], "tolerance": .0015},
        "orientation": {"kind": "orientation_error", "target": [0., 0., 0., 1.], "tolerance": .02},
    }
    for metric in metrics.values():
        metric.update(entity_id="cup", parent_entity_id=parent, **parent_fields)
    return EvaluationProgram.from_document({"schema": "mission-evaluation/2", "metrics": metrics})


def transformed_snapshot(sign=1):
    # Parent translated and rotated 90 degrees around world Z. Desired child
    # coordinates [.3,.4,0] therefore rotate to [-.4,.3,0] in world.
    q = tuple(sign * x for x in (0., 0., math.sqrt(.5), math.sqrt(.5)))
    poses = (PoseFact("cup", None, "world", (9.6, -1.7, 1.), q, (0., 0., 0.)),
             PoseFact("robot", None, "world", (10., -2., 1.), q, (0., 0., 0.)))
    return replace(snapshot(), poses=poses)


@pytest.mark.parametrize("sign", [-1, 1])
def test_relative_metrics_are_invariant_to_parent_world_pose_and_quaternion_sign(sign):
    p = program()
    results = evaluate_all(p, transformed_snapshot(sign))
    assert all(result.passed is True and result.value == pytest.approx(0., abs=1e-7) for result in results)
    assert all(result.evidence == transformed_snapshot().evidence for result in results)
    assert EvaluationProgram.from_document(p.to_document()) == p


def test_slipped_plug_fails_original_admission_without_changing_parent():
    s = transformed_snapshot()
    s = replace(s, poses=(replace(s.poses[0], xyz_m=(9.6, -1.697, 1.)), s.poses[1]))
    position, orientation = evaluate_all(program(), s)
    assert position.value == pytest.approx(.003)
    assert position.passed is False and orientation.passed is True


def test_parent_missing_or_invalid_never_becomes_a_pass():
    for state, parent in [(snapshot(), "missing"),
                          (replace(snapshot(), poses=()), "robot"),
                          (replace(snapshot(), poses=(snapshot().poses[0],
                              replace(snapshot().poses[1], quat_xyzw=(0., 0., 0., 2.)))), "robot")]:
        result, _ = evaluate_all(program(parent), state)
        assert result.passed is None and result.validity in {"unavailable", "invalid"}


def test_parent_link_must_belong_to_parent_entity():
    result, _ = evaluate_all(program(parent_link_id="missing"), snapshot())
    assert result.validity == "unavailable" and result.error.code == "LINK_UNAVAILABLE"


def test_parent_link_relative_metric_uses_link_pose_and_antipodal_quaternion():
    p = program(parent_link_id="hand").to_document()
    p["metrics"]["position"]["target"] = [.7, -.4, 0.]
    p["metrics"]["orientation"]["target"] = [0., 0., 1., 0.]
    assert all(r.passed for r in evaluate_all(EvaluationProgram.from_document(p), snapshot()))


@pytest.mark.parametrize("updates", [
    {"parent_entity_id": "cup"}, {"parent_entity_id": True},
    {"parent_entity_id": ""}, {"parent_entity_id": None, "parent_link_id": "hand"},
])
def test_invalid_parent_declaration_rejected(updates):
    document = program().to_document()
    metric = document["metrics"]["position"]
    metric.update(updates)
    if updates.get("parent_entity_id", "provided") is None:
        del metric["parent_entity_id"]
    with pytest.raises(EvaluationConfigurationError):
        EvaluationProgram.from_document(document)
