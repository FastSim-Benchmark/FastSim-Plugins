from __future__ import annotations

import math
from dataclasses import replace

import pytest

from fastsim_plugin_mission.evaluation import (
    AttachmentFact,
    EvaluationConfigurationError,
    EvaluationProgram,
    EvaluationSnapshot,
    EvidenceStamp,
    JointFact,
    PoseFact,
    aggregate_report,
    evaluate_all,
    evaluate_metric,
)


def program_for(metric: dict[str, object], *, weight: bool = False, required: bool = False) -> EvaluationProgram:
    return EvaluationProgram.from_document(
        {
            "schema": "mission-evaluation/1",
            "metrics": {"check": metric},
            "aggregate": {
                "weights": {"check": 1} if weight else {},
                "require_pass": ["check"] if required else [],
                "missing": "error",
            },
        }
    )


def snapshot() -> EvaluationSnapshot:
    return EvaluationSnapshot(
        EvidenceStamp("run", 1, 10, 0.1, 10, 1, 1, "a" * 64, 1, 100),
        ("cup", "robot"),
        (("hand", "robot"),),
        (
            PoseFact("cup", None, "world", (0.3, 0.4, 0), (0, 0, 0, 1), (0.3, 0.4, 0)),
            PoseFact("robot", None, "world", (0, 0, 0), (0, 0, 0, 1), (0, 0, 0)),
            PoseFact("robot", "hand", "world", (1, 0, 0), (0, 0, 1, 0), (0, 0, 0)),
        ),
        (JointFact("robot", "joint", 0.2, "rad"),),
        (AttachmentFact("robot", "cup", "hand"),),
    )


def position(**changes: object) -> dict[str, object]:
    return {"kind": "position_error", "entity_id": "cup", "target": [0, 0, 0], **changes}


def test_metric_keeps_error_score_and_pass_separate_and_round_trips() -> None:
    program = program_for(
        position(tolerance=0.5, score={"kind": "linear", "full_at": 0, "zero_at": 2}), weight=True, required=True
    )
    result = evaluate_metric(program, "check", snapshot())
    assert result.value == 0.5
    assert result.unit == "m"
    assert result.direction == "lower"
    assert result.score == 0.75
    assert result.passed is True
    assert result.validity == "valid"
    assert result.evidence == snapshot().evidence
    assert EvaluationProgram.from_document(program.to_document()) == program
    report = aggregate_report(program, (result,))
    assert report.score == 0.75
    assert report.passed is True
    assert report.to_document()["metrics"] == {"check": result.to_document()}
    with pytest.raises(TypeError):
        program.metrics["other"] = program.metrics["check"]  # type: ignore[index]


@pytest.mark.parametrize(("target", "expected"), [([0, 0, 0, 1], math.pi), ([0, 0, -1, 0], 0.0)])
def test_orientation_uses_xyzw_and_treats_antipodal_quaternions_equally(target: list[float], expected: float) -> None:
    program = program_for({"kind": "orientation_error", "entity_id": "robot", "link_id": "hand", "target": target})
    result = evaluate_metric(program, "check", snapshot())
    assert result.value == pytest.approx(expected)
    assert result.unit == "rad"
    assert result.score is None
    assert result.passed is None


def test_joint_error_preserves_physical_coordinate_winding() -> None:
    program = program_for(
        {"kind": "joint_error", "entity_id": "robot", "joint_id": "joint", "target": 0.2 + 2 * math.pi, "unit": "rad"}
    )
    result = evaluate_metric(program, "check", snapshot())
    assert result.value == pytest.approx(2 * math.pi)


def test_linear_speed_uses_velocity_magnitude() -> None:
    program = program_for({"kind": "linear_speed", "entity_id": "cup", "tolerance": 0.49})
    result = evaluate_metric(program, "check", snapshot())
    assert result.value == 0.5
    assert result.unit == "m/s"
    assert result.passed is False


@pytest.mark.parametrize(
    ("present", "target", "passed"), [(True, True, True), (False, True, False), (False, False, True)]
)
def test_attachment_absence_is_valid_false_and_scoring_uses_explicit_target(
    present: bool, target: bool, passed: bool
) -> None:
    program = program_for(
        {
            "kind": "attachment",
            "entity_id": "cup",
            "parent_entity_id": "robot",
            "parent_link_id": "hand",
            "target": target,
            "score": {"kind": "pass_fail", "pass_score": 0.9, "fail_score": 0.1},
        },
        weight=True,
        required=True,
    )
    facts = snapshot() if present else replace(snapshot(), attachments=())
    result = evaluate_metric(program, "check", facts)
    assert result.value is present
    assert result.passed is passed
    assert result.score == (0.9 if passed else 0.1)
    assert result.validity == "valid"


@pytest.mark.parametrize(
    ("metric", "error"),
    [
        (position(entity_id="unknown"), "ENTITY_UNAVAILABLE"),
        (position(link_id="missing"), "LINK_UNAVAILABLE"),
        (position(link_id="hand"), "LINK_UNAVAILABLE"),
        (
            {"kind": "joint_error", "entity_id": "robot", "joint_id": "missing", "target": 0, "unit": "rad"},
            "JOINT_UNAVAILABLE",
        ),
        ({"kind": "joint_error", "entity_id": "robot", "joint_id": "joint", "target": 0, "unit": "m"}, "UNIT_MISMATCH"),
        (
            {"kind": "attachment", "entity_id": "unknown", "parent_entity_id": "robot", "target": False},
            "ENTITY_UNAVAILABLE",
        ),
        (
            {"kind": "attachment", "entity_id": "cup", "parent_entity_id": "unknown", "target": False},
            "ENTITY_UNAVAILABLE",
        ),
        (
            {"kind": "attachment", "entity_id": "cup", "parent_entity_id": "robot", "link_id": "hand", "target": True},
            "LINK_UNAVAILABLE",
        ),
    ],
)
def test_unknown_facts_are_unavailable_not_false_or_zero(metric: dict[str, object], error: str) -> None:
    result = evaluate_metric(program_for(metric), "check", snapshot())
    assert result.validity == "unavailable"
    assert result.error is not None and result.error.code == error
    assert result.value is None and result.score is None and result.passed is None


@pytest.mark.parametrize(
    ("changes", "error", "validity"),
    [
        ({"frame_id": "robot"}, "FRAME_UNSUPPORTED", "unavailable"),
        ({"frame_id": ""}, "FRAME_UNSUPPORTED", "unavailable"),
        ({"quat_xyzw": (0, 0, 0, 0)}, "QUATERNION_INVALID", "invalid"),
        ({"xyz_m": (math.nan, 0, 0)}, "FACT_INVALID", "invalid"),
        ({"linear_m_s": (0, math.inf, 0)}, "FACT_INVALID", "invalid"),
    ],
)
def test_untrusted_pose_facts_fail_closed(changes: dict[str, object], error: str, validity: str) -> None:
    facts = snapshot()
    facts = replace(facts, poses=(replace(facts.poses[0], **changes), *facts.poses[1:]))
    result = evaluate_metric(program_for(position()), "check", facts)
    assert result.validity == validity
    assert result.error is not None and result.error.code == error
    assert result.value is None and result.score is None and result.passed is None


def test_missing_dynamic_pose_is_not_inferred_from_catalog_membership() -> None:
    result = evaluate_metric(program_for(position()), "check", replace(snapshot(), poses=()))
    assert result.error is not None and result.error.code == "POSE_UNAVAILABLE"


@pytest.mark.parametrize(
    "metric",
    [
        position(extra=1),
        position(target=[0, 0]),
        position(target=[True, 0, 0]),
        position(tolerance=-1),
        position(tolerance=math.inf),
        position(score={"kind": "linear", "full_at": 1, "zero_at": 1}),
        position(score={"kind": "linear", "full_at": 2, "zero_at": 1}),
        {"kind": "orientation_error", "entity_id": "cup", "target": [0, 0, 0, 0]},
        {"kind": "contact_sensor", "entity_id": "cup"},
        {"kind": "attachment", "entity_id": "cup", "parent_entity_id": "cup", "target": True},
        {"kind": "attachment", "entity_id": "cup", "parent_entity_id": "robot", "target": 1},
        {
            "kind": "attachment",
            "entity_id": "cup",
            "parent_entity_id": "robot",
            "target": True,
            "score": {"kind": "linear", "full_at": 0, "zero_at": 1},
        },
    ],
)
def test_invalid_or_unsupported_metric_configuration_is_rejected(metric: dict[str, object]) -> None:
    with pytest.raises(EvaluationConfigurationError) as caught:
        program_for(metric)
    assert caught.value.path.startswith("$.metrics.check")


@pytest.mark.parametrize(
    "aggregation",
    [
        {"weights": {"check": 1}, "require_pass": [], "missing": "error"},
        {"weights": {}, "require_pass": ["check"], "missing": "error"},
        {"weights": {}, "require_pass": [], "missing": "skip"},
        {"weights": {}, "require_pass": ["unknown"], "missing": "error"},
    ],
)
def test_aggregation_needs_explicit_scores_pass_criteria_and_missing_policy(aggregation: dict[str, object]) -> None:
    with pytest.raises(EvaluationConfigurationError):
        EvaluationProgram.from_document(
            {"schema": "mission-evaluation/1", "metrics": {"check": position()}, "aggregate": aggregation}
        )


def test_report_uses_fixed_weights_and_rejects_missing_mixed_or_duplicate_results() -> None:
    metric = position(tolerance=1, score={"kind": "linear", "full_at": 0, "zero_at": 1})
    program = EvaluationProgram.from_document(
        {
            "schema": "mission-evaluation/1",
            "metrics": {"a": metric, "b": {**metric, "target": [0.3, 0.4, 0]}},
            "aggregate": {"weights": {"a": 3, "b": 1}, "require_pass": ["a", "b"], "missing": "error"},
        }
    )
    results = evaluate_all(program, snapshot())
    report = aggregate_report(program, results)
    assert report.score == 0.625
    assert report.passed is True
    assert report.validity == "valid"
    missing = aggregate_report(program, results[:1])
    assert missing.score is None and missing.passed is None
    assert missing.error is not None and missing.error.code == "RESULT_SET_MISMATCH"
    duplicate = aggregate_report(program, (results[0], results[0]))
    assert duplicate.error is not None and duplicate.error.code == "RESULT_SET_MISMATCH"
    other = evaluate_metric(program, "b", replace(snapshot(), evidence=replace(snapshot().evidence, sim_tick=11)))
    mixed = aggregate_report(program, (results[0], other))
    assert mixed.score is None and mixed.passed is None
    assert mixed.error is not None and mixed.error.code == "EVIDENCE_MISMATCH"


def test_optional_missing_metric_does_not_silently_disappear_from_report() -> None:
    program = program_for(position(entity_id="missing"))
    report = aggregate_report(program, evaluate_all(program, snapshot()))
    assert report.validity == "unavailable"
    assert report.score is None and report.passed is None


@pytest.mark.parametrize(
    "changes", [{"value": math.nan}, {"value": True}, {"unit": "rad"}, {"direction": "boolean"}, {"score": math.inf}]
)
def test_report_rejects_malformed_supplied_metric_results(changes: dict[str, object]) -> None:
    program = program_for(position())
    result = evaluate_metric(program, "check", snapshot())
    report = aggregate_report(program, (replace(result, **changes),))
    assert report.validity == "invalid"
    assert report.error is not None and report.error.code == "RESULT_INVALID"
    assert report.score is None and report.passed is None


def test_snapshot_rejects_duplicate_and_mismatched_owners() -> None:
    facts = snapshot()
    with pytest.raises(ValueError, match="duplicate poses"):
        replace(facts, poses=(*facts.poses, facts.poses[0]))
    with pytest.raises(ValueError, match="mismatched link"):
        replace(facts, attachments=(AttachmentFact("robot", "cup", None, "hand"),))


@pytest.mark.parametrize(("x", "expected"), [(0, 1.0), (0.5, 0.5), (2, 0.0)])
def test_linear_score_clamps_at_explicit_endpoints(x: float, expected: float) -> None:
    program = program_for(position(score={"kind": "linear", "full_at": 0, "zero_at": 1}))
    facts = snapshot()
    result = evaluate_metric(
        program, "check", replace(facts, poses=(replace(facts.poses[0], xyz_m=(x, 0, 0)), *facts.poses[1:]))
    )
    assert result.score == expected
