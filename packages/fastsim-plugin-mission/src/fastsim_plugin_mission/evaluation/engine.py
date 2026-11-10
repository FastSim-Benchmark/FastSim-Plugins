"""Pure metric calculations; control completion and evaluation remain separate."""

from __future__ import annotations

import math
from dataclasses import replace
from typing import cast

from fastsim_plugin_mission.evaluation.config import EvaluationProgram, LinearScore, MetricSpec, PassFailScore
from fastsim_plugin_mission.evaluation.models import (
    EvaluationError,
    EvaluationReport,
    EvaluationSnapshot,
    EvidenceStamp,
    MetricResult,
    PoseFact,
    Validity,
)


def unavailable_result(
    program: EvaluationProgram,
    metric_id: str,
    error: EvaluationError,
    evidence: EvidenceStamp | None = None,
    *,
    validity: Validity = "unavailable",
) -> MetricResult:
    spec = program.metrics[metric_id]
    return MetricResult(
        metric_id,
        None,
        spec.unit,
        "boolean" if spec.kind == "attachment" else "lower",
        None,
        None,
        evidence,
        validity,
        error,
    )


def _pose(spec: MetricSpec, snapshot: EvaluationSnapshot) -> PoseFact | EvaluationError:
    if spec.link_id is not None and dict(snapshot.link_owners).get(spec.link_id) != spec.entity_id:
        return EvaluationError("LINK_UNAVAILABLE", "requested link does not belong to the metric entity")
    found = next(
        (pose for pose in snapshot.poses if pose.entity_id == spec.entity_id and pose.link_id == spec.link_id),
        None,
    )
    if found is None:
        return EvaluationError("POSE_UNAVAILABLE", "the requested pose is absent from the snapshot")
    if found.frame_id not in {"world", "frame.world"}:
        return EvaluationError("FRAME_UNSUPPORTED", "metric requires an explicitly world-framed pose")
    for value, size in ((found.xyz_m, 3), (found.quat_xyzw, 4), (found.linear_m_s, 3)):
        if (
            type(value) is not tuple
            or len(value) != size
            or any(type(item) not in (int, float) or not math.isfinite(item) for item in value)
        ):
            return EvaluationError("FACT_INVALID", "pose vectors must be finite immutable values of the declared size")
    if abs(math.hypot(*found.quat_xyzw) - 1) > 1e-4:
        return EvaluationError("QUATERNION_INVALID", "pose quaternion must be unit xyzw")
    return found


def _raw(spec: MetricSpec, snapshot: EvaluationSnapshot) -> float | bool | EvaluationError:
    if spec.entity_id not in snapshot.entities:
        return EvaluationError("ENTITY_UNAVAILABLE", "metric entity is absent from the authoritative catalog")
    if spec.kind == "attachment":
        if spec.parent_entity_id not in snapshot.entities:
            return EvaluationError("ENTITY_UNAVAILABLE", "attachment parent is absent from the authoritative catalog")
        for entity_id, link_id in ((spec.entity_id, spec.link_id), (spec.parent_entity_id, spec.parent_link_id)):
            if link_id is not None and dict(snapshot.link_owners).get(link_id) != entity_id:
                return EvaluationError("LINK_UNAVAILABLE", "attachment endpoint link does not belong to its entity")
        return any(
            item.parent_entity_id == spec.parent_entity_id
            and item.child_entity_id == spec.entity_id
            and (spec.parent_link_id is None or item.parent_link_id == spec.parent_link_id)
            and (spec.link_id is None or item.child_link_id == spec.link_id)
            for item in snapshot.attachments
        )
    if spec.kind == "joint_error":
        joint = next(
            (
                joint
                for joint in snapshot.joints
                if joint.entity_id == spec.entity_id and joint.joint_id == spec.joint_id
            ),
            None,
        )
        if joint is None:
            return EvaluationError("JOINT_UNAVAILABLE", "metric joint is absent from the snapshot")
        if joint.unit != spec.unit:
            return EvaluationError("UNIT_MISMATCH", "joint position and authored target must use the same unit")
        if type(joint.position) not in (int, float) or not math.isfinite(joint.position):
            return EvaluationError("FACT_INVALID", "joint position must be finite")
        # Physical scalar coordinates retain winding; this is not a shortest-angle metric.
        return abs(joint.position - cast("float", spec.target))
    pose = _pose(spec, snapshot)
    if isinstance(pose, EvaluationError):
        return pose
    if spec.parent_entity_id is not None:
        # Both operands come from the same immutable, fenced scene snapshot.
        # Reuse the public backend-neutral rigid transform, not simulator state.
        from fastsim_plugin_mission.task.unisolver import Transform

        if spec.parent_entity_id not in snapshot.entities:
            return EvaluationError("ENTITY_UNAVAILABLE", "metric parent is absent from the authoritative catalog")
        parent = _pose(replace(spec, entity_id=spec.parent_entity_id, link_id=spec.parent_link_id), snapshot)
        if isinstance(parent, EvaluationError):
            return parent
        child_q, parent_q = pose.quat_xyzw, parent.quat_xyzw
        relative = Transform(parent.xyz_m, (parent_q[3], *parent_q[:3])).inverse().compose(
            Transform(pose.xyz_m, (child_q[3], *child_q[:3]))
        )
        w, x, y, z = relative.quaternion
        pose = replace(pose, frame_id=f"parent:{spec.parent_entity_id}",
                       xyz_m=relative.position, quat_xyzw=(x, y, z, w))
    if spec.kind == "position_error":
        return math.dist(pose.xyz_m, cast("tuple[float, ...]", spec.target))
    if spec.kind == "position_region":
        bounds = cast("tuple[float, ...]", spec.target)
        return max(0.0, *(bounds[i] - pose.xyz_m[i] for i in range(3)),
                   *(pose.xyz_m[i] - bounds[i + 3] for i in range(3)))
    if spec.kind == "orientation_error":
        target = cast("tuple[float, ...]", spec.target)
        norm = math.hypot(*pose.quat_xyzw)
        dot = sum(left / norm * right for left, right in zip(pose.quat_xyzw, target, strict=True))
        return 2 * math.acos(min(1.0, abs(dot)))
    return math.hypot(*pose.linear_m_s)


def evaluate_metric(program: EvaluationProgram, metric_id: str, snapshot: EvaluationSnapshot) -> MetricResult:
    """Evaluate one declared metric; missing evidence never becomes false or zero."""
    spec = program.metrics[metric_id]
    value = _raw(spec, snapshot)
    if isinstance(value, EvaluationError):
        validity: Validity = "invalid" if value.code in {"FACT_INVALID", "QUATERNION_INVALID"} else "unavailable"
        return unavailable_result(program, metric_id, value, snapshot.evidence, validity=validity)
    if type(value) is not bool and not math.isfinite(value):
        return unavailable_result(
            program,
            metric_id,
            EvaluationError("METRIC_OVERFLOW", "computed error is not finite"),
            snapshot.evidence,
            validity="invalid",
        )
    passed = (
        value == spec.target
        if spec.kind == "attachment"
        else (value <= spec.tolerance if spec.tolerance is not None else None)
    )
    score: float | None = None
    if isinstance(spec.score, LinearScore):
        score = max(0.0, min(1.0, (spec.score.zero_at - value) / (spec.score.zero_at - spec.score.full_at)))
    elif isinstance(spec.score, PassFailScore):
        score = spec.score.pass_score if passed else spec.score.fail_score
    return MetricResult(
        metric_id,
        value,
        spec.unit,
        "boolean" if spec.kind == "attachment" else "lower",
        score,
        passed,
        snapshot.evidence,
        "valid",
    )


def evaluate_all(program: EvaluationProgram, snapshot: EvaluationSnapshot) -> tuple[MetricResult, ...]:
    """All metric values come from the same immutable read and evidence stamp."""
    return tuple(evaluate_metric(program, metric_id, snapshot) for metric_id in program.metrics)


def aggregate_report(program: EvaluationProgram, metrics: tuple[MetricResult, ...]) -> EvaluationReport:
    """Reject missing or mixed-basis results; never renormalize around omissions."""
    by_id = {result.metric_id: result for result in metrics}
    if len(by_id) != len(metrics) or set(by_id) != set(program.report_metric_ids):
        return EvaluationReport(
            metrics,
            None,
            None,
            None,
            "invalid",
            EvaluationError("RESULT_SET_MISMATCH", "report must contain exactly one result for every selected metric"),
        )
    evidence = metrics[0].evidence
    if any(result.evidence != evidence for result in metrics):
        return EvaluationReport(
            metrics,
            None,
            None,
            None,
            "invalid",
            EvaluationError("EVIDENCE_MISMATCH", "report metrics must originate from the same atomic snapshot"),
        )
    invalid = next((result for result in metrics if result.validity != "valid"), None)
    if invalid is not None:
        return EvaluationReport(metrics, None, None, evidence, invalid.validity, invalid.error)
    if evidence is None or any(
        result.error is not None
        or result.value is None
        or (
            type(result.value) is not bool
            if program.metrics[result.metric_id].kind == "attachment"
            else type(result.value) not in (int, float) or not math.isfinite(result.value)
        )
        or result.unit != program.metrics[result.metric_id].unit
        or result.direction != ("boolean" if program.metrics[result.metric_id].kind == "attachment" else "lower")
        or (result.score is not None and (type(result.score) not in (int, float) or not 0 <= result.score <= 1))
        or (result.passed is not None and type(result.passed) is not bool)
        for result in metrics
    ):
        return EvaluationReport(
            metrics,
            None,
            None,
            evidence,
            "invalid",
            EvaluationError("RESULT_INVALID", "metric result is malformed"),
        )
    score: float | None = None
    if program.aggregate.weights:
        if any(by_id[key].score is None for key in program.aggregate.weights):
            return EvaluationReport(
                metrics,
                None,
                None,
                evidence,
                "invalid",
                EvaluationError("SCORE_UNAVAILABLE", "a weighted metric has no score"),
            )
        denominator = sum(program.aggregate.weights.values())
        score = sum(
            cast("float", by_id[key].score) * (weight / denominator)
            for key, weight in program.aggregate.weights.items()
        )
        score = max(0.0, min(1.0, score))
    if any(by_id[key].passed is None for key in program.aggregate.require_pass):
        return EvaluationReport(
            metrics,
            None,
            None,
            evidence,
            "invalid",
            EvaluationError("PASS_UNAVAILABLE", "a required metric has no pass result"),
        )
    passed = (
        all(by_id[key].passed for key in program.aggregate.require_pass) if program.aggregate.require_pass else None
    )
    return EvaluationReport(metrics, score, passed, evidence, "valid")
