"""Strict configuration for atomic Mission metrics and an execution score."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType
from typing import Literal, TypeAlias, cast


class EvaluationConfigurationError(ValueError):
    """An authored metric cannot be admitted; ``path`` identifies its field."""

    def __init__(self, code: str, path: str, message: str) -> None:
        self.code = code
        self.path = path
        super().__init__(f"{path}: {message}")


def _mapping(value: object, path: str) -> dict[str, object]:
    if not isinstance(value, Mapping) or any(type(key) is not str for key in value):
        raise EvaluationConfigurationError("INVALID_TYPE", path, "must be a string-keyed mapping")
    return dict(value)


def _fields(value: dict[str, object], required: set[str], optional: set[str], path: str) -> None:
    missing = sorted(required - value.keys())
    extra = sorted(value.keys() - required - optional)
    if missing:
        raise EvaluationConfigurationError("MISSING_FIELD", f"{path}.{missing[0]}", "is required")
    if extra:
        raise EvaluationConfigurationError("UNKNOWN_FIELD", f"{path}.{extra[0]}", "is not supported")


def _text(value: object, path: str) -> str:
    if type(value) is not str or not value.strip():
        raise EvaluationConfigurationError("INVALID_TYPE", path, "must be a non-empty string")
    return value


def _number(value: object, path: str, *, nonnegative: bool = False) -> float:
    if type(value) not in (int, float):
        raise EvaluationConfigurationError("INVALID_TYPE", path, "must be a finite number")
    try:
        result = float(cast("int | float", value))
    except OverflowError as error:
        raise EvaluationConfigurationError("INVALID_VALUE", path, "must be finite") from error
    if not math.isfinite(result) or (nonnegative and result < 0):
        raise EvaluationConfigurationError("INVALID_VALUE", path, "must be finite and within its range")
    return result


def _vector(value: object, size: int, path: str) -> tuple[float, ...]:
    if type(value) not in (list, tuple) or len(cast("list[object]", value)) != size:
        raise EvaluationConfigurationError("INVALID_TYPE", path, f"must contain {size} numbers")
    return tuple(_number(item, f"{path}[{index}]") for index, item in enumerate(cast("list[object]", value)))


@dataclass(frozen=True, slots=True)
class LinearScore:
    """Clamp a lower-is-better metric between explicit full and zero endpoints."""

    full_at: float
    zero_at: float


@dataclass(frozen=True, slots=True)
class PassFailScore:
    """Explicitly assign scores according to whether the boolean target matches."""

    pass_score: float
    fail_score: float


ScoreSpec: TypeAlias = LinearScore | PassFailScore
MetricKind: TypeAlias = Literal[
    "position_error",
    "position_region",
    "orientation_error",
    "joint_error",
    "attachment",
    "linear_speed",
]


@dataclass(frozen=True, slots=True)
class MetricSpec:
    """An admitted atomic metric; construct through EvaluationProgram."""

    kind: MetricKind
    entity_id: str
    link_id: str | None = None
    target: float | bool | tuple[float, ...] | None = None
    tolerance: float | None = None
    score: ScoreSpec | None = None
    joint_id: str | None = None
    unit: str = "m"
    parent_entity_id: str | None = None
    parent_link_id: str | None = None


@dataclass(frozen=True, slots=True)
class AggregateSpec:
    weights: Mapping[str, float]
    require_pass: tuple[str, ...]


def _score(value: object, kind: MetricKind, path: str) -> ScoreSpec:
    document = _mapping(value, path)
    if kind == "attachment":
        _fields(document, {"kind", "pass_score", "fail_score"}, set(), path)
        if document["kind"] != "pass_fail":
            raise EvaluationConfigurationError("INVALID_VALUE", f"{path}.kind", "must be pass_fail")
        full = _number(document["pass_score"], f"{path}.pass_score", nonnegative=True)
        zero = _number(document["fail_score"], f"{path}.fail_score", nonnegative=True)
        if not 0 <= zero <= full <= 1:
            raise EvaluationConfigurationError("INVALID_VALUE", path, "requires 0 <= fail_score <= pass_score <= 1")
        return PassFailScore(full, zero)
    _fields(document, {"kind", "full_at", "zero_at"}, set(), path)
    if document["kind"] != "linear":
        raise EvaluationConfigurationError("INVALID_VALUE", f"{path}.kind", "must be linear")
    full = _number(document["full_at"], f"{path}.full_at", nonnegative=True)
    zero = _number(document["zero_at"], f"{path}.zero_at", nonnegative=True)
    if full >= zero:
        raise EvaluationConfigurationError("INVALID_VALUE", path, "requires 0 <= full_at < zero_at")
    return LinearScore(full, zero)


def _metric(value: object, path: str) -> MetricSpec:
    document = _mapping(value, path)
    kind = _text(document.get("kind"), f"{path}.kind")
    if kind not in {
        "position_error",
        "position_region",
        "orientation_error",
        "joint_error",
        "attachment",
        "linear_speed",
    }:
        raise EvaluationConfigurationError("UNSUPPORTED_METRIC", f"{path}.kind", f"unsupported metric {kind!r}")
    admitted_kind = cast("MetricKind", kind)
    required = {"kind", "entity_id"}
    optional = {"score"}
    if kind == "attachment":
        required |= {"parent_entity_id", "target"}
        optional |= {"parent_link_id", "link_id"}
    else:
        optional.add("tolerance")
        if kind in {"position_error", "orientation_error"}:
            optional |= {"parent_entity_id", "parent_link_id"}
        if kind == "joint_error":
            required |= {"joint_id", "target", "unit"}
        else:
            optional.add("link_id")
            if kind != "linear_speed":
                required.add("target")
    _fields(document, required, optional, path)
    entity = _text(document["entity_id"], f"{path}.entity_id")
    link = _text(document["link_id"], f"{path}.link_id") if "link_id" in document else None
    tolerance = (
        _number(document["tolerance"], f"{path}.tolerance", nonnegative=True) if "tolerance" in document else None
    )
    scoring = _score(document["score"], admitted_kind, f"{path}.score") if "score" in document else None
    target: float | bool | tuple[float, ...] | None = None
    unit = "m"
    joint: str | None = None
    parent: str | None = None
    parent_link: str | None = None
    if kind == "position_error":
        target = _vector(document["target"], 3, f"{path}.target")
    elif kind == "position_region":
        target = _vector(document["target"], 6, f"{path}.target")
        if any(target[i] > target[i + 3] for i in range(3)):
            raise EvaluationConfigurationError("INVALID_VALUE", path, "region min must not exceed max")
    elif kind == "orientation_error":
        target = _vector(document["target"], 4, f"{path}.target")
        norm = math.hypot(*target)
        if abs(norm - 1.0) > 1e-4:
            raise EvaluationConfigurationError("INVALID_QUATERNION", f"{path}.target", "must be unit xyzw quaternion")
        target = tuple(component / norm for component in target)
        unit = "rad"
    elif kind == "joint_error":
        target = _number(document["target"], f"{path}.target")
        joint = _text(document["joint_id"], f"{path}.joint_id")
        unit = _text(document["unit"], f"{path}.unit")
        if unit not in {"m", "rad"}:
            raise EvaluationConfigurationError("INVALID_VALUE", f"{path}.unit", "must be m or rad")
    elif kind == "linear_speed":
        unit = "m/s"
    else:
        if type(document["target"]) is not bool:
            raise EvaluationConfigurationError("INVALID_TYPE", f"{path}.target", "must be a boolean")
        target = document["target"]
        unit = "1"
    if "parent_entity_id" in document:
        parent = _text(document["parent_entity_id"], f"{path}.parent_entity_id")
        if parent == entity:
            label = "attachment" if kind == "attachment" else "metric"
            raise EvaluationConfigurationError("INVALID_VALUE", path, f"{label} endpoints must differ")
        parent_link = (
            _text(document["parent_link_id"], f"{path}.parent_link_id") if "parent_link_id" in document else None
        )
    elif "parent_link_id" in document:
        raise EvaluationConfigurationError("INVALID_VALUE", path, "parent_link_id requires parent_entity_id")
    return MetricSpec(admitted_kind, entity, link, target, tolerance, scoring, joint, unit, parent, parent_link)


@dataclass(frozen=True, slots=True)
class EvaluationProgram:
    """Independent metrics with a versioned, optional report selection."""

    metrics: Mapping[str, MetricSpec]
    aggregate: AggregateSpec
    schema: str = "mission-evaluation/1"
    report_metrics: tuple[str, ...] | None = None

    @property
    def report_enabled(self) -> bool:
        return self.schema == "mission-evaluation/1" or self.report_metrics is not None

    @property
    def report_metric_ids(self) -> tuple[str, ...]:
        if not self.report_enabled:
            raise ValueError("no execution report was requested")
        return tuple(self.metrics) if self.report_metrics is None else self.report_metrics

    @classmethod
    def from_document(cls, value: object) -> EvaluationProgram:
        document = _mapping(value, "$")
        schema = document.get("schema")
        if schema == "mission-semantic-evaluation/1":
            _fields(document, {"schema"}, {"semantic_tasks", "auxiliary_nodes"}, "$")
            if not isinstance(document.get("semantic_tasks", []), (list, tuple)):
                raise ValueError("semantic_tasks must be a list")
            if not isinstance(document.get("auxiliary_nodes", []), (list, tuple)):
                raise ValueError("auxiliary_nodes must be a list")
            # This metadata annotates outcomes; production control does not run
            # evaluators or change physical actions because an annotation exists.
            return cls(MappingProxyType({}), AggregateSpec(MappingProxyType({}), ()), schema)
        if schema == "mission-evaluation/1":
            _fields(document, {"schema", "metrics", "aggregate"}, set(), "$")
        elif schema == "mission-evaluation/2":
            _fields(document, {"schema", "metrics"}, {"report"}, "$")
        else:
            raise EvaluationConfigurationError(
                "UNSUPPORTED_SCHEMA", "$.schema", "must be mission-evaluation/1 or mission-evaluation/2"
            )
        raw_metrics = _mapping(document["metrics"], "$.metrics")
        if not raw_metrics or len(raw_metrics) > 1024:
            raise EvaluationConfigurationError("INVALID_VALUE", "$.metrics", "must contain between 1 and 1024 metrics")
        metrics = {_text(key, "$.metrics.<id>"): _metric(item, f"$.metrics.{key}") for key, item in raw_metrics.items()}
        selected: tuple[str, ...] | None = None
        aggregate_path = "$.aggregate"
        report_metrics = metrics
        if schema == "mission-evaluation/2":
            if "report" not in document:
                return cls(MappingProxyType(metrics), AggregateSpec(MappingProxyType({}), ()), schema)
            report = _mapping(document["report"], "$.report")
            _fields(report, {"boundary", "metrics", "aggregate"}, set(), "$.report")
            if report["boundary"] != "execution_end":
                raise EvaluationConfigurationError("INVALID_VALUE", "$.report.boundary", "must be execution_end")
            raw_selected = report["metrics"]
            if type(raw_selected) is not list or not raw_selected:
                raise EvaluationConfigurationError("INVALID_TYPE", "$.report.metrics", "must be a non-empty list")
            selected = tuple(_text(item, "$.report.metrics") for item in raw_selected)
            if len(selected) != len(set(selected)) or any(key not in metrics for key in selected):
                raise EvaluationConfigurationError(
                    "INVALID_VALUE", "$.report.metrics", "must contain unique declared metric IDs"
                )
            report_metrics = {key: metrics[key] for key in selected}
            aggregate_path = "$.report.aggregate"
            aggregation = _mapping(report["aggregate"], aggregate_path)
        else:
            aggregation = _mapping(document["aggregate"], aggregate_path)
        _fields(aggregation, {"weights", "require_pass", "missing"}, set(), aggregate_path)
        if aggregation["missing"] != "error":
            raise EvaluationConfigurationError("INVALID_VALUE", f"{aggregate_path}.missing", "must be error")
        raw_weights = _mapping(aggregation["weights"], f"{aggregate_path}.weights")
        weights: dict[str, float] = {}
        for metric_id, raw_weight in raw_weights.items():
            path = f"{aggregate_path}.weights.{metric_id}"
            if metric_id not in report_metrics or report_metrics[metric_id].score is None:
                raise EvaluationConfigurationError(
                    "SCORE_UNDEFINED", path, "must name a metric with explicit score mapping"
                )
            weight = _number(raw_weight, path, nonnegative=True)
            if weight <= 0:
                raise EvaluationConfigurationError("INVALID_VALUE", path, "must be positive")
            weights[metric_id] = weight
        if weights and not math.isfinite(sum(weights.values())):
            raise EvaluationConfigurationError(
                "INVALID_VALUE", f"{aggregate_path}.weights", "weight sum must be finite"
            )
        raw_required = aggregation["require_pass"]
        if type(raw_required) is not list:
            raise EvaluationConfigurationError("INVALID_TYPE", f"{aggregate_path}.require_pass", "must be a list")
        required = tuple(_text(item, f"{aggregate_path}.require_pass") for item in raw_required)
        if len(required) != len(set(required)):
            raise EvaluationConfigurationError(
                "INVALID_VALUE", f"{aggregate_path}.require_pass", "must contain unique IDs"
            )
        for metric_id in required:
            spec = report_metrics.get(metric_id)
            if spec is None or (spec.kind != "attachment" and spec.tolerance is None):
                raise EvaluationConfigurationError(
                    "PASS_UNDEFINED", f"{aggregate_path}.require_pass", "must name metrics with explicit pass criteria"
                )
        return cls(MappingProxyType(metrics), AggregateSpec(MappingProxyType(weights), required), schema, selected)

    def to_document(self) -> dict[str, object]:
        metrics: dict[str, object] = {}
        for metric_id, spec in self.metrics.items():
            metric: dict[str, object] = {"kind": spec.kind, "entity_id": spec.entity_id}
            for key, value in (
                ("link_id", spec.link_id),
                ("tolerance", spec.tolerance),
                ("joint_id", spec.joint_id),
                ("parent_entity_id", spec.parent_entity_id),
                ("parent_link_id", spec.parent_link_id),
            ):
                if value is not None:
                    metric[key] = value
            if spec.target is not None:
                metric["target"] = list(spec.target) if isinstance(spec.target, tuple) else spec.target
            if spec.kind == "joint_error":
                metric["unit"] = spec.unit
            if isinstance(spec.score, LinearScore):
                metric["score"] = {"kind": "linear", "full_at": spec.score.full_at, "zero_at": spec.score.zero_at}
            elif isinstance(spec.score, PassFailScore):
                metric["score"] = {
                    "kind": "pass_fail",
                    "pass_score": spec.score.pass_score,
                    "fail_score": spec.score.fail_score,
                }
            metrics[metric_id] = metric
        document: dict[str, object] = {"schema": self.schema, "metrics": metrics}
        aggregation = {
            "weights": dict(self.aggregate.weights),
            "require_pass": list(self.aggregate.require_pass),
            "missing": "error",
        }
        if self.schema == "mission-evaluation/1":
            document["aggregate"] = aggregation
        elif self.report_enabled:
            document["report"] = {
                "boundary": "execution_end", "metrics": list(self.report_metric_ids), "aggregate": aggregation,
            }
        return document
