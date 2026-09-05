"""Metric execution over a simulator-independent source of atomic facts."""

from __future__ import annotations

from typing import Protocol

from fastsim_plugin_mission.evaluation.config import EvaluationProgram
from fastsim_plugin_mission.evaluation.engine import aggregate_report, evaluate_metric, unavailable_result
from fastsim_plugin_mission.evaluation.models import (
    EvaluationReadError,
    EvaluationReport,
    EvaluationSnapshot,
    MetricResult,
)


class EvaluationSource(Protocol):
    async def snapshot(self) -> EvaluationSnapshot:
        """Return one atomic fact set or raise EvaluationReadError."""
        ...


class EvaluationService:
    """Metric evaluation for one execution; each call reads fresh facts once."""

    def __init__(self, program: EvaluationProgram, source: EvaluationSource) -> None:
        self.program = program
        self.source = source

    async def evaluate(self, metric_id: str) -> MetricResult:
        if metric_id not in self.program.metrics:
            raise KeyError(metric_id)
        try:
            snapshot = await self.source.snapshot()
        except EvaluationReadError as error:
            return unavailable_result(self.program, metric_id, error.error, error.evidence)
        return evaluate_metric(self.program, metric_id, snapshot)

    async def report(self) -> EvaluationReport | None:
        if not self.program.report_enabled:
            return None
        selected = self.program.report_metric_ids
        try:
            snapshot = await self.source.snapshot()
        except EvaluationReadError as error:
            results = tuple(
                unavailable_result(self.program, metric_id, error.error, error.evidence)
                for metric_id in selected
            )
        else:
            results = tuple(evaluate_metric(self.program, metric_id, snapshot) for metric_id in selected)
        return aggregate_report(self.program, results)


__all__ = ["EvaluationService", "EvaluationSource"]
