from __future__ import annotations

import asyncio
from dataclasses import replace

import pytest
from tests.evaluation.test_metrics import position, program_for, snapshot

from fastsim_plugin_mission.evaluation import (
    EvaluationError,
    EvaluationProgram,
    EvaluationReadError,
    EvaluationService,
    EvaluationSnapshot,
)


class FactSource:
    def __init__(self) -> None:
        self.facts = snapshot()
        self.reads = 0
        self.error: Exception | None = None

    async def snapshot(self) -> EvaluationSnapshot:
        self.reads += 1
        if self.error is not None:
            raise self.error
        return self.facts


def test_service_reads_one_atomic_fact_set_for_all_report_metrics() -> None:
    async def run() -> None:
        program = EvaluationProgram.from_document({
            "schema": "mission-evaluation/1",
            "metrics": {
                "placement": position(tolerance=0.5),
                "joint": {
                    "kind": "joint_error", "entity_id": "robot", "joint_id": "joint",
                    "unit": "rad", "target": 0.1, "tolerance": 0.2,
                },
            },
            "aggregate": {"weights": {}, "require_pass": ["placement", "joint"], "missing": "error"},
        })
        source = FactSource()
        report = await EvaluationService(program, source).report()
        assert source.reads == 1
        assert report.validity == "valid"
        assert report.passed is True
        assert {result.metric_id: result.value for result in report.metrics} == {"placement": 0.5, "joint": 0.1}
        assert all(result.evidence is source.facts.evidence for result in report.metrics)

    asyncio.run(run())


def test_service_reloads_facts_and_never_reuses_a_previous_metric_value() -> None:
    async def run() -> None:
        source = FactSource()
        service = EvaluationService(program_for(position(tolerance=0.5)), source)
        first = await service.evaluate("check")
        source.facts = replace(
            source.facts,
            poses=(replace(source.facts.poses[0], xyz_m=(1.0, 0.0, 0.0)), *source.facts.poses[1:]),
        )
        second = await service.evaluate("check")
        assert source.reads == 2
        assert first.value == 0.5 and first.passed is True
        assert second.value == 1.0 and second.passed is False

    asyncio.run(run())


def test_service_preserves_unavailable_evidence_without_manufacturing_a_score() -> None:
    async def run() -> None:
        source = FactSource()
        source.error = EvaluationReadError(
            EvaluationError("EVIDENCE_STALE", "snapshot is too old"), source.facts.evidence,
        )
        service = EvaluationService(
            program_for(
                position(tolerance=0.5, score={"kind": "linear", "full_at": 0, "zero_at": 1}),
                weight=True, required=True,
            ),
            source,
        )
        result = await service.evaluate("check")
        report = await service.report()
        assert source.reads == 2
        assert result.validity == "unavailable" and result.value is None
        assert result.score is None and result.passed is None
        assert result.error is not None and result.error.code == "EVIDENCE_STALE"
        assert result.evidence is source.facts.evidence
        assert report.validity == "unavailable" and report.score is None and report.passed is None

    asyncio.run(run())


def test_service_rejects_unknown_metric_before_read_and_preserves_unexpected_provider_failure() -> None:
    async def run() -> None:
        source = FactSource()
        service = EvaluationService(program_for(position()), source)
        with pytest.raises(KeyError):
            await service.evaluate("unknown")
        assert source.reads == 0
        source.error = RuntimeError("provider failed unexpectedly")
        with pytest.raises(RuntimeError, match="provider failed unexpectedly"):
            await service.report()
        assert source.reads == 1

    asyncio.run(run())
