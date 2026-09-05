from __future__ import annotations

import asyncio
from copy import deepcopy

import pytest
from tests.evaluation.test_metrics import position, snapshot
from tests.evaluation.test_service import FactSource

from fastsim_plugin_mission.evaluation import (
    EvaluationConfigurationError,
    EvaluationError,
    EvaluationProgram,
    EvaluationReadError,
    EvaluationService,
    aggregate_report,
    evaluate_all,
)


def document(*, report: bool = False):
    result = {
        "schema": "mission-evaluation/2",
        "metrics": {
            "placement": position(tolerance=0.5, score={"kind": "linear", "full_at": 0, "zero_at": 2}),
            "early_only": position(entity_id="removed-object", tolerance=0.1),
        },
    }
    if report:
        result["report"] = {
            "boundary": "execution_end",
            "metrics": ["placement"],
            "aggregate": {"weights": {"placement": 2}, "require_pass": ["placement"], "missing": "error"},
        }
    return result


def test_catalog_without_report_keeps_independent_evaluation_and_performs_no_final_read():
    async def run():
        authored = document()
        program = EvaluationProgram.from_document(authored)
        assert program.to_document() == authored
        assert EvaluationProgram.from_document(program.to_document()) == program
        assert not program.report_enabled
        source = FactSource()
        service = EvaluationService(program, source)
        assert await service.report() is None
        assert source.reads == 0
        result = await service.evaluate("placement")
        assert result.passed is True and result.value == 0.5
        assert result.score == 0.75
        assert await service.report() is None
        assert source.reads == 1
        with pytest.raises(ValueError, match="no execution report"):
            aggregate_report(program, (result,))
    asyncio.run(run())


def test_selected_report_is_atomic_and_does_not_require_early_only_metrics():
    async def run():
        authored = document(report=True)
        program = EvaluationProgram.from_document(authored)
        assert program.report_metric_ids == ("placement",)
        assert program.to_document() == authored
        assert EvaluationProgram.from_document(program.to_document()) == program
        source = FactSource()
        service = EvaluationService(program, source)
        report = await service.report()
        assert source.reads == 1
        assert report is not None
        assert report.validity == "valid" and report.passed is True
        assert report.score == 0.75
        assert tuple(metric.metric_id for metric in report.metrics) == ("placement",)
        # The early metric remains independently usable and honestly unavailable.
        missing = await service.evaluate("early_only")
        assert missing.validity == "unavailable"
        assert missing.error.code == "ENTITY_UNAVAILABLE"
        all_results = evaluate_all(program, snapshot())
        assert aggregate_report(program, all_results).error.code == "RESULT_SET_MISMATCH"
        assert source.reads == 2
    asyncio.run(run())


def test_selected_missing_metric_invalidates_report_without_reweighting():
    async def run():
        authored = document(report=True)
        authored["report"]["metrics"].append("early_only")
        program = EvaluationProgram.from_document(authored)
        source = FactSource()
        report = await EvaluationService(program, source).report()
        assert source.reads == 1
        assert report is not None and report.validity == "unavailable"
        assert report.score is None and report.passed is None
        assert {metric.metric_id for metric in report.metrics} == {"placement", "early_only"}
    asyncio.run(run())


def test_report_source_failure_retains_exact_selection_and_error():
    async def run():
        source = FactSource()
        source.error = EvaluationReadError(EvaluationError("SOURCE_CLOSED", "closed"), snapshot().evidence)
        report = await EvaluationService(EvaluationProgram.from_document(document(report=True)), source).report()
        assert source.reads == 1
        assert report is not None and report.error.code == "SOURCE_CLOSED"
        assert tuple(metric.metric_id for metric in report.metrics) == ("placement",)
    asyncio.run(run())


@pytest.mark.parametrize(
    "key,value,code,path",
    [
        ("boundary", "after_motion", "INVALID_VALUE", "$.report.boundary"),
        ("metrics", [], "INVALID_TYPE", "$.report.metrics"),
        ("metrics", "placement", "INVALID_TYPE", "$.report.metrics"),
        ("metrics", ["placement", "placement"], "INVALID_VALUE", "$.report.metrics"),
        ("metrics", ["unknown"], "INVALID_VALUE", "$.report.metrics"),
        ("metrics", [True], "INVALID_TYPE", "$.report.metrics"),
        ("aggregate", {"weights": {}, "require_pass": ["early_only"], "missing": "error"},
         "PASS_UNDEFINED", "$.report.aggregate.require_pass"),
        ("aggregate", {"weights": {"early_only": 1}, "require_pass": [], "missing": "error"},
         "SCORE_UNDEFINED", "$.report.aggregate.weights.early_only"),
        ("aggregate", {"weights": {}, "require_pass": [], "missing": "skip"},
         "INVALID_VALUE", "$.report.aggregate.missing"),
    ],
)
def test_invalid_report_contract_is_rejected_with_precise_path(key, value, code, path):
    authored = document(report=True)
    authored["report"][key] = deepcopy(value)
    with pytest.raises(EvaluationConfigurationError) as caught:
        EvaluationProgram.from_document(authored)
    assert caught.value.code == code
    assert caught.value.path == path


@pytest.mark.parametrize("report", [None, False, [], {}])
def test_report_must_be_omitted_or_explicitly_complete(report):
    authored = document()
    authored["report"] = report
    with pytest.raises(EvaluationConfigurationError):
        EvaluationProgram.from_document(authored)


def test_v1_keeps_required_whole_catalog_report_and_v2_rejects_root_aggregate():
    async def run():
        authored = document()
        authored["aggregate"] = {"weights": {}, "require_pass": [], "missing": "error"}
        with pytest.raises(EvaluationConfigurationError) as caught:
            EvaluationProgram.from_document(authored)
        assert caught.value.path == "$.aggregate"
        authored["schema"] = "mission-evaluation/1"
        program = EvaluationProgram.from_document(authored)
        assert program.report_enabled
        assert program.report_metric_ids == ("placement", "early_only")
        report = await EvaluationService(program, FactSource()).report()
        assert report is not None and report.validity == "unavailable"
        assert tuple(metric.metric_id for metric in report.metrics) == program.report_metric_ids
        del authored["aggregate"]
        with pytest.raises(EvaluationConfigurationError) as caught:
            EvaluationProgram.from_document(authored)
        assert caught.value.path == "$.aggregate"
    asyncio.run(run())
