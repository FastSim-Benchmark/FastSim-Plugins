from __future__ import annotations

from pathlib import Path

import pytest
from fastsim_plugin_mission_test_support.graphs import task_graph

from fastsim_plugin_mission.blueprint.cli import validate_file

from .test_cli import write


@pytest.mark.parametrize("name", ["evaluation-flow", "monitored-motion"])
def test_authoring_examples_compile_with_independent_metric_catalog(name):
    path = Path(__file__).resolve().parents[2] / "examples/blueprint" / f"{name}.yaml"
    result = validate_file(path)
    assert result["valid"] is True, result["diagnostics"]
    assert result["evaluation_digest"]
    assert result["checks"]["physical_validation"] is False


@pytest.mark.parametrize("schema", [[], {}, None])
def test_invalid_schema_has_structured_diagnostic(tmp_path, schema):
    result = validate_file(write(tmp_path / "invalid.yaml", {"schema": schema}))
    assert result["valid"] is False
    assert result["diagnostics"][0]["code"] == "BLUEPRINT_REQUIRED"


def test_v2_standalone_entry_and_external_metric_catalog(tmp_path):
    graph = task_graph(
        name="check",
        entry="check",
        nodes={"check": {"kind": "evaluation", "metric_id": "placed", "mode": "check"}},
        edges=[],
    )
    evaluation = {"schema": "mission-evaluation/2", "metrics": {"placed": {
        "kind": "position_error", "entity_id": "cup", "target": [0, 0, 0], "tolerance": 0.1,
    }}}
    path = write(tmp_path / "graph.yaml", graph)
    metrics = write(tmp_path / "metrics.yaml", evaluation)
    assert validate_file(path)["valid"] is False
    result = validate_file(path, evaluation_path=metrics)
    assert result["valid"] is True, result["diagnostics"]
