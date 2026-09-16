from __future__ import annotations

import json
from pathlib import Path

import pytest
import yaml
from fastsim_plugin_mission_test_support.graphs import action_node, task_graph

from fastsim_plugin_mission.blueprint.cli import main, validate_file


def graph(*, metric: bool = False) -> dict[str, object]:
    return task_graph(
        name="inspection",
        entry="start",
        nodes={"start": {"kind": "evaluate", "metric_id": "placement"} if metric else {"kind": "success"}},
    )


def evaluation() -> dict[str, object]:
    return {
        "schema": "mission-evaluation/1",
        "metrics": {"placement": {"kind": "position_error", "entity_id": "cup", "target": [0, 0, 0], "tolerance": 0.1}},
        "aggregate": {"weights": {}, "require_pass": ["placement"], "missing": "error"},
    }


def write(path: Path, value: object) -> Path:
    path.write_text(yaml.safe_dump(value, sort_keys=False), encoding="utf-8")
    return path


def test_valid_standalone_cli_emits_structured_digest_and_explicit_offline_scope(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    path = write(tmp_path / "blueprint.yaml", graph())
    assert main(["validate", str(path), "--json"]) == 0
    output = json.loads(capsys.readouterr().out)
    assert output["schema"] == "mission-blueprint-validation/1"
    assert output["valid"] is True and output["diagnostics"] == []
    assert len(output["blueprint_digest"]) == 64
    assert len(output["mission_digest"]) == 64
    assert output["evaluation_digest"] is None
    assert output["checks"]["physical_validation"] is False
    assert "external_pose_and_solver_resources" in output["checks"]["not_checked"]


@pytest.mark.parametrize("wrapper", ["run", "scenario", "standalone"])
def test_embedded_and_external_evaluation_use_same_compiled_contract(tmp_path: Path, wrapper: str) -> None:
    task = graph(metric=True)
    metrics = evaluation()
    if wrapper == "run":
        document = {
            "schema": "fastsim/2",
            "backend": "not_checked_here",
            "scenario": {"behavior": {"task": task}, "evaluation": metrics},
        }
    elif wrapper == "scenario":
        document = {"behavior": {"task": task}, "evaluation": metrics}
    else:
        document = task
    path = write(tmp_path / "input.yaml", document)
    metric_path = write(tmp_path / "evaluation.yaml", metrics)
    result = validate_file(path, evaluation_path=metric_path if wrapper == "standalone" else None)
    assert result["valid"] is True
    assert result["metric_count"] == 1
    assert result["evaluation_digest"] is not None


def test_semantic_digests_ignore_yaml_layout_and_include_scoring_policy(tmp_path: Path) -> None:
    task_path = write(tmp_path / "task.yaml", graph(metric=True))
    metrics = evaluation()
    metric_path = write(tmp_path / "evaluation.yaml", metrics)
    first = validate_file(task_path, evaluation_path=metric_path)
    task_path.write_text(
        "# handwritten comment\n" + yaml.safe_dump(graph(metric=True), sort_keys=True), encoding="utf-8"
    )
    second = validate_file(task_path, evaluation_path=metric_path)
    assert second["blueprint_digest"] == first["blueprint_digest"]
    assert second["mission_digest"] == first["mission_digest"]
    changed = evaluation()
    changed["metrics"]["placement"]["tolerance"] = 0.2  # type: ignore[index]
    write(metric_path, changed)
    third = validate_file(task_path, evaluation_path=metric_path)
    assert third["blueprint_digest"] == first["blueprint_digest"]
    assert third["evaluation_digest"] != first["evaluation_digest"]
    assert third["mission_digest"] != first["mission_digest"]


def test_unknown_metric_is_not_silently_accepted_without_evaluation(tmp_path: Path) -> None:
    result = validate_file(write(tmp_path / "task.yaml", graph(metric=True)))
    assert result["valid"] is False
    assert result["diagnostics"][0]["code"] == "METRIC_NOT_FOUND"  # type: ignore[index]


def test_invalid_embedded_metric_reports_original_scenario_location(tmp_path: Path) -> None:
    metrics = evaluation()
    metrics["metrics"]["placement"]["tolerance"] = -1  # type: ignore[index]
    path = write(
        tmp_path / "scenario.yaml", {"scenario": {"behavior": {"task": graph(metric=True)}, "evaluation": metrics}}
    )
    result = validate_file(path)
    diagnostic = result["diagnostics"][0]  # type: ignore[index]
    assert diagnostic["path"] == "$.scenario.evaluation.metrics.placement.tolerance"
    assert diagnostic["source"] == str(path)


def test_invalid_graph_reports_original_scenario_location(tmp_path: Path) -> None:
    task = graph()
    task["start"] = {"kind": "sequence", "children": ["missing"]}  # type: ignore[index]
    result = validate_file(write(tmp_path / "scenario.yaml", {"scenario": {"behavior": {"task": task}}}))
    diagnostic = result["diagnostics"][0]  # type: ignore[index]
    assert diagnostic["code"] == "NODE_NOT_FOUND"
    assert diagnostic["path"].startswith("$.scenario.behavior.task")


def test_separate_evaluation_errors_identify_separate_file(tmp_path: Path) -> None:
    metrics = evaluation()
    metrics["metrics"]["placement"]["kind"] = "sensor_that_does_not_exist"  # type: ignore[index]
    metric_path = write(tmp_path / "metrics.yaml", metrics)
    result = validate_file(write(tmp_path / "task.yaml", graph(metric=True)), evaluation_path=metric_path)
    diagnostic = result["diagnostics"][0]  # type: ignore[index]
    assert diagnostic["code"] == "UNSUPPORTED_METRIC"
    assert diagnostic["source"] == str(metric_path)
    assert diagnostic["path"] == "$.metrics.placement.kind"


def test_explicit_evaluation_replacement_and_null_are_rejected(tmp_path: Path) -> None:
    scenario = {"scenario": {"behavior": {"task": graph()}, "evaluation": evaluation()}}
    path = write(tmp_path / "scenario.yaml", scenario)
    metric_path = write(tmp_path / "metrics.yaml", evaluation())
    result = validate_file(path, evaluation_path=metric_path)
    assert result["diagnostics"][0]["code"] == "EVALUATION_SOURCE_CONFLICT"  # type: ignore[index]
    scenario["scenario"]["evaluation"] = None
    assert validate_file(write(path, scenario))["valid"] is False
    write(metric_path, None)
    assert validate_file(write(path, graph()), evaluation_path=metric_path)["valid"] is False


@pytest.mark.parametrize(
    ("text", "code"),
    [
        ("schema: mission-blueprint/1\nname: a\nname: b\nentry: s\nnodes: {s: {kind: success}}", "DUPLICATE_KEY"),
        ("schema: mission-blueprint/1\nname: a\nentry: s\nnodes: &n {s: {kind: success}}", "YAML_ANCHOR_FORBIDDEN"),
        ("schema: mission-blueprint/1\nname: a\nentry: s\nnodes: *n", "YAML_ALIAS_FORBIDDEN"),
        ("!!python/object/apply:os.system ['must not run']", "YAML_TAG_FORBIDDEN"),
        ("schema: [unterminated", "DOCUMENT_PARSE_FAILED"),
    ],
)
def test_cli_uses_strict_codec_yaml_policy(tmp_path: Path, text: str, code: str) -> None:
    path = tmp_path / "task.yaml"
    path.write_text(text, encoding="utf-8")
    result = validate_file(path)
    assert result["valid"] is False
    assert result["diagnostics"][0]["code"] == code  # type: ignore[index]


def test_invalid_json_stdout_has_nonzero_status_without_traceback(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    path = write(tmp_path / "task.yaml", {"not": "a blueprint"})
    assert main(["validate", str(path), "--json"]) == 1
    output = capsys.readouterr()
    assert output.err == ""
    diagnostic = json.loads(output.out)["diagnostics"][0]
    assert set(diagnostic) == {"code", "path", "message", "severity", "source"}
    assert diagnostic["severity"] == "error"


def test_text_output_also_states_physical_validation_was_not_run(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert main(["validate", str(write(tmp_path / "task.yaml", graph()))]) == 0
    assert (
        "Physical capabilities, resources and the FastSim Run configuration were not validated"
        in capsys.readouterr().out
    )


def test_cli_reports_missing_non_utf8_and_oversized_inputs(tmp_path: Path) -> None:
    path = tmp_path / "task.yaml"
    assert validate_file(path)["diagnostics"][0]["code"] == "DOCUMENT_READ_FAILED"  # type: ignore[index]
    path.write_bytes(b"\xff")
    assert validate_file(path)["diagnostics"][0]["code"] == "DOCUMENT_ENCODING_INVALID"  # type: ignore[index]
    path.write_bytes(b" " * (8 * 1_048_576 + 1))
    assert validate_file(path)["diagnostics"][0]["code"] == "DOCUMENT_BUDGET_EXCEEDED"  # type: ignore[index]


def test_offline_validation_does_not_resolve_external_pose_files(tmp_path: Path) -> None:
    task = graph()
    task["start"] = action_node({"robot": "robot",
            "kind": "pose",
            "ee": "left",
            "solver_profile": "configured_at_run_time",
            "target": {
                "name": "world_to_goal",
                "pose": {"source": "local", "frame": "world", "data": "absent-pose-file.yaml"},
                "trans": [],
            },
        }, robot="robot", action_type="move")
    from tools.migrate_actions import convert_actions

    result = validate_file(write(tmp_path / "task.yaml", convert_actions(task)))
    assert result["valid"] is True
    assert result["checks"]["physical_validation"] is False  # type: ignore[index]


def test_examples_validate_as_authored() -> None:
    directory = Path(__file__).resolve().parents[2] / "examples" / "blueprint"
    examples = sorted(directory.glob("*.yaml"))
    assert len(examples) >= 2
    for path in examples:
        result = validate_file(path)
        assert result["valid"] is True, result["diagnostics"]


def test_rejected_legacy_path_example_reports_action_boundary() -> None:
    path = Path(__file__).resolve().parents[2] / "examples" / "blueprint" / "rejected" / "pose-path.yaml"
    result = validate_file(path)
    assert result["valid"] is False
    diagnostic = result["diagnostics"][0]  # type: ignore[index]
    assert diagnostic["code"] == "ACTION_REQUIRED"
    assert diagnostic["path"] == "$.arc.kind"
