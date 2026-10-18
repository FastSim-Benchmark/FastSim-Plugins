# ruff: noqa: RUF001  # Chinese report text intentionally uses Chinese punctuation.
"""Run-level failures must not be hidden by partial or even high physical scores."""

import json
from pathlib import Path

import pytest

from fastsim_plugin_mission.evaluation.finalize_run import finalize_run, find_score_report

RUN_ID = "run-1e"


def _write_case(
    tmp_path, *, completed=False, mission="cancelled", stop_reason="duration", ok=False, plugin_failures=()
):
    mission_dir = tmp_path / "mission-runs" / "execution-1"
    mission_dir.mkdir(parents=True)
    stages = {
        name: "completed" if completed else "candidate"
        for name in ("pick_mug", "carry_to_machine", "place_on_tray", "approach_button", "press_button")
    }
    report = {
        "mode": "online_scene_query",
        "partial": not completed,
        "physical_grasp_assist": {"enabled": False},
        "runs": [{
            "full_chain": stages,
            "events": [],
            "series": [],
            "task_scores": {
                "scores": {"pick": 100, "navigation": 100, "placement": 100, "button": 100},
                "total_score": 100,
                "events": [],
            },
        }],
    }
    score_path = mission_dir / "evaluation-score-report.json"
    score_path.write_text(json.dumps(report))
    execution = {
        "identity": {"run_id": RUN_ID},
        "mission_outcome": mission,
        "result": {"value": {"error": {}, "status": mission}},
    }
    (mission_dir / "execution.json").write_text(json.dumps(execution))
    result = {
        "run_id": RUN_ID,
        "state": "closed",
        "terminal_state": "completed" if ok else "failed",
        "ok": ok,
        "stop_reason": stop_reason,
        "failures": [],
        "plugin_failures": list(plugin_failures),
    }
    result_path = tmp_path / "run-result.json"
    result_path.write_text(json.dumps(result))
    return score_path, result_path


def test_success_requires_core_and_mission_completion(tmp_path):
    score, result = _write_case(tmp_path, completed=True, mission="succeeded", stop_reason="completed", ok=True)
    outcome = finalize_run(score, result)
    report = json.loads(score.read_text())
    assert outcome == {"status": "success"}
    assert report["partial"] is False
    assert report["runs"][0]["outcome"] == outcome
    assert report["runs"][0]["task_scores"]["total_score"] == 100
    assert "评测结论：**成功**" in score.with_suffix(".md").read_text()


def test_model_inference_failure_does_not_erase_physical_score(tmp_path):
    plugin_failure = {
        "instance": "model",
        "plugin_id": "plugin://fastsim/model@0.2.9",
        "phase": "worker",
        "error_type": "ValueError",
        "message": "model returned an invalid action",
        "fatal": True,
        "timeout_seconds": None,
    }
    score, result = _write_case(tmp_path, plugin_failures=[plugin_failure])
    outcome = finalize_run(score, result)
    report = json.loads(score.read_text())
    assert outcome["status"] == "failed"
    assert outcome["failure"]["code"] == "MODEL_INFERENCE_ERROR"
    assert report["runs"][0]["task_scores"]["total_score"] is None
    assert report["runs"][0]["task_scores"]["raw_terminal_total_score"] == 100
    assert report["runs"][0]["task_scores"]["official"] is False
    assert report["runs"][0]["task_scores"]["scores"] == {
        "pick": None, "navigation": None, "placement": None, "button": None
    }
    assert report["partial"] is True
    assert "MODEL_INFERENCE_ERROR" in score.with_suffix(".md").read_text()
    assert "不能视为任务成功" in score.with_suffix(".md").read_text()


def test_model_timeout_is_explicit(tmp_path):
    plugin_failure = {
        "instance": "model",
        "plugin_id": "plugin://fastsim/model@0.2.9",
        "phase": "worker",
        "error_type": "TimeoutError",
        "message": "model inference exceeded its canonical deadline",
        "fatal": True,
        "timeout_seconds": 20.0,
    }
    score, result = _write_case(tmp_path, plugin_failures=[plugin_failure])
    assert finalize_run(score, result)["failure"]["code"] == "MODEL_INFERENCE_TIMEOUT"


def test_duration_failure_names_missing_physical_stages(tmp_path):
    score, result = _write_case(tmp_path)
    outcome = finalize_run(score, result)
    assert outcome["status"] == "failed"
    assert outcome["failure"]["code"] == "RUN_DURATION_EXPIRED"
    assert "pick_mug" in outcome["failure"]["metadata"]["missing_stages"]


def test_controlled_success_shutdown_chunk_is_not_model_failure(tmp_path):
    plugin_failure = {
        "instance": "model",
        "plugin_id": "plugin://fastsim/model@0.2.9",
        "phase": "worker",
        "error_type": "ModelSequentialChunkFailed",
        "message": "control.run_completing: final chunk cancelled",
        "fatal": True,
    }
    score, result = _write_case(
        tmp_path,
        completed=True,
        mission="succeeded",
        stop_reason="completed",
        ok=True,
        plugin_failures=[plugin_failure],
    )
    assert finalize_run(score, result)["status"] == "success"


def test_run_id_mismatch_rejects_cross_run_report(tmp_path):
    score, result = _write_case(tmp_path)
    document = json.loads(result.read_text())
    document["run_id"] = "other-run"
    result.write_text(json.dumps(document))
    with pytest.raises(ValueError, match="run_id mismatch"):
        finalize_run(score, result)


def test_find_score_report_by_execution_identity(tmp_path):
    score, result = _write_case(tmp_path)
    assert find_score_report(Path(result), RUN_ID, tmp_path / "mission-runs") == score


def test_model_failure_before_mission_report_creates_unknown_score_report(tmp_path):
    plugin_failure = {
        "instance": "model",
        "plugin_id": "plugin://fastsim/model@0.2.9",
        "phase": "start",
        "error_type": "ConnectionError",
        "message": "model service unreachable",
        "fatal": True,
    }
    score, result = _write_case(tmp_path, plugin_failures=[plugin_failure])
    score.unlink()
    score.with_name("execution.json").unlink()
    outcome = finalize_run(score, result)
    data = json.loads(score.read_text())
    assert outcome["failure"]["code"] == "MODEL_INFERENCE_ERROR"
    assert data["evidence_available"] is False
    assert data["runs"][0]["task_scores"]["total_score"] is None
    assert all(value is None for value in data["runs"][0]["task_scores"]["scores"].values())
    assert "未知" in score.with_suffix(".md").read_text()



def test_model_timeout_prefers_specific_failure_message(tmp_path):
    plugin_failures = [
        {
            "instance": "model", "plugin_id": "plugin://fastsim/model@0.2.9",
            "phase": "worker", "error_type": "TimeoutError", "message": "",
            "fatal": True, "timeout_seconds": 20.0,
        },
        {
            "instance": "model", "plugin_id": "plugin://fastsim/model@0.2.9",
            "phase": "worker", "error_type": "TimeoutError",
            "message": "model inference exceeded its canonical deadline",
            "fatal": True, "timeout_seconds": 20.0,
        },
    ]
    score, result = _write_case(tmp_path, plugin_failures=plugin_failures)
    outcome = finalize_run(score, result)
    assert outcome["failure"]["message"] == "model inference exceeded its canonical deadline"
    assert "model inference exceeded" in score.with_suffix(".md").read_text()


def test_report_identity_rejects_cross_run_without_execution_artifact(tmp_path):
    score, result = _write_case(tmp_path)
    score.with_name("execution.json").unlink()
    report = json.loads(score.read_text())
    report["run_id"] = "other-run"
    score.write_text(json.dumps(report))
    with pytest.raises(ValueError, match="Mission score report"):
        finalize_run(score, result)


def test_preflight_compile_error_without_run_id_creates_unknown_score_report(tmp_path):
    result_path = tmp_path / "run-result.json"
    result_path.write_text(json.dumps({
        "error_type": "unavailable",
        "message": "application prepare failed: BlueprintCompileError: timeout_s must be positive",
        "ok": False,
    }))
    score_path = tmp_path / "evaluation-score-report.json"
    outcome = finalize_run(score_path, result_path)
    data = json.loads(score_path.read_text())
    assert outcome["failure"]["code"] == "RUN_SETUP_ERROR"
    assert "BlueprintCompileError" in outcome["failure"]["message"]
    assert data["run_id"] is None
    assert data["run_id_available"] is False
    assert data["runs"][0]["task_scores"]["total_score"] is None
    assert data["runs"][0]["task_scores"]["official"] is False
    assert "RUN_SETUP_ERROR" in score_path.with_suffix(".md").read_text()
    assert finalize_run(score_path, result_path)["failure"]["code"] == "RUN_SETUP_ERROR"


def test_copied_run_report_recovers_authoritative_mission_timeout(tmp_path):
    online = tmp_path / "online"
    original_score, original_result = _write_case(online)
    execution_path = original_score.with_name("execution.json")
    execution = json.loads(execution_path.read_text())
    execution["mission_outcome"] = "failed"
    execution["result"]["value"]["error"] = {
        "code": "NODE_TIMEOUT", "message": "node wait_pick exceeded its budget"
    }
    execution_path.write_text(json.dumps(execution))
    run_dir = online / "20260924-test"
    run_dir.mkdir()
    copied_score = run_dir / "evaluation-score-report.json"
    copied_result = run_dir / "run-result.json"
    copied_score.write_text(original_score.read_text())
    copied_result.write_text(original_result.read_text())
    outcome = finalize_run(copied_score, copied_result)
    assert outcome["failure"]["code"] == "TASK_TIMEOUT"
    assert outcome["failure"]["metadata"]["runtime_code"] == "NODE_TIMEOUT"



def test_model_failure_report_links_service_log_without_parsing_it(tmp_path):
    plugin_failure = {
        "instance": "model",
        "plugin_id": "plugin://fastsim/model@0.2.9",
        "phase": "worker",
        "error_type": "ModelServiceError",
        "message": "Model callback raised RuntimeError; inspect model service logs",
        "fatal": True,
    }
    score, result = _write_case(tmp_path, plugin_failures=[plugin_failure])
    (tmp_path / "model-service.log").write_text("private internal details")
    outcome = finalize_run(score, result)
    path = outcome["failure"]["metadata"]["model_service_log"]
    assert path == str((tmp_path / "model-service.log").resolve())
    markdown = score.with_suffix(".md").read_text()
    assert path in markdown
    assert "private internal details" not in markdown


def test_sigterm_before_run_id_creates_interrupted_unknown_score_report(tmp_path):
    result_path = tmp_path / "run-result.json"
    result_path.write_text(json.dumps({
        "ok": False,
        "run_id": None,
        "stop_reason": "interrupted",
        "terminal_state": "unknown",
        "error_type": "SignalExit",
        "message": "runner terminated by SIGTERM",
        "failures": [],
        "plugin_failures": [],
    }))
    score_path = tmp_path / "evaluation-score-report.json"
    outcome = finalize_run(score_path, result_path)
    data = json.loads(score_path.read_text())
    assert outcome["status"] == "failed"
    assert outcome["failure"]["code"] == "RUN_INTERRUPTED"
    assert outcome["failure"]["source"] == "fastsim_run"
    assert data["run_id"] is None
    assert data["run_id_available"] is False
    assert data["runs"][0]["task_scores"]["scores"] == {
        "pick": None, "navigation": None, "placement": None, "button": None
    }
    assert data["runs"][0]["task_scores"]["total_score"] is None
    assert data["runs"][0]["task_scores"]["official"] is False
    assert "RUN_INTERRUPTED" in score_path.with_suffix(".md").read_text()


def test_sigterm_with_known_run_id_is_not_inference_failure(tmp_path):
    score_path, result_path = _write_case(tmp_path, stop_reason="interrupted")
    result = json.loads(result_path.read_text())
    result["terminal_state"] = "unknown"
    result["message"] = "runner terminated by SIGTERM"
    result_path.write_text(json.dumps(result))
    outcome = finalize_run(score_path, result_path)
    assert outcome["failure"]["code"] == "RUN_INTERRUPTED"
    assert outcome["failure"]["metadata"]["missing_stages"]
    assert json.loads(score_path.read_text())["runs"][0]["task_scores"]["total_score"] is None


def test_pdf_core_model_callback_log_attributes_unstructured_failed_run(tmp_path):
    score, result_path = _write_case(tmp_path, stop_reason="failed")
    result = json.loads(result_path.read_text())
    result["structured_failures_available"] = False
    result_path.write_text(json.dumps(result))
    model_log = tmp_path / "model-service.log"
    model_log.write_text(
        "Inference function: fault_policy.py:infer\n"
        "ERROR Model callback failed\n"
        "Traceback (most recent call last):\n"
        "RuntimeError: injected callback error\n"
    )

    outcome = finalize_run(score, result_path)
    report = json.loads(score.read_text())
    assert outcome["failure"]["code"] == "MODEL_INFERENCE_ERROR"
    assert outcome["failure"]["source"] == "fastsim_model_service_log"
    assert outcome["failure"]["metadata"]["model_service_log"] == str(model_log.resolve())
    assert report["runs"][0]["task_scores"]["official"] is False
    assert report["runs"][0]["task_scores"]["total_score"] is None
    assert "MODEL_INFERENCE_ERROR" in score.with_suffix(".md").read_text()


@pytest.mark.parametrize("log_text", [None, "Model callback failed somewhere else\n", "ERROR Different failure\n"])
def test_pdf_core_unstructured_failure_without_callback_evidence_remains_unattributed(tmp_path, log_text):
    score, result_path = _write_case(tmp_path, stop_reason="failed")
    result = json.loads(result_path.read_text())
    result["structured_failures_available"] = False
    result_path.write_text(json.dumps(result))
    if log_text is not None:
        (tmp_path / "model-service.log").write_text(log_text)
    (tmp_path.parent / "model-service.log").write_text("ERROR Model callback failed\n")

    outcome = finalize_run(score, result_path)
    assert outcome["failure"]["code"] == "RUN_FAILURE_UNATTRIBUTED"
    assert outcome["failure"]["source"] == "fastsim_run"


def test_pdf_core_callback_log_does_not_override_success_or_interruption(tmp_path):
    success_dir = tmp_path / "success"
    score, result_path = _write_case(
        success_dir, completed=True, mission="succeeded", stop_reason="completed", ok=True
    )
    result = json.loads(result_path.read_text())
    result["structured_failures_available"] = False
    result_path.write_text(json.dumps(result))
    (success_dir / "model-service.log").write_text("ERROR Model callback failed\n")
    assert finalize_run(score, result_path)["status"] == "success"

    interrupted_dir = tmp_path / "interrupted"
    score, result_path = _write_case(interrupted_dir, stop_reason="interrupted")
    result = json.loads(result_path.read_text())
    result["structured_failures_available"] = False
    result_path.write_text(json.dumps(result))
    (interrupted_dir / "model-service.log").write_text("ERROR Model callback failed\n")
    assert finalize_run(score, result_path)["failure"]["code"] == "RUN_INTERRUPTED"


_RICH_PLUGIN_HEADER = " Plugin               Purpose         Lifecycle   Runtime tasks   Status"
_RICH_STATUS_COLUMN = _RICH_PLUGIN_HEADER.index("Status")
_MODEL_FAILED_PREFIX = " model                serving model   failed          0 runtime"
_MODEL_CLOSED_PREFIX = " model                serving model   closed          0 runtime"
_MISSION_FAILED_PREFIX = " mission_evaluation   executing       failed          0 runtime"


def _rich_failed_status(message, *, prefix=_MODEL_FAILED_PREFIX):
    # Reproduce the historical FastSim Rich table: only the Status column
    # continues on wrapped lines; flattening all columns would mix in text.
    words = message.split()
    first = prefix.ljust(_RICH_STATUS_COLUMN) + "error: " + words[0]
    rest = [" " * _RICH_STATUS_COLUMN + word for word in words[1:]]
    return "\n".join([_RICH_PLUGIN_HEADER, first, *rest, ""])


def _unstructured_pdf_run(tmp_path, *, stop_reason="failed", ok=False):
    score, result_path = _write_case(tmp_path, stop_reason=stop_reason, ok=ok)
    result = json.loads(result_path.read_text())
    result["structured_failures_available"] = False
    result["state"] = "failed" if not ok else "stopped"
    result_path.write_text(json.dumps(result))
    return score, result_path


@pytest.mark.parametrize("message", [
    "model inference exceeded its canonical deadline",
    "model inference response arrived after its canonical deadline",
])
def test_pdf_core_rich_model_failed_canonical_deadline_is_inference_timeout(tmp_path, message):
    score, result_path = _unstructured_pdf_run(tmp_path)
    (tmp_path / "fastsim.log").write_text(
        "FastSim +20.6s failed  sim=0.217s  tick=13\n"
        "Plugin runtime activity | background tasks\n"
        + _rich_failed_status(message)
    )
    outcome = finalize_run(score, result_path)
    report = json.loads(score.read_text())
    assert outcome["failure"]["code"] == "MODEL_INFERENCE_TIMEOUT"
    assert outcome["failure"]["message"] == message
    assert outcome["failure"]["source"] == "fastsim_model_host_log"
    assert outcome["failure"]["metadata"]["fastsim_log"] == str((tmp_path / "fastsim.log").resolve())
    assert report["runs"][0]["task_scores"]["total_score"] is None
    assert report["runs"][0]["task_scores"]["official"] is False
    assert "MODEL_INFERENCE_TIMEOUT" in score.with_suffix(".md").read_text()


@pytest.mark.parametrize("log", [
    # Canonical words in another plugin's failed status are not Model evidence.
    _rich_failed_status("model inference exceeded its canonical deadline", prefix=_MISSION_FAILED_PREFIX),
    # A closed Model row can retain old error text after the Run has stopped.
    _rich_failed_status("model inference exceeded its canonical deadline", prefix=_MODEL_CLOSED_PREFIX),
    # A generic timeout summary cannot identify which plugin or phase failed.
    "FastSim run summary\n│ Failure │ TimeoutError: model inference exceeded its canonical deadline │\n",
    # The timeout phrase in an unrelated model status fragment is insufficient.
    _rich_failed_status("TimeoutError"),
])
def test_pdf_core_timeout_text_without_failed_model_canonical_status_is_unattributed(tmp_path, log):
    score, result_path = _unstructured_pdf_run(tmp_path)
    (tmp_path / "fastsim.log").write_text(log)
    assert finalize_run(score, result_path)["failure"]["code"] == "RUN_FAILURE_UNATTRIBUTED"


def test_pdf_core_other_failed_plugin_or_conflicting_model_status_blocks_timeout(tmp_path):
    score, result_path = _unstructured_pdf_run(tmp_path)
    (tmp_path / "fastsim.log").write_text(
        _rich_failed_status("model inference exceeded its canonical deadline")
        + _rich_failed_status("node wait_pick exceeded its budget", prefix=_MISSION_FAILED_PREFIX)
    )
    assert finalize_run(score, result_path)["failure"]["code"] == "RUN_FAILURE_UNATTRIBUTED"

    # A later Model failed row with a different cause is also ambiguous.
    (tmp_path / "fastsim.log").write_text(
        _rich_failed_status("model inference exceeded its canonical deadline")
        + _rich_failed_status("Model callback raised RuntimeError")
    )
    assert finalize_run(score, result_path)["failure"]["code"] == "RUN_FAILURE_UNATTRIBUTED"


def test_pdf_core_callback_error_and_canonical_timeout_in_same_run_are_ambiguous(tmp_path):
    score, result_path = _unstructured_pdf_run(tmp_path)
    (tmp_path / "fastsim.log").write_text(
        _rich_failed_status("model inference exceeded its canonical deadline")
    )
    (tmp_path / "model-service.log").write_text("ERROR Model callback failed\n")
    outcome = finalize_run(score, result_path)
    assert outcome["failure"]["code"] == "RUN_FAILURE_UNATTRIBUTED"
    assert outcome["failure"]["metadata"]["conflicting_evidence"] == [
        "model_callback_failed", "model_canonical_deadline"
    ]


def test_pdf_core_timeout_does_not_override_mission_timeout_or_run_stop(tmp_path):
    mission_dir = tmp_path / "mission-timeout"
    score, result_path = _unstructured_pdf_run(mission_dir)
    (mission_dir / "fastsim.log").write_text(
        _rich_failed_status("model inference exceeded its canonical deadline")
    )
    execution_path = score.with_name("execution.json")
    execution = json.loads(execution_path.read_text())
    execution["mission_outcome"] = "failed"
    execution["result"]["value"]["error"] = {
        "code": "NODE_TIMEOUT", "message": "node wait_pick exceeded its budget"
    }
    execution_path.write_text(json.dumps(execution))
    assert finalize_run(score, result_path)["failure"]["code"] == "TASK_TIMEOUT"

    interrupted_dir = tmp_path / "interrupted"
    score, result_path = _unstructured_pdf_run(interrupted_dir, stop_reason="interrupted")
    (interrupted_dir / "fastsim.log").write_text(
        _rich_failed_status("model inference exceeded its canonical deadline")
    )
    assert finalize_run(score, result_path)["failure"]["code"] == "RUN_INTERRUPTED"

    duration_dir = tmp_path / "duration"
    score, result_path = _unstructured_pdf_run(duration_dir, stop_reason="duration")
    (duration_dir / "fastsim.log").write_text(
        _rich_failed_status("model inference exceeded its canonical deadline")
    )
    assert finalize_run(score, result_path)["failure"]["code"] == "RUN_DURATION_EXPIRED"


def test_pdf_core_timeout_log_from_another_run_and_missing_run_id_are_not_attributed(tmp_path):
    score, result_path = _unstructured_pdf_run(tmp_path / "current")
    (tmp_path / "fastsim.log").write_text(
        _rich_failed_status("model inference exceeded its canonical deadline")
    )
    assert finalize_run(score, result_path)["failure"]["code"] == "RUN_FAILURE_UNATTRIBUTED"

    preflight = tmp_path / "preflight"
    preflight.mkdir()
    preflight_result = preflight / "run-result.json"
    preflight_result.write_text(json.dumps({"ok": False, "message": "Run failed before ID was issued"}))
    (preflight / "fastsim.log").write_text(
        _rich_failed_status("model inference exceeded its canonical deadline")
    )
    outcome = finalize_run(preflight / "evaluation-score-report.json", preflight_result)
    assert outcome["failure"]["code"] == "RUN_SETUP_ERROR"


def test_pdf_core_canonical_model_text_cannot_override_conflicting_mission_or_core_state(tmp_path):
    mission_dir = tmp_path / "mission-control-error"
    score, result_path = _unstructured_pdf_run(mission_dir)
    (mission_dir / "fastsim.log").write_text(
        _rich_failed_status("model inference exceeded its canonical deadline")
    )
    execution_path = score.with_name("execution.json")
    execution = json.loads(execution_path.read_text())
    execution["mission_outcome"] = "failed"
    execution["result"]["value"]["error"] = {
        "code": "CONTROL_REJECTED", "message": "control ticket was rejected"
    }
    execution_path.write_text(json.dumps(execution))
    assert finalize_run(score, result_path)["failure"]["code"] == "RUN_FAILURE_UNATTRIBUTED"

    core_dir = tmp_path / "stopped-with-failure"
    score, result_path = _unstructured_pdf_run(core_dir)
    (core_dir / "fastsim.log").write_text(
        _rich_failed_status("model inference exceeded its canonical deadline")
    )
    result = json.loads(result_path.read_text())
    result["state"] = "stopped"
    result_path.write_text(json.dumps(result))
    assert finalize_run(score, result_path)["failure"]["code"] == "RUN_FAILURE_UNATTRIBUTED"
