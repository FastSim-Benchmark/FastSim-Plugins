"""Reconcile Mission's physical scores with the structured FastSim Run result.

This runs after FastSim Run closes. It never guesses a model failure from
missing stages or a cancelled control chunk. A structured fatal Model Host
failure, or an explicit callback failure in this Run's model-service.log when
the PDF Core cannot provide structured failures, can establish that cause.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import tempfile
from pathlib import Path

from .task_scores import TASKS, render_score_report

_STAGE_KEYS = ("pick_mug", "carry_to_machine", "place_on_tray", "approach_button", "press_button")
_CANONICAL_MODEL_TIMEOUTS = frozenset({
    "model inference exceeded its canonical deadline",
    "model inference response arrived after its canonical deadline",
})
_ANSI_CONTROL = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")


def _empty_report() -> dict:
    """A model failure can occur before Mission receives any scene evidence."""
    return {
        "mode": "online_scene_query",
        "partial": True,
        "evidence_available": False,
        "physical_grasp_assist": {"enabled": False},
        "runs": [{
            "mission_status": "not_started",
            "full_chain": dict.fromkeys(_STAGE_KEYS, "unobserved"),
            "events": [],
            "series": [],
            "task_scores": {
                "scores": dict.fromkeys(TASKS),
                "total_score": None,
                "method": "unweighted_arithmetic_mean",
                "complete": False,
                "evidence_complete": False,
                "events": [],
            },
        }],
    }


def _failure(code: str, message: str, source: str, *, metadata: dict | None = None) -> dict:
    failure = {"code": code, "message": message, "source": source}
    if metadata:
        failure["metadata"] = metadata
    return {"status": "failed", "failure": failure}


def _missing_stages(run: dict) -> list[str]:
    return [name for name, state in run["full_chain"].items() if state not in {"completed", "skipped"}]


def _benign_shutdown_failure(failure: dict) -> bool:
    return "control.run_completing" in str(failure.get("message", ""))


def _fatal_model_failure(result: dict) -> dict | None:
    candidates = []
    for failure in result["plugin_failures"]:
        plugin_id = str(failure.get("plugin_id", ""))
        instance = str(failure.get("instance", ""))
        if not failure.get("fatal") or not (plugin_id.startswith("plugin://fastsim/model@") or instance == "model"):
            continue
        # A normal Run completion can cancel an in-flight final model chunk.
        # Do not turn that shutdown signal into a failed model evaluation.
        if not _benign_shutdown_failure(failure):
            candidates.append(failure)
    return max(candidates, key=lambda item: len(str(item.get("message", ""))), default=None)


def _model_callback_failed_in_log(run_result_path: Path) -> bool:
    """Require the model service's own callback error in this Run directory."""
    try:
        with run_result_path.with_name("model-service.log").open(encoding="utf-8", errors="replace") as log:
            return any(line.strip() == "ERROR Model callback failed" for line in log)
    except OSError:
        return False


def _rich_failed_plugin_statuses(run_result_path: Path) -> list[tuple[str, str]]:
    """Read only failed plugin rows from this Run's Rich progress tables.

    Rich folds the Status column across physical lines. Extract that column
    using the table header; flattening the entire log would mix in Purpose and
    Runtime tasks text, and a generic ``TimeoutError`` is not model evidence.
    """
    failures: list[tuple[str, str]] = []
    log_path = run_result_path.with_name("fastsim.log")
    try:
        stream = log_path.open(encoding="utf-8", errors="replace")
    except OSError:
        return failures
    with stream:
        columns: tuple[int, int, int, int, int] | None = None
        current_instance: str | None = None
        current_failed = False
        status_parts: list[str] = []

        def finish_row() -> None:
            if current_instance is not None and current_failed:
                status = " ".join(" ".join(status_parts).split())
                failures.append((current_instance, status))

        for raw_line in stream:
            line = _ANSI_CONTROL.sub("", raw_line).expandtabs(8).rstrip("\r\n")
            if all(label in line for label in ("Plugin", "Purpose", "Lifecycle", "Runtime tasks", "Status")):
                finish_row()
                columns = tuple(line.index(label) for label in (
                    "Plugin", "Purpose", "Lifecycle", "Runtime tasks", "Status"
                ))
                current_instance = None
                current_failed = False
                status_parts = []
                continue
            if columns is None:
                continue
            if not line.strip():
                finish_row()
                columns = None
                current_instance = None
                current_failed = False
                status_parts = []
                continue
            if line.lstrip().startswith("─"):
                continue
            plugin_col, purpose_col, lifecycle_col, tasks_col, status_col = columns
            instance = line[plugin_col:purpose_col].strip()
            if instance:
                finish_row()
                lifecycle = line[lifecycle_col:tasks_col].strip()
                if lifecycle not in {"started", "running", "degraded", "failed", "stopped", "closed"}:
                    columns = None
                    current_instance = None
                    current_failed = False
                    status_parts = []
                    continue
                current_instance = instance
                current_failed = lifecycle == "failed"
                status_parts = [line[status_col:].strip()]
            elif current_instance is not None:
                status_parts.append(line[status_col:].strip())
        finish_row()
    return failures


def _canonical_model_timeout_in_log(run_result_path: Path) -> str | None:
    statuses = _rich_failed_plugin_statuses(run_result_path)
    if any(instance != "model" for instance, _ in statuses):
        return None
    model_statuses = [status for instance, status in statuses if instance == "model"]
    if not model_statuses or any(not status.startswith("error: ") for status in model_statuses):
        return None
    model_details = {status.removeprefix("error: ") for status in model_statuses}
    if len(model_details) != 1:
        return None
    detail = next(iter(model_details))
    return detail if detail in _CANONICAL_MODEL_TIMEOUTS else None


def _classify(report: dict, result: dict, execution: dict | None, run_result_path: Path) -> dict:
    run = report["runs"][0]
    missing = _missing_stages(run)
    mission_outcome = None if execution is None else execution.get("mission_outcome")
    execution_error = (
        {} if execution is None else execution.get("result", {}).get("value", {}).get("error", {})
    )
    mission_code = str(execution_error.get("code", ""))
    mission_message = str(execution_error.get("message", ""))
    stop_reason = result["stop_reason"]

    model_failure = _fatal_model_failure(result)
    if model_failure is not None:
        error_type = str(model_failure.get("error_type", ""))
        message = str(model_failure.get("message", ""))[:1024]
        is_timeout = (
            "Timeout" in error_type or "timeout" in error_type.lower()
            or model_failure.get("timeout_seconds") is not None
            or "inference exceeded" in message.lower()
        )
        return _failure(
            "MODEL_INFERENCE_TIMEOUT" if is_timeout else "MODEL_INFERENCE_ERROR",
            message or f"Model Host failed with {error_type or 'an unknown error'}",
            "fastsim_model_host",
            metadata={
                "plugin_id": model_failure.get("plugin_id"),
                "instance": model_failure.get("instance"),
                "phase": model_failure.get("phase"),
                "error_type": error_type,
                "timeout_seconds": model_failure.get("timeout_seconds"),
                "missing_stages": missing,
            },
        )

    if mission_code in {"MISSION_TIMEOUT", "NODE_TIMEOUT"}:
        return _failure(
            "TASK_TIMEOUT",
            mission_message or "Mission's stage wait exceeded its time budget",
            "mission_blueprint",
            metadata={"runtime_code": mission_code, "missing_stages": missing},
        )

    if stop_reason == "duration" and missing:
        return _failure(
            "RUN_DURATION_EXPIRED",
            "FastSim Run reached its duration limit before all physical stages completed",
            "fastsim_run",
            metadata={"missing_stages": missing, "terminal_state": result["terminal_state"]},
        )

    fatal = next(
        (item for item in result["plugin_failures"] if item.get("fatal") and not _benign_shutdown_failure(item)),
        None,
    )
    if fatal is None:
        fatal = next((item for item in result["failures"] if item.get("fatal")), None)
    if fatal is not None:
        operation = str(fatal.get("operation", fatal.get("phase", "")))
        code = "CONTROL_ERROR" if "control" in operation.lower() else "MISSION_FAILED"
        return _failure(
            code,
            str(fatal.get("message", "") or fatal.get("error_type", "") or "FastSim Run failed")[:1024],
            "fastsim_run",
            metadata={"operation": operation, "error_type": fatal.get("error_type"), "missing_stages": missing},
        )

    if stop_reason == "interrupted":
        return _failure(
            "RUN_INTERRUPTED",
            str(result.get("message") or "FastSim Run was interrupted before evaluation completed")[:1024],
            "fastsim_run",
            metadata={"terminal_state": result["terminal_state"], "missing_stages": missing},
        )

    if not result["ok"] and result.get("structured_failures_available") is False:
        metadata = {
            "stop_reason": stop_reason,
            "terminal_state": result["terminal_state"],
            "missing_stages": missing,
        }
        callback_failed = _model_callback_failed_in_log(run_result_path)
        canonical_timeout = _canonical_model_timeout_in_log(run_result_path)
        mission_conflict = mission_code not in {"", "EXECUTION_ERROR"} or (
            mission_code == "EXECUTION_ERROR" and "PluginServiceRevokedError" not in mission_message
        )
        timeout_eligible = (
            stop_reason == "failed"
            and result.get("state") not in {"stopped", "closed"}
            and not mission_conflict
        )
        if callback_failed and canonical_timeout is not None:
            metadata["conflicting_evidence"] = ["model_callback_failed", "model_canonical_deadline"]
        elif callback_failed:
            metadata["model_service_log"] = str(run_result_path.with_name("model-service.log").resolve())
            return _failure(
                "MODEL_INFERENCE_ERROR",
                "Model service recorded a callback failure; PDF Core did not expose plugin failure details",
                "fastsim_model_service_log",
                metadata=metadata,
            )
        elif canonical_timeout is not None and timeout_eligible:
            metadata["fastsim_log"] = str(run_result_path.with_name("fastsim.log").resolve())
            return _failure(
                "MODEL_INFERENCE_TIMEOUT",
                canonical_timeout,
                "fastsim_model_host_log",
                metadata=metadata,
            )
        return _failure(
            "RUN_FAILURE_UNATTRIBUTED",
            "FastSim Run failed; this PDF Core version does not expose structured plugin failure details",
            "fastsim_run",
            metadata=metadata,
        )

    if mission_outcome == "failed":
        code = "EVALUATION_ERROR" if mission_code.startswith(("EVALUATION_", "STAGE_")) else "MISSION_FAILED"
        return _failure(
            code,
            mission_message or "Mission execution failed",
            "mission_blueprint",
            metadata={"runtime_code": mission_code, "missing_stages": missing},
        )

    if not result["ok"]:
        return _failure(
            "MISSION_FAILED",
            "FastSim Run did not complete successfully; no more specific fatal cause was recorded",
            "fastsim_run",
            metadata={
                "stop_reason": stop_reason,
                "terminal_state": result["terminal_state"],
                "missing_stages": missing,
            },
        )

    if report.get("evidence_available") is False:
        return _failure(
            "EVALUATION_ERROR",
            "Mission score report was not produced; no physical stage evidence is available",
            "mission_stage_observer",
            metadata={"missing_stages": missing},
        )

    if missing:
        return {
            "status": "incomplete",
            "failure": {
                "code": "STAGES_INCOMPLETE",
                "message": "required physical stage boundaries were not all observed",
                "source": "mission_stage_observer",
                "metadata": {"missing_stages": missing},
            },
        }

    if mission_outcome != "succeeded":
        return {
            "status": "incomplete",
            "failure": {
                "code": "MISSION_STATUS_UNKNOWN" if mission_outcome is None else "MISSION_CANCELLED",
                "message": "Mission success was not confirmed",
                "source": "mission_blueprint",
                "metadata": {"mission_outcome": mission_outcome},
            },
        }
    return {"status": "success"}


def _normalize_score_for_outcome(run: dict, outcome: dict) -> None:
    scores = run["task_scores"]
    if outcome["status"] == "success":
        scores["official"] = scores.get("total_score") is not None
        scores.setdefault("observed_total_score", scores.get("total_score"))
        return
    # Older Mission reports finalized every remaining task at shutdown, even
    # when the model failed before any real attempt. Keep the old numbers for
    # audit, but publish only scores backed by an observed task boundary.
    scores.setdefault("raw_terminal_scores", dict(scores["scores"]))
    scores.setdefault("raw_terminal_total_score", scores.get("total_score"))
    terminal_stages = {
        "pick": "pick_mug",
        "navigation": "carry_to_machine",
        "placement": "place_on_tray",
        "button": "press_button",
    }
    states = run["full_chain"]
    events = [
        event for event in scores["events"]
        if not event.get("final") or states.get(terminal_stages.get(event.get("task"))) == "completed"
    ]
    observed = {key: None for key in TASKS}
    for event in events:
        if event.get("task") in observed:
            observed[event["task"]] = event.get("score")
    scores["events"] = events
    scores["scores"] = observed
    known = [value for value in observed.values() if value is not None]
    scores["observed_total_score"] = sum(known) / len(known) if known else None
    scores["total_score"] = None
    scores["official"] = False
    scores["complete"] = False
    scores["evidence_complete"] = len(known) == len(TASKS)


def _atomic_write(path: Path, data: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        "w", encoding="utf-8", dir=path.parent, prefix=path.name + ".", delete=False
    ) as stream:
        temp = Path(stream.name)
        try:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        except BaseException:
            temp.unlink(missing_ok=True)
            raise
    os.replace(temp, path)


def find_score_report(run_result_path: Path, run_id: str, mission_root: Path | None = None) -> Path:
    root = mission_root or (run_result_path.parent.parent / "mission-runs")
    matches = []
    for execution_path in root.glob("*/execution.json"):
        execution = json.loads(execution_path.read_text(encoding="utf-8"))
        if execution.get("identity", {}).get("run_id") == run_id:
            report = execution_path.with_name("evaluation-score-report.json")
            if report.is_file():
                matches.append(report)
    if len(matches) > 1:
        raise ValueError(f"expected one Mission score report for run_id {run_id}, found {len(matches)}")
    return matches[0] if matches else run_result_path.with_name("evaluation-score-report.json")


def finalize_run(score_report_path: Path, run_result_path: Path) -> dict:
    score_report_path = Path(score_report_path)
    run_result_path = Path(run_result_path)
    report_exists = score_report_path.is_file()
    report = json.loads(score_report_path.read_text(encoding="utf-8")) if report_exists else _empty_report()
    result = json.loads(run_result_path.read_text(encoding="utf-8"))
    if not isinstance(report.get("runs"), list) or len(report["runs"]) != 1:
        raise ValueError("expected one Mission run in score report")
    if type(result.get("ok")) is not bool:
        raise ValueError("run result must include a boolean ok")
    run_id = result.get("run_id")
    preflight = run_id is None
    if preflight:
        # A compile/prepare error can occur before FastSim creates a run ID.
        # Only a new placeholder may be built; never overwrite a real Mission report.
        existing_placeholder = (
            report_exists and report.get("run_id_available") is False
            and report.get("evidence_available") is False
            and report.get("outcome", {}).get("failure", {}).get("code") in {"RUN_SETUP_ERROR", "RUN_INTERRUPTED"}
        )
        if (report_exists and not existing_placeholder) or result["ok"] or not result.get("message"):
            raise ValueError("preflight failure requires no Mission report, ok=false and an error message")
        interrupted = result.get("stop_reason") == "interrupted"
        outcome = _failure(
            "RUN_INTERRUPTED" if interrupted else "RUN_SETUP_ERROR",
            str(result["message"])[:1024],
            "fastsim_run" if interrupted else "fastsim_run_preflight",
            metadata={"error_type": result.get("error_type")},
        )
    else:
        if not isinstance(run_id, str) or not run_id:
            raise ValueError("run result must include a nonempty run_id")
        if not isinstance(result.get("plugin_failures"), list) or not isinstance(result.get("failures"), list):
            raise ValueError("run result must include plugin_failures and failures arrays")
        if not isinstance(result.get("terminal_state"), str) or not isinstance(result.get("stop_reason"), str):
            raise ValueError("run result must include terminal_state and stop_reason")
        execution_path = score_report_path.with_name("execution.json")
        if not execution_path.is_file():
            # The launcher copies a finalized score report into its own run
            # directory; resolve the original Mission execution by true run ID.
            authored_report = find_score_report(run_result_path, run_id)
            candidate = authored_report.with_name("execution.json")
            if candidate.is_file():
                execution_path = candidate
        execution = json.loads(execution_path.read_text(encoding="utf-8")) if execution_path.is_file() else None
        if execution is not None and execution.get("identity", {}).get("run_id") != run_id:
            raise ValueError("run_id mismatch between Mission execution and FastSim Run result")
        if report.get("run_id") is not None and report["run_id"] != run_id:
            raise ValueError("run_id mismatch between Mission score report and FastSim Run result")
        outcome = _classify(report, result, execution, run_result_path)
    report["run_id"] = run_id
    report["run_id_available"] = not preflight
    if outcome["status"] == "failed" and (
        outcome["failure"]["code"].startswith("MODEL_INFERENCE_")
        or outcome["failure"]["code"] == "RUN_FAILURE_UNATTRIBUTED"
    ):
        model_log = run_result_path.with_name("model-service.log")
        if model_log.is_file():
            outcome["failure"].setdefault("metadata", {})["model_service_log"] = str(model_log.resolve())
        run_log = run_result_path.with_name("fastsim.log")
        if run_log.is_file():
            outcome["failure"].setdefault("metadata", {})["fastsim_log"] = str(run_log.resolve())
    run = report["runs"][0]
    report["outcome"] = outcome
    report["partial"] = outcome["status"] != "success"
    report["run_result"] = {
        "run_id": run_id,
        "run_id_available": not preflight,
        "terminal_state": result.get("terminal_state"),
        "stop_reason": result.get("stop_reason"),
        "ok": result["ok"],
        "structured_failures_available": result.get("structured_failures_available", True),
    }
    run["outcome"] = outcome
    run["mission_status"] = outcome["status"]
    _normalize_score_for_outcome(run, outcome)

    mission_labels = {"success": "全部状态点完成", "failed": "运行失败", "incomplete": "评测未完成"}
    markdown = render_score_report(
        run["task_scores"],
        source="online Mission run",
        config="stage_recognition.task_scoring",
        mission_status=mission_labels[outcome["status"]],
        outcome=outcome,
    )
    if report.get("physical_grasp_assist", {}).get("enabled"):
        markdown += (
            "\n\n## 仿真抓取辅助\n\n"
            "本次启用了实时状态触发的杯子物理附着/释放辅助。"
            "这是仿真交互机制, 不是模型输出或评测判据;"
            "具体触发状态和命令见评分 JSON 的 physical_grasp_assist 字段。\n"
        )
    _atomic_write(score_report_path, json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    _atomic_write(score_report_path.with_suffix(".md"), markdown)
    return outcome


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path, help="score report and run result, or run result alone")
    parser.add_argument("--mission-root", type=Path, help="root for locating a Mission score report by run_id")
    args = parser.parse_args(argv)
    if len(args.paths) == 2:
        score_report_path, run_result_path = args.paths
    elif len(args.paths) == 1:
        (run_result_path,) = args.paths
        result = json.loads(run_result_path.read_text(encoding="utf-8"))
        score_report_path = (
            find_score_report(run_result_path, result["run_id"], args.mission_root)
            if result.get("run_id") else run_result_path.with_name("evaluation-score-report.json")
        )
    else:
        parser.error("expected <score-report.json> <run-result.json> or <run-result.json>")
    print(json.dumps(finalize_run(score_report_path, run_result_path), ensure_ascii=False))


if __name__ == "__main__":
    main()
