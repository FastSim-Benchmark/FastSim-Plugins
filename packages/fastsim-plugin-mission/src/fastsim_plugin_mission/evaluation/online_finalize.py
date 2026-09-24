"""Finalize an isolated online 1e Run, including a missing terminal JSON result.

The FastSim Run process may exit before writing its --json result. Preserve that
raw output and only recover a Run ID from a unique model request identity or
an explicit pipeline-provided ID after checking available evidence. Mission
remains the sole owner of physical stage and score evaluation.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import signal
import tempfile
from pathlib import Path

from .finalize_run import finalize_run, find_score_report


def _observed_run_ids(request_log: Path) -> set[str]:
    if not request_log.is_file():
        return set()
    ids: set[str] = set()
    with request_log.open(encoding="utf-8") as stream:
        for line in stream:
            try:
                item = json.loads(line)
            except json.JSONDecodeError:
                # An interrupted process can leave an unfinished final line.
                continue
            if isinstance(item, dict):
                run_id = item.get("run_id")
                if isinstance(run_id, str) and run_id:
                    ids.add(run_id)
    return ids


def recover_unique_run_id(request_log: Path) -> str | None:
    """Return an observed Run ID only when the request log contains exactly one."""
    ids = _observed_run_ids(request_log)
    return next(iter(ids)) if len(ids) == 1 else None


def _valid_result(document: object) -> bool:
    if not isinstance(document, dict) or type(document.get("ok")) is not bool:
        return False
    run_id = document.get("run_id")
    if run_id is None:
        return not document["ok"] and bool(document.get("message"))
    return (
        isinstance(run_id, str) and bool(run_id)
        and isinstance(document.get("stop_reason"), str)
        and isinstance(document.get("terminal_state"), str)
        and isinstance(document.get("failures"), list)
        and isinstance(document.get("plugin_failures"), list)
    )


def _read_result(path: Path, request_log: Path, *, supplied_run_id: str | None = None) -> dict | None:
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
    except (FileNotFoundError, UnicodeDecodeError, json.JSONDecodeError):
        return None
    documented_run_id = document.get("run_id") if isinstance(document, dict) else None
    observed_ids = _observed_run_ids(request_log)
    if documented_run_id is not None and observed_ids and observed_ids != {documented_run_id}:
        raise ValueError("FastSim result run_id disagrees with model request identities")
    if supplied_run_id is not None and documented_run_id is not None and documented_run_id != supplied_run_id:
        raise ValueError("explicit run_id disagrees with FastSim result run_id")
    resolved_run_id = supplied_run_id or documented_run_id or (
        next(iter(observed_ids)) if len(observed_ids) == 1 else None
    )
    if _valid_result(document):
        # The pinned Core also emits a short error envelope when a running
        # plugin fails during shutdown. A verified explicit ID or observed
        # model request identifies the Run despite that short envelope.
        if documented_run_id is None and resolved_run_id is not None:
            return {
                **document,
                "run_id": resolved_run_id,
                "stop_reason": "failed",
                "terminal_state": "unknown",
                "failures": [],
                "plugin_failures": [],
                "result_schema": "fastsim-cli-pdf-baseline",
                "structured_failures_available": False,
            }
        return document
    # PDF-pinned FastSim Core emits a smaller CLI result. Keep the original
    # JSON, recover identity only from an explicit ID or this Run's requests, and
    # never invent detailed plugin failures that Core did not expose.
    if not isinstance(document, dict) or type(document.get("ok")) is not bool:
        return None
    if type(document.get("interrupted")) is not bool:
        return None
    state = document.get("state")
    terminal = document.get("terminal_state")
    if not isinstance(state, str) or not isinstance(terminal, str):
        return None
    if resolved_run_id is None:
        return None
    if document["interrupted"]:
        stop_reason = "interrupted"
    elif not document["ok"]:
        stop_reason = "failed"
    elif state in {"stopped", "closed"}:
        stop_reason = "completed"
    else:
        stop_reason = "duration"
    return {
        **document,
        "run_id": resolved_run_id,
        "stop_reason": stop_reason,
        "failures": [],
        "plugin_failures": [],
        "result_schema": "fastsim-cli-pdf-baseline",
        "structured_failures_available": False,
    }


def _write_json(path: Path, document: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        "w", encoding="utf-8", dir=path.parent, prefix=path.name + ".", delete=False
    ) as stream:
        temporary = Path(stream.name)
        try:
            json.dump(document, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        except BaseException:
            temporary.unlink(missing_ok=True)
            raise
    os.replace(temporary, path)


def _signal_name(exit_status: int) -> str | None:
    signum = -exit_status if exit_status < 0 else exit_status - 128
    if signum <= 0:
        return None
    try:
        return signal.Signals(signum).name
    except ValueError:
        return None


def _preserve_raw(path: Path) -> None:
    raw_path = path.with_name("run-result.raw.json")
    if path.is_file() and not raw_path.exists():
        shutil.copy2(path, raw_path)


def _process_failure_result(
    run_dir: Path, exit_status: int, *, startup_error: str | None = None,
    known_run_id: str | None = None, conflicting_success: bool = False,
) -> dict:
    run_id = known_run_id or recover_unique_run_id(run_dir / "model-requests.jsonl")
    signal_name = _signal_name(exit_status)
    interrupted = signal_name is not None and startup_error is None
    if startup_error is not None:
        message = f"Online Run could not start: {startup_error}"
        error_type = "StartupError"
    elif signal_name is not None:
        message = (
            f"FastSim process exited with status {exit_status} ({signal_name}) "
            + (
                "despite reporting success in terminal JSON"
                if conflicting_success else "before a terminal result was produced"
            )
        )
        error_type = "SignalExit"
    else:
        message = (
            f"FastSim process exited with status {exit_status} "
            + (
                "despite reporting success in terminal JSON"
                if conflicting_success else "before a valid terminal JSON result was produced"
            )
        )
        error_type = "ProcessExit" if exit_status else "ProcessProtocolError"
    result = {
        "ok": False,
        "run_id": run_id,
        "stop_reason": "interrupted" if interrupted else "failed",
        "terminal_state": "unknown",
        "error_type": error_type,
        "message": message,
        "failures": [],
        "plugin_failures": [],
    }
    if run_id is not None and not interrupted:
        result["failures"] = [{
            "operation": "fastsim.process",
            "error_type": error_type,
            "message": message,
            "fatal": True,
        }]
    return result


def complete_online_run(
    run_dir: Path,
    exit_status: int,
    *,
    startup_error: str | None = None,
    run_id: str | None = None,
    mission_root: Path | None = None,
) -> dict:
    """Write authoritative run-local evaluation artifacts and return outcome."""
    run_dir = Path(run_dir)
    if not run_dir.is_dir():
        raise NotADirectoryError(run_dir)
    if run_id is not None and (not isinstance(run_id, str) or not run_id.strip()):
        raise ValueError("explicit run_id must be nonempty text")
    request_log = run_dir / "model-requests.jsonl"
    observed_ids = _observed_run_ids(request_log)
    if run_id is not None and observed_ids and observed_ids != {run_id}:
        raise ValueError("explicit run_id disagrees with model request identities")
    result_path = run_dir / "run-result.json"
    local_score = run_dir / "evaluation-score-report.json"
    if run_id is not None and local_score.is_file():
        local_report = json.loads(local_score.read_text(encoding="utf-8"))
        report_run_id = local_report.get("run_id")
        if report_run_id is not None and report_run_id != run_id:
            raise ValueError("explicit run_id disagrees with local Mission report run_id")
    result = _read_result(result_path, request_log, supplied_run_id=run_id)
    if startup_error is not None and result is not None:
        raise ValueError("startup_error cannot override an existing FastSim result")
    if result is not None and result.get("result_schema") == "fastsim-cli-pdf-baseline":
        _preserve_raw(result_path)
        _write_json(result_path, result)
    if result is None or (exit_status != 0 and result["ok"]):
        _preserve_raw(result_path)
        result = _process_failure_result(
            run_dir, exit_status, startup_error=startup_error,
            known_run_id=result.get("run_id") if result is not None else run_id,
            conflicting_success=result is not None and result["ok"],
        )
        _write_json(result_path, result)
    resolved_run_id = result.get("run_id")
    if local_score.is_file() and resolved_run_id is not None:
        local_report = json.loads(local_score.read_text(encoding="utf-8"))
        report_run_id = local_report.get("run_id")
        if report_run_id is not None and report_run_id != resolved_run_id:
            raise ValueError("run_id mismatch between explicit Run identity and local Mission report")
    score_path = (
        find_score_report(result_path, resolved_run_id, mission_root)
        if resolved_run_id is not None else local_score
    )
    outcome = finalize_run(score_path, result_path)
    local_markdown = run_dir / "evaluation-score-report.md"
    if score_path.resolve() != local_score.resolve():
        shutil.copy2(score_path, local_score)
        shutil.copy2(score_path.with_suffix(".md"), local_markdown)
    return outcome


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--exit-status", required=True, type=int, help="FastSim shell exit status")
    parser.add_argument("--startup-error", help="failure before FastSim Run started")
    parser.add_argument("--run-id", help="authoritative Run ID supplied by the pipeline")
    parser.add_argument("--mission-root", type=Path, help="directory containing Mission execution reports")
    args = parser.parse_args(argv)
    outcome = complete_online_run(
        args.run_dir, args.exit_status, startup_error=args.startup_error,
        run_id=args.run_id, mission_root=args.mission_root,
    )
    failure = outcome.get("failure")
    detail = f" ({failure['code']})" if failure else ""
    print(f"Evaluation outcome: {outcome['status']}{detail}")
    print(f"Evaluation report: {args.run_dir / 'evaluation-score-report.md'}")
    return 0 if outcome["status"] == "success" else 3


if __name__ == "__main__":
    raise SystemExit(main())
