"""Action report finalization must not turn Run failures into success."""

import json

from fastsim_plugin_mission.evaluation.online_finalize import _finalize_action_report


def _write_action(tmp_path, *, complete=True):
    root = tmp_path / "mission-runs" / "run-1"
    root.mkdir(parents=True)
    path = root / "action-evaluation.json"
    path.write_text(
        json.dumps(
            {
                "run_id": "run-1",
                "complete": complete,
                "total_score": 100 if complete else None,
                "observed_average": 100,
                "coverage": {"scored": 1, "eligible": 1},
                "failure": None,
                "actions": {
                    "a": {
                        "action_type": "pick",
                        "status": "completed",
                        "score": 100,
                        "reason": None,
                    }
                },
            }
        ),
        encoding="utf-8",
    )
    return path


def test_action_finalizer_accepts_complete_physical_report(tmp_path):
    path = _write_action(tmp_path)
    run_dir = tmp_path / "online"
    run_dir.mkdir()
    result = {"run_id": "run-1", "ok": True, "failures": [], "plugin_failures": []}
    outcome = _finalize_action_report(path, run_dir, result)
    assert outcome["status"] == "success"
    assert json.loads((run_dir / "evaluation-score-report.json").read_text())["total_score"] == 100


def test_action_finalizer_preserves_score_but_invalidates_full_total_on_model_error(tmp_path):
    path = _write_action(tmp_path)
    run_dir = tmp_path / "online"
    run_dir.mkdir()
    result = {
        "run_id": "run-1",
        "ok": False,
        "failures": [],
        "plugin_failures": [
            {"fatal": True, "instance": "model", "message": "model inference exceeded its canonical deadline"}
        ],
    }
    outcome = _finalize_action_report(path, run_dir, result)
    assert outcome["status"] == "failed"
    assert outcome["failure"]["code"] == "MODEL_INFERENCE_TIMEOUT"
    report = json.loads((run_dir / "evaluation-score-report.json").read_text())
    assert report["total_score"] is None
    assert report["observed_average"] == 100
    assert report["actions"]["a"]["score"] == 100


def test_action_finalizer_keeps_incomplete_run_incomplete(tmp_path):
    path = _write_action(tmp_path, complete=False)
    run_dir = tmp_path / "online"
    run_dir.mkdir()
    result = {"run_id": "run-1", "ok": True, "failures": [], "plugin_failures": []}
    outcome = _finalize_action_report(path, run_dir, result)
    assert outcome["status"] == "failed"
    assert outcome["failure"]["code"] == "REQUIRED_ACTIONS_INCOMPLETE"


def test_action_finalizer_classifies_invalid_model_output_without_blame_on_simulator(tmp_path):
    path = _write_action(tmp_path)
    run_dir = tmp_path / "online"
    run_dir.mkdir()
    result = {
        "run_id": "run-1",
        "ok": False,
        "failures": [],
        "plugin_failures": [{"fatal": True, "instance": "model", "message": "invalid action output shape"}],
    }
    outcome = _finalize_action_report(path, run_dir, result)
    assert outcome["failure"]["code"] == "MODEL_INVALID_ACTION"


def test_action_finalizer_does_not_blame_model_for_unknown_core_failure(tmp_path):
    path = _write_action(tmp_path)
    run_dir = tmp_path / "online"
    run_dir.mkdir()
    result = {"run_id": "run-1", "ok": False, "failures": [], "plugin_failures": []}
    outcome = _finalize_action_report(path, run_dir, result)
    assert outcome["failure"]["code"] == "RUN_FAILED_UNATTRIBUTED"
