"""Mission retains Core completion admission without claiming terminal success."""

from __future__ import annotations

import json
from types import SimpleNamespace

from fastsim.api.recording import RunCompletionOutcome, RunCompletionReceipt

from fastsim_plugin_mission.plugin import MissionPlugin

from .test_fastsim_contract import _binding, _Lifecycle, plugin_factory


def _prepared_plugin(tmp_path, lifecycle: _Lifecycle) -> MissionPlugin:
    plugin = plugin_factory().create(_binding())
    plugin._run_id = "run-mission"
    plugin._plan_digest = "a" * 64
    plugin._blueprint_directory = tmp_path
    plugin._lifecycle = lifecycle
    return plugin


def test_winning_completion_admission_is_saved_with_run_identity(tmp_path) -> None:
    lifecycle = _Lifecycle()
    plugin = _prepared_plugin(tmp_path, lifecycle)
    plugin._request_run_completion(
        outcome=RunCompletionOutcome.SUCCEEDED,
        reason_code="MISSION_COMPLETED",
        summary={"observed_stages": 5},
    )
    path = tmp_path / "mission-completion-receipt.json"
    document = json.loads(path.read_text())
    assert document["run_id"] == "run-mission"
    assert document["plan_digest"] == "a" * 64
    assert document["request"] == {
        "request_id": "mission:mission-terminal",
        "outcome": "succeeded",
        "reason_code": "MISSION_COMPLETED",
    }
    assert document["receipt"]["schema"] == "fastsim-run-completion-receipt/1"
    assert document["receipt"]["won"] is True
    assert document["winner"]["requester_instance"] == "mission"
    assert document["verification"]["core_final_outcome_verified"] is False
    assert document["verification"]["recording_integrity_verified"] is False
    assert plugin._completion_receipt_error is None
    plugin._request_run_completion(
        outcome=RunCompletionOutcome.FAILED,
        reason_code="MISSION_FAILED",
        summary={},
    )
    assert len(lifecycle.requests) == 1
    assert json.loads(path.read_text()) == document


def test_losing_completion_admission_does_not_claim_mission_won(tmp_path) -> None:
    class EarlierWinner(_Lifecycle):
        @property
        def snapshot(self):
            return SimpleNamespace(
                run_id="run-mission", plan_digest="a" * 64,
                winning_request={
                    "request_id": "model:terminal",
                    "requester_instance": "model",
                    "completion_sequence": 1,
                    "outcome": "failed",
                    "reason_code": "MODEL_FAILED",
                },
            )

        def request_completion(self, request):
            self.requests.append(request)
            return RunCompletionReceipt(request.request_id, "mission", 2, False, "model", 1)

    plugin = _prepared_plugin(tmp_path, EarlierWinner())
    plugin._request_run_completion(
        outcome=RunCompletionOutcome.SUCCEEDED,
        reason_code="MISSION_COMPLETED",
        summary={},
    )
    document = json.loads((tmp_path / "mission-completion-receipt.json").read_text())
    assert document["receipt"]["won"] is False
    assert document["winner"]["requester_instance"] == "model"
    assert document["winner"]["outcome"] == "failed"
    assert document["verification"]["core_final_outcome_verified"] is False


def test_mismatched_run_identity_cannot_create_verified_receipt(tmp_path) -> None:
    class WrongRun(_Lifecycle):
        @property
        def snapshot(self):
            original = super().snapshot
            return SimpleNamespace(
                run_id="another-run", plan_digest=original.plan_digest,
                winning_request=original.winning_request,
            )

    lifecycle = WrongRun()
    plugin = _prepared_plugin(tmp_path, lifecycle)
    plugin._request_run_completion(
        outcome=RunCompletionOutcome.SUCCEEDED,
        reason_code="MISSION_COMPLETED",
        summary={},
    )
    assert len(lifecycle.requests) == 1
    assert plugin._completion_requested is True
    assert "different Run identity" in plugin._completion_receipt_error
    assert not (tmp_path / "mission-completion-receipt.json").exists()
