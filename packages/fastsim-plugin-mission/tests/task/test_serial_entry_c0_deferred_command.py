"""A C0 retry restores only owned, never-submitted entry control history.

The toy robot and production execution/path/tracker are real. Scripted task
reasons isolate classification; their original geometry checks still run first.
No fixture supplies native SDK receipts or physical recovery evidence.
"""

from copy import deepcopy
from dataclasses import replace

import pytest
from tests.task import test_serial_entry_deferred_command as fixtures

from fastsim_plugin_mission.task.motions.door_execution import _UnsubmittedDoorEntryCommand
from fastsim_plugin_mission.task.motions.feedback_joint_tracker import _FeedbackAdmissionBudgetExhausted

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
parking_prepared = fixtures.parking_prepared
entry_prepared = fixtures.entry_prepared
unapplied = fixtures.unapplied

PREFIX = "serial whole-body transfer command rejected: "
RESERVE, CAP = PREFIX+"entry_steady_drive_reserve", PREFIX+"entry_drive_geometry_step"


@pytest.fixture
def c0_case(unapplied, monkeypatch):
    execution, policy, _, fresh, transaction, _ = unapplied
    deferred = fixtures.validate(unapplied)
    execution._restore_deferred_entry_command(
        deferred, fresh, execution.robot.positions(transaction.previous_command_q),
    )
    # The existing fixture suppresses native geometric stage transitions.
    # Invoke the real timed follower at this unit boundary, without new IK/QP.
    def update(state, _secondary, current, _axis, _hinge, _delta, **kwargs):
        policy._release_search_positions = dict(kwargs.get("measured_positions", state.positions))
        policy._check_measured_transfer_hold(state)
        policy.last_time = state.timestamp
        policy._follow(state, state.obstacles)
        return current, (), state.obstacles

    monkeypatch.setattr(policy, "update", update)
    execution._transfer_limits = {kind: dict.fromkeys(execution.robot.independent, value)
                                 for kind, value in (("velocity", 1.), ("acceleration", 10.), ("jerk", 100.))}
    state = replace(fresh, timestamp=fresh.timestamp+execution.config.dt)
    return execution, policy, state


def scripted(c0_case, monkeypatch, reasons=None, error=None):
    execution, policy, state = c0_case
    original = policy._transfer_command_failure
    sequence = [CAP, None, *[RESERVE]*8] if reasons is None else reasons
    inspected = []

    def checked(*args, **kwargs):
        reason = original(*args, **kwargs)
        # These synthetic candidates must have no original hard failure.
        assert reason in (None, CAP, RESERVE)
        inspected.append(args[2].copy())
        if error is not None:
            raise error
        return sequence[len(inspected)-1] if len(inspected) <= len(sequence) else reason

    monkeypatch.setattr(policy, "_transfer_command_failure", checked)
    return execution.step(state), inspected


def test_real_c0_records_ten_actual_checks_and_restores_only_unsent_history(c0_case, monkeypatch):
    execution, policy, state = c0_case
    path, tracker = policy.transfer_path, execution._transfer_tracker
    old_index, old_progress, old_best = path.index, policy.last_progress, policy.best_error
    old_nominal, old_command = tracker.reference_q.copy(), tracker.command_q.copy()
    old_anchor = (policy.reference_world*policy.hold).homogeneous.copy()
    result, inspected = scripted(c0_case, monkeypatch)
    assert isinstance(result, _UnsubmittedDoorEntryCommand) and not execution.closed
    assert result.origin == "C0" and result.diagnostics["never_submitted"] is True
    assert "sdk_zero_applied" not in result.diagnostics
    assert len(inspected) == 10
    attempts = result.diagnostics["feedback_guard_attempts"]
    assert [row["reason"] for row in attempts] == [CAP, None, *[RESERVE]*8]
    assert all(row["returned"] is True and len(row["candidate_model_q"]) == execution.robot.model.nq
               for row in attempts)
    np.testing.assert_array_equal(tracker.command_q, old_command)
    assert execution._failed_preflight_diagnostics is None
    observation = policy.last_time, path._last_timestamp, path._waiting_since
    token = result.transaction
    execution._restore_deferred_entry_command(result, state, execution.robot.positions(token.previous_command_q))
    assert execution._entry_transaction is execution._prepared_command is None
    assert policy.transfer_path is path and path.index == old_index
    assert (policy.last_progress, policy.best_error) == (old_progress, old_best)
    assert (policy.last_time, path._last_timestamp, path._waiting_since) == observation
    assert policy._entry_deferred_deadline_s == result.phase_deadline_s
    np.testing.assert_array_equal(tracker.reference_q, old_nominal)
    np.testing.assert_array_equal(tracker.command_q, old_command)
    np.testing.assert_array_equal((policy.reference_world*policy.hold).homogeneous, old_anchor)
    with pytest.raises(RuntimeError, match="original transaction"):
        execution._restore_deferred_entry_command(result, state, execution.robot.positions(token.previous_command_q))


@pytest.mark.parametrize("mutation", ["same_text_runtime", "typed_subclass", "error_count", "error_reason",
                                    "receipt_count", "missing_q", "missing_positions", "returned_false",
                                    "zero_rejected", "full_hard", "half_hard", "unknown", "invalid_metric",
                                    "phase", "missing_transaction", "foreign_path"])
def test_classifier_requires_exact_owned_typed_exhaustion_and_complete_receipts(c0_case, monkeypatch, mutation):
    execution, policy, _ = c0_case
    result, _ = scripted(c0_case, monkeypatch)
    attempts = deepcopy(result.diagnostics["feedback_guard_attempts"])
    error = _FeedbackAdmissionBudgetExhausted(RESERVE)
    assert execution._can_defer_unsubmitted_entry(error, attempts)
    if mutation == "same_text_runtime":
        error = RuntimeError(str(error))
    elif mutation == "typed_subclass":
        class ForeignBudget(_FeedbackAdmissionBudgetExhausted):
            pass
        error = ForeignBudget(RESERVE)
    elif mutation == "error_count":
        error.admission_attempts = 9
    elif mutation == "error_reason":
        error = _FeedbackAdmissionBudgetExhausted(CAP)
    elif mutation == "receipt_count":
        attempts.pop()
    elif mutation == "missing_q":
        attempts[0].pop("candidate_model_q")
    elif mutation == "missing_positions":
        attempts[0].pop("candidate_model_positions")
    elif mutation == "returned_false":
        attempts[1]["returned"] = False
    elif mutation == "zero_rejected":
        attempts[1]["reason"] = RESERVE
    elif mutation == "full_hard":
        attempts[0]["reason"] = PREFIX+"joint_limit"
    elif mutation == "half_hard":
        attempts[5]["reason"] = PREFIX+"strict_tool_scene_clearance"
    elif mutation == "unknown":
        attempts[5]["reason"] = "unknown guard"
    elif mutation == "invalid_metric":
        attempts[0]["reason"] = PREFIX+"invalid_entry_drive_geometry_step"
    elif mutation == "phase":
        policy.phase = "withdraw"
    elif mutation == "missing_transaction":
        execution._entry_transaction = None
    else:
        execution._entry_transaction = replace(execution._entry_transaction, path=object())
    assert not execution._can_defer_unsubmitted_entry(error, attempts)


@pytest.mark.parametrize("reason", [PREFIX+"scene_collision", PREFIX+"joint_limit",
                                  PREFIX+"held_position_mismatch", "unknown guard"])
def test_an_original_guard_refusal_stays_fatal_and_closes(c0_case, monkeypatch, reason):
    execution, _, _ = c0_case
    with pytest.raises(RuntimeError):
        scripted(c0_case, monkeypatch, [CAP, None, reason, *[RESERVE]*7])
    assert execution.closed


def test_guard_exception_with_the_budget_message_keeps_its_identity(c0_case, monkeypatch):
    execution, _, _ = c0_case
    failure = RuntimeError(str(_FeedbackAdmissionBudgetExhausted(RESERVE)))
    with pytest.raises(RuntimeError) as caught:
        scripted(c0_case, monkeypatch, error=failure)
    assert caught.value is failure and execution.closed


def test_repeated_c0_deferrals_do_not_refresh_the_original_deadline(c0_case, monkeypatch):
    execution, policy, state = c0_case
    first, _ = scripted(c0_case, monkeypatch)
    execution._restore_deferred_entry_command(
        first, state, execution.robot.positions(first.transaction.previous_command_q),
    )
    clock, deadline = policy.last_progress, first.phase_deadline_s
    monkeypatch.setattr(policy, "_transfer_command_failure",
                        fixtures.SerialDoorHandoff._transfer_command_failure.__get__(policy))
    # Use the same command-assembly adapter with a later true observation.
    def update(observed, _secondary, current, _axis, _hinge, _delta, **kwargs):
        policy._release_search_positions = dict(observed.positions)
        policy.last_time = observed.timestamp
        policy._follow(observed, observed.obstacles)
        return current, (), observed.obstacles
    monkeypatch.setattr(policy, "update", update)
    later = replace(state, timestamp=state.timestamp+execution.config.dt)
    second, _ = scripted((execution, policy, later), monkeypatch)
    assert second.phase_deadline_s == deadline
    execution._restore_deferred_entry_command(
        second, later, execution.robot.positions(second.transaction.previous_command_q),
    )
    assert policy.last_progress == clock and policy._entry_deferred_deadline_s == deadline
    expired = replace(later, timestamp=deadline+.001)
    with pytest.raises(RuntimeError, match="original progress deadline"):
        execution.step(expired)
    assert execution.closed
