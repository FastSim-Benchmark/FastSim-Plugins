"""Retained quiet retries preserve one candidate and every original C1 guard."""

from dataclasses import replace

import pytest
from tests.task import test_serial_entry_deferred_command as entry
from tests.task import test_serial_grasp_drive_preparation as grasp
from tests.task import test_serial_prepared_command as base
from tests.task import test_serial_reference_window as windows

from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

np = base.np
prepared = base.prepared
controller = base.controller
scene = base.scene
release_scene = base.release_scene
serial_scene = base.serial_scene
shared_carrier_scene = base.shared_carrier_scene
preparing = grasp.preparing
unapplied = entry.unapplied


def moving(observed, *, timestamp=None):
    return replace(observed, timestamp=observed.timestamp+.1 if timestamp is None else timestamp, obstacles=(
        replace(observed.obstacles[0], angular_velocity=np.array([0., 0., 1.])), *observed.obstacles[1:],
    ))


def test_quiet_only_result_preserves_original_preparation_and_history(prepared):
    execution, policy, observed, command, _, calls, count = prepared
    owner = execution._prepared_command
    mappings = execution._prepared_revalidation_positions()
    history = base.history(policy)
    previous_command = execution.command_q.copy()
    diagnostics = dict(execution.diagnostics)
    for timestamp in (.2, .3):
        pause = base.revalidate(execution, moving(observed, timestamp=timestamp))
        assert type(pause).__name__ == "_DeferredDoorQuietCommand"
        assert pause.prepared is owner and pause.command.positions == command.positions
        assert pause.timestamp == timestamp
        assert pause.phase_deadline_s == min(owner.phase_deadline_s, owner.timestamp+max(5., 100*execution.config.dt))
        assert execution._prepared_command is owner and execution._prepared_revalidation_positions() == mappings
        assert base.history(policy) == history and len(calls) == count
        np.testing.assert_array_equal(execution.command_q, previous_command)
        assert execution.diagnostics == diagnostics
    fresh = base.revalidate(execution, replace(observed, timestamp=.4))
    assert fresh.positions == command.positions and fresh.phase == command.phase
    assert execution._prepared_command is owner and base.history(policy) == history


@pytest.mark.parametrize("failure", [
    "angle", "carrier", "waiting", "scene", "limits", "unapplied", "phase", "tracking",
])
def test_quiet_never_hides_other_fresh_rejection_or_renews_original_deadlines(prepared, failure):
    execution, policy, observed, _, _, calls, count = prepared
    state = moving(observed)
    original = execution._prepared_command
    if failure == "angle":
        state = replace(state, measured_angle=state.measured_angle+2*original.angular_room)
    elif failure in {"carrier", "waiting", "limits"}:
        name, delta = {"carrier": ("carrier_x", .0021), "waiting": ("left_x", .0021),
                       "limits": ("right_x", 100.)}[failure]
        state = replace(state, positions={**state.positions, name: state.positions[name]+delta})
    elif failure == "scene":
        execution.robot.update(execution.robot.configuration(state.positions))
        blocker = base.Obstacle("quiet-c1-blocker", base.coal.Sphere(.002), execution.robot.pose(policy.push.frame))
        state = replace(state, obstacles=(*state.obstacles, blocker))
    elif failure == "unapplied":
        state = replace(state, timestamp=original.timestamp+max(5., 100*execution.config.dt)+.001)
    else:
        execution._prepared_command = replace(original, **{
            "phase_deadline_s" if failure == "phase" else "tracking_deadline_s": state.timestamp-.001,
        })
    before = base.history(policy)
    previous = execution.command_q.copy()
    with pytest.raises((RuntimeError, ValueError)):
        base.revalidate(execution, state)
    assert execution._prepared_command is None and base.history(policy) == before and len(calls) == count
    np.testing.assert_array_equal(execution.command_q, previous)


def test_quiet_pause_cannot_extend_deadline_when_no_phase_progress_anchor_exists(prepared):
    execution, _, observed, _, _, _, _ = prepared
    execution._prepared_command = replace(execution._prepared_command, phase_deadline_s=None)
    first = base.revalidate(execution, moving(observed))
    later = base.revalidate(execution, moving(observed, timestamp=first.timestamp+1.))
    assert first.phase_deadline_s == later.phase_deadline_s == observed.timestamp+max(5., 100*execution.config.dt)


# Reuse real production full-reference/window fixtures; synthetic ACK calls in
# these unit tests are not native application evidence.
windowed = windows.windowed
entering = windows.entering
entry_prepared = windows.entry_prepared
parking_prepared = windows.parking_prepared


def test_quiet_window_preserves_pending_preview_tracker_cursor_until_real_ack(windowed):
    execution, policy, state, _ = windowed
    policy.phase, policy.withdrawal_strategy, policy.retreat_complete = "withdraw", "whole_body", False
    command = execution.step(state)
    assert command.reference_window is not None
    owner, pending = execution._prepared_command, execution._reference_window_transaction
    path, tracker = policy.transfer_path, execution._transfer_tracker
    original = (path.index, path._last_timestamp, path._last_advance, path._waiting_since,
                policy.last_progress, tracker.command_q.copy(), tracker.reference_q.copy(), execution.command_q.copy())
    for timestamp in (state.timestamp+.1, state.timestamp+.2):
        pause = windows.revalidate(execution, moving(state, timestamp=timestamp))
        assert type(pause).__name__ == "_DeferredDoorQuietCommand" and pause.prepared is owner
        assert execution._reference_window_transaction is pending
        assert path._reference_window_pending is pending.path_preview
        assert tracker._window_proposal is pending.tracker_proposal
        assert (path.index, path._last_timestamp, path._last_advance,
                path._waiting_since, policy.last_progress) == original[:5]
        for actual, expected in zip(
            (tracker.command_q, tracker.reference_q, execution.command_q), original[5:], strict=True,
        ):
            np.testing.assert_array_equal(actual, expected)
    fresh = windows.revalidate(execution, replace(state, timestamp=state.timestamp+.3))
    assert fresh.reference_window == command.reference_window
    assert execution._reference_window_transaction is pending
    execution._acknowledge_reference_window()
    assert execution._reference_window_transaction is None and execution._prepared_command is owner
    np.testing.assert_array_equal(path.current_q, pending.path_preview.target_q)
    with pytest.raises(RuntimeError, match="lost its owner"):
        execution._acknowledge_reference_window()


def test_zero_window_restore_still_rejects_quiet_failure_before_any_restore(windowed):
    execution, policy, state, _ = windowed
    policy.phase, policy.withdrawal_strategy, policy.retreat_complete = "withdraw", "whole_body", False
    execution.step(state)
    pending = execution._reference_window_transaction
    previous = execution._prepared_revalidation_positions()[2]
    before = policy.transfer_path.index, execution._transfer_tracker.command_q.copy()
    with pytest.raises(RuntimeError, match="fresh door motion exceeds its quiet budget"):
        execution._restore_unapplied_reference_window(moving(state), previous)
    assert execution._reference_window_transaction is pending and policy.transfer_path.index == before[0]
    np.testing.assert_array_equal(execution._transfer_tracker.command_q, before[1])


def test_quiet_plus_real_entry_reserve_rejection_is_fatal_without_restore(unapplied):
    execution, policy, _, fresh, transaction, _ = unapplied
    path, tracker = transaction.path, transaction.tracker
    before = path.index, tracker.command_q.copy(), execution.command_q.copy(), policy.last_progress
    with pytest.raises(RuntimeError, match="quiet and entry reserve budgets both failed"):
        base.revalidate(execution, moving(fresh))
    assert execution._entry_transaction is transaction and path.index == before[0]
    assert policy.last_progress == before[3]
    np.testing.assert_array_equal(tracker.command_q, before[1])
    np.testing.assert_array_equal(execution.command_q, before[2])


@pytest.mark.parametrize("phase", ["settle", "release"])
def test_grasp_drive_readiness_is_never_refreshed_by_retained_quiet_capture(preparing, monkeypatch, phase):
    execution, policy, _ = preparing
    observed = grasp.stable_window(preparing)
    raw = execution.robot.configuration(observed.positions)
    candidate = grasp.q_with(execution, observed, right_x=observed.positions["right_x"]+.0002)
    candidate = execution._prepare_grasp_drive_command(observed, candidate, candidate, observed.obstacles)
    policy.phase = phase
    policy._grasp_drive_release_transition = phase == "release"
    policy.region_point = observed.world_from_model.act(observed.obstacles[0].pose.translation)
    policy.certified_angle = policy.stationary_angle = observed.measured_angle
    command = WholeBodyCommand(execution.robot.positions(candidate), False, observed.measured_angle,
                               .1, 0., None, phase=phase)
    execution.command_q = candidate.copy()
    execution._remember_prepared_command(observed, command, candidate, raw, raw,
                                         observed.obstacles, policy._body_holds(observed.positions))
    owner = execution._prepared_command
    window = policy._grasp_drive_window
    before = (window, window.samples, policy.grasp_drive_ready, policy.grasp_drive_ready_observed_s,
              policy.grasp_drive_bias_observed_s, base.history(policy))
    monkeypatch.setattr(policy, "_observe_grasp_drive", lambda *args: pytest.fail("C1 cannot observe readiness"))
    monkeypatch.setattr(policy, "update", lambda *args, **kwargs: pytest.fail("C1 cannot advance policy"))
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("C1 cannot solve"))
    monkeypatch.setattr(execution.solver, "reset", lambda **kwargs: pytest.fail("C1 cannot reset"))
    for timestamp in (observed.timestamp+.1, observed.timestamp+.2):
        fresh = moving(observed, timestamp=timestamp)
        pause = base.revalidate(execution, fresh)
        assert type(pause).__name__ == "_DeferredDoorQuietCommand" and pause.prepared is owner
        assert (policy._grasp_drive_window, window.samples, policy.grasp_drive_ready,
                policy.grasp_drive_ready_observed_s, policy.grasp_drive_bias_observed_s, base.history(policy)) == before
        grasp.assert_raw_fk(execution, fresh)
