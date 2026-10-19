"""Whole windows are proposals from one observation, never synthetic feedback.

Real toy RobotModel and production geometry guards are used here. ACK calls
are explicit synthetic host authority; these tests are not SDK/physics proof.
"""

from dataclasses import replace
from fractions import Fraction
from itertools import pairwise

import pytest
from tests.task import test_feedback_joint_tracker as feedback
from tests.task import test_serial_entry_full_reference_c1 as full_reference
from tests.task import test_serial_execution_guard_receipt as serial

from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker
from fastsim_plugin_mission.task.motions.reference_window import (
    _interpolate_reference_window,
    _ReferenceWindowConfiguration,
)
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyReferenceFrame, WholeBodyReferenceWindow

np = serial.np
pin = feedback.pin
setup = feedback.setup
scene = serial.scene
release_scene = serial.release_scene
serial_scene = serial.serial_scene
shared_carrier_scene = serial.shared_carrier_scene
controller = serial.controller
parking_prepared = serial.parking_prepared
entry_prepared = serial.entry_prepared
entering = serial.entering


@pytest.fixture
def windowed(entering):
    execution, policy, state, calls = entering
    started_at = execution.started_at
    execution.started_at = None
    execution._enable_entry_command_transactions()
    execution._enable_reference_windows(frame_period_s=execution.config.dt/5, max_window_s=execution.config.dt)
    execution.started_at = started_at
    raw = execution.robot.configuration(state.positions)
    goal = policy.transfer_path.configurations[-1]
    # A two-point already certified grid makes the pending cursor observable;
    # it does not bypass any fresh raw/full/strict transfer guard below.
    path = policy.transfer_path
    path.configurations = (raw.copy(), goal.copy())
    path.sample_count, path.index = 1, 0
    path._current_q = raw.copy()
    path._full_reference_q = None
    path._reference_period_s = execution.config.dt
    path._dt = execution.config.dt
    return execution, policy, state, calls


def revalidate(execution, state, window=None):
    candidate, nominal, previous = execution._prepared_revalidation_positions()
    return execution._revalidate_prepared_command(
        state, candidate_positions=candidate, reference_positions=nominal, previous_positions=previous,
        reference_window=execution._prepared_command.command.reference_window if window is None else window,
    )


@pytest.mark.parametrize("period,maximum", [(0., .1), (.2, .1), (.02, .11), (True, .1)])
def test_invalid_physical_window_timing_is_explicit(period, maximum):
    with pytest.raises(ValueError):
        _ReferenceWindowConfiguration.create(period, maximum, .1)


def test_210hz_seven_tick_intervals_preserve_the_admitted_exact_endpoint(setup):
    robot, _, _ = setup
    period = float(Fraction(3, 210))
    horizon = float(Fraction(21, 210))
    assert 7*period < horizon
    configuration = _ReferenceWindowConfiguration.create(period, horizon, .1)
    assert configuration.intervals == 7 and configuration.duration_s == horizon
    raw = feedback.q_at(robot)
    samples = _interpolate_reference_window(robot, raw, raw, configuration)
    assert len(samples) == 8 and samples[-1][0] == horizon
    assert tuple(time for time, _ in samples) == tuple(index/7*horizon for index in range(8))


def test_nondividing_period_is_not_extended_to_the_reference_horizon():
    configuration = _ReferenceWindowConfiguration.create(.03, .1, .1)
    assert configuration.intervals == 3 and configuration.duration_s == .09
    assert configuration.duration_s < .1


@pytest.mark.parametrize("period,horizon,count,duration", [
    (1/150, .1, 15, .1), (.001, .1, 15, .015), (.025, .1, 4, .1),
])
def test_frame_count_and_duration_stay_within_the_original_limits(period, horizon, count, duration):
    configuration = _ReferenceWindowConfiguration.create(period, horizon, .1)
    assert configuration.intervals == count and configuration.duration_s <= horizon
    assert configuration.intervals+1 <= 16
    assert configuration.duration_s == duration


def test_interpolation_is_short_arc_and_never_changes_true_endpoints(setup):
    robot, _, _ = setup
    before = feedback.q_at(robot, yaw=3.14)
    after = feedback.q_at(robot, yaw=-3.14, slide=.006)
    config = _ReferenceWindowConfiguration.create(.01, .05, .05)
    samples = _interpolate_reference_window(robot, before, after, config)
    assert len(samples) == 6 and samples[0][0] == 0. and samples[-1][0] == .05
    np.testing.assert_array_equal(samples[0][1], before)
    np.testing.assert_array_equal(samples[-1][1], after)
    assert all(not q.flags.writeable for _, q in samples)
    increments = [pin.difference(robot.model, first[1], second[1])
                  for first, second in pairwise(samples)]
    assert max(np.max(np.abs(delta)) for delta in increments) < .002


def test_feedback_stage_preserves_unconsumed_reference_until_complete_ack(setup):
    robot, config, limits = setup
    raw = feedback.q_at(robot)
    tracker = FeedbackJointTracker(robot, config, limits, raw, raw)
    tracker._enable_reference_remainder()
    checkpoint = tracker._command_checkpoint()
    candidate = tracker.step(feedback.q_at(robot, slide=.006), raw, {}, feedback.RecordingPlanner(robot), ())
    proposal = tracker._stage_reference_window(checkpoint)
    np.testing.assert_array_equal(tracker.command_q, raw)
    np.testing.assert_array_equal(tracker.reference_q, raw)
    np.testing.assert_array_equal(tracker._consumed_reference_q, raw)
    for operation in (lambda: tracker._command_checkpoint(),
                      lambda: tracker._restore_unapplied_command(checkpoint),
                      lambda: tracker._acknowledge_command_checkpoint(checkpoint),
                      lambda: tracker.step(raw, raw, {}, feedback.RecordingPlanner(robot), ())):
        with pytest.raises((RuntimeError, ValueError)):
            operation()
    tracker._commit_reference_window(proposal)
    np.testing.assert_array_equal(tracker.command_q, candidate)
    assert tracker._unapplied_checkpoint is None
    with pytest.raises(ValueError):
        tracker._commit_reference_window(proposal)


def test_feedback_zero_application_restore_keeps_original_debt_and_fk(setup):
    robot, config, limits = setup
    raw = feedback.q_at(robot, slide=.2)
    previous = feedback.q_at(robot, slide=.21)
    tracker = FeedbackJointTracker(robot, config, limits, previous, raw)
    tracker._enable_reference_remainder()
    checkpoint = tracker._command_checkpoint()
    tracker.step(feedback.q_at(robot, slide=.206), raw, {}, feedback.RecordingPlanner(robot), ())
    proposal = tracker._stage_reference_window(checkpoint)
    before_pose = robot.pose("wrist").homogeneous.copy()
    tracker._restore_reference_window(proposal)
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, raw)
    np.testing.assert_array_equal(tracker._consumed_reference_q, raw)
    np.testing.assert_array_equal(robot.pose("wrist").homogeneous, before_pose)


def test_c0_window_does_not_commit_cursor_feedback_or_actuator_reference(windowed):
    execution, policy, state, calls = windowed
    path = policy.transfer_path
    before = execution.command_q.copy(), path.current_q.copy(), path.index, policy.last_progress
    command = execution.step(state)
    window = command.reference_window
    assert window is not None and len(window.frames) == 6 and not command.done
    assert command.positions == window.frames[-1].positions
    np.testing.assert_array_equal(execution.command_q, before[0])
    np.testing.assert_array_equal(path.current_q, before[1])
    np.testing.assert_array_equal(execution._transfer_tracker.command_q, before[0])
    assert path.index == before[2] and policy.last_progress == before[3]
    assert path._last_timestamp == state.timestamp
    assert all(result is None for _, _, _, result in calls)
    assert len(calls) >= len(window.frames)
    for first, second in pairwise(window.frames):
        a, b = (execution.robot.configuration(frame.positions) for frame in (first, second))
        assert policy.planner.geometry_deviation(a, b) <= execution.config.alignment_tolerance_m
    with pytest.raises(RuntimeError, match="actual application"):
        execution.step(replace(state, timestamp=state.timestamp+execution.config.dt))


def test_complete_ack_commits_once_for_both_feedback_and_nominal_cursor(windowed):
    execution, policy, state, _ = windowed
    command = execution.step(state)
    pending = execution._reference_window_transaction
    execution._acknowledge_reference_window()
    np.testing.assert_array_equal(execution.command_q, pending.candidate_q)
    np.testing.assert_array_equal(policy.transfer_path.current_q, pending.path_preview.target_q)
    np.testing.assert_array_equal(execution._transfer_tracker.command_q, pending.candidate_q)
    assert policy.transfer_path.index == pending.path_preview.index_after
    assert command.positions == execution.robot.positions(pending.candidate_q)
    assert execution._reference_window_transaction is None
    with pytest.raises(RuntimeError, match="lost its owner"):
        execution._acknowledge_reference_window()


def test_legacy_ack_cannot_consume_or_silently_accept_a_pending_window(windowed):
    execution, policy, state, _ = windowed
    execution.step(state)
    pending = execution._reference_window_transaction
    old_current = policy.transfer_path.current_q.copy()
    with pytest.raises(RuntimeError, match="dedicated acknowledgment"):
        execution._acknowledge_entry_command()
    assert execution._reference_window_transaction is pending
    np.testing.assert_array_equal(policy.transfer_path.current_q, old_current)
    execution._acknowledge_reference_window()
    assert execution._reference_window_transaction is None
    np.testing.assert_array_equal(policy.transfer_path.current_q, pending.path_preview.target_q)


def test_certified_withdraw_window_uses_real_guards_and_commits_only_complete_ack(windowed):
    execution, policy, state, calls = windowed
    policy.phase, policy.withdrawal_strategy, policy.retreat_complete = "withdraw", "whole_body", False
    before = policy.transfer_path.current_q.copy(), execution.command_q.copy(), policy.last_progress
    command = execution.step(state)
    assert command.reference_window is not None and command.phase == "withdraw"
    assert calls and all(result is None for _, _, _, result in calls)
    np.testing.assert_array_equal(policy.transfer_path.current_q, before[0])
    np.testing.assert_array_equal(execution.command_q, before[1])
    assert policy.last_progress == before[2] and not policy.transfer_path.complete
    pending = execution._reference_window_transaction
    execution._acknowledge_reference_window()
    np.testing.assert_array_equal(policy.transfer_path.current_q, pending.path_preview.target_q)
    assert policy._reference_window_preview is None and not policy.transfer_path.complete


def test_withdraw_reuses_only_the_same_capture_nominal_subcheck_and_c1_is_fresh(windowed, monkeypatch):
    execution, policy, state, _ = windowed
    policy.phase, policy.withdrawal_strategy, policy.retreat_complete = "withdraw", "whole_body", False
    original = SerialDoorHandoff._transfer_nominal_failure
    checked = []

    def inspected(active, *args, **kwargs):
        checked.append(args[1].copy())
        return original(active, *args, **kwargs)

    monkeypatch.setattr(SerialDoorHandoff, "_transfer_nominal_failure", inspected)
    command = execution.step(state)
    assert command.reference_window is not None
    # The independent complete-target check supplies the identical nominal
    # proof. Candidate-specific drive/raw/chord guards still run on each frame.
    assert len(checked) == 1 and execution.diagnostics["transfer_nominal_guard_checks"] == 0
    assert execution.diagnostics["transfer_nominal_guard_reuses"] >= len(command.reference_window.frames)
    assert execution.diagnostics["transfer_guard_reused"] is False
    before = len(checked)
    result = revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert result.reference_window is not None
    assert len(checked)-before >= len(command.reference_window.frames)
    assert "transfer_nominal_guard_reuses" not in execution.diagnostics


def test_withdraw_changed_nominal_function_cannot_inherit_the_first_success(windowed, monkeypatch):
    execution, policy, state, _ = windowed
    policy.phase, policy.withdrawal_strategy, policy.retreat_complete = "withdraw", "whole_body", False
    original = SerialDoorHandoff._transfer_nominal_failure
    calls = []

    def changed(active, *args, **kwargs):
        calls.append("rejected")
        return "changed_withdraw_nominal_guard"

    def first(active, *args, **kwargs):
        calls.append("original")
        result = original(active, *args, **kwargs)
        assert result is None
        monkeypatch.setattr(SerialDoorHandoff, "_transfer_nominal_failure", changed)
        return result

    monkeypatch.setattr(SerialDoorHandoff, "_transfer_nominal_failure", first)
    previous = execution.command_q.copy()
    progress = policy.last_progress
    with pytest.raises(RuntimeError, match="changed_withdraw_nominal_guard"):
        execution.step(state)
    assert calls[0] == "original" and "rejected" in calls and execution.closed
    np.testing.assert_array_equal(execution.command_q, previous)
    assert policy.last_progress == progress


def test_old_nonwindow_withdraw_does_not_gain_nominal_receipt_reuse(windowed, monkeypatch):
    execution, policy, state, _ = windowed
    policy.phase, policy.withdrawal_strategy, policy.retreat_complete = "withdraw", "whole_body", False
    execution._reference_window_configuration = policy._reference_window_configuration = None
    original = SerialDoorHandoff._transfer_nominal_failure
    checked = []

    def inspected(active, *args, **kwargs):
        checked.append(True)
        return original(active, *args, **kwargs)

    monkeypatch.setattr(SerialDoorHandoff, "_transfer_nominal_failure", inspected)
    command = execution.step(state)
    assert command.reference_window is None and command.phase == "withdraw"
    assert execution.diagnostics["transfer_nominal_guard_reuses"] == 0
    assert len(checked) >= 1


def test_withdraw_measured_completion_starts_parking_instead_of_skipping_handshake(windowed, monkeypatch):
    execution, policy, state, _ = windowed
    policy.phase, policy.withdrawal_strategy, policy.retreat_complete = "withdraw", "whole_body", False
    command = execution.step(state)
    execution._acknowledge_reference_window()
    monkeypatch.setattr(policy, "_observe_parking", SerialDoorHandoff._observe_parking.__get__(policy))
    actual = dict(command.positions)
    fresh = replace(state, positions=actual, timestamp=state.timestamp+execution.config.dt)
    policy._release_search_positions = actual
    policy._issued_positions = dict(actual)  # Explicit synthetic successful host input.
    result = policy._follow(fresh, fresh.obstacles)
    assert result and policy.transfer_path.complete and policy._parking_pending
    assert policy._parking_window_samples == 1 and policy.waypoints
    assert policy._reference_window_preview is None
    assert not policy.retreat_complete and policy._parking_anchor_world is None


def test_withdraw_zero_restore_preserves_path_and_parking_observations(windowed):
    execution, policy, state, _ = windowed
    policy.phase, policy.withdrawal_strategy, policy.retreat_complete = "withdraw", "whole_body", False
    old_progress = policy.last_progress
    execution.step(state)
    transaction = execution._reference_window_transaction
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt)
    execution._restore_unapplied_reference_window(fresh, execution.robot.positions(transaction.previous_command_q))
    np.testing.assert_array_equal(policy.transfer_path.current_q, transaction.path_preview.start_q)
    assert policy.transfer_path._last_timestamp == state.timestamp and policy.last_progress == old_progress
    assert not policy._parking_pending and not policy.retreat_complete


def test_window_can_exceed_one_old_endpoint_step_but_never_one_physical_frame(windowed):
    execution, policy, state, _ = windowed
    goal = full_reference.full_target((execution, policy, state, None, None), push_offset=.006)
    policy.transfer_path.configurations = (policy.transfer_path.current_q.copy(), goal)
    command = execution.step(state)
    samples = tuple(execution.robot.configuration(frame.positions) for frame in command.reference_window.frames)
    assert policy.planner.geometry_deviation(samples[0], samples[-1]) > execution.config.alignment_tolerance_m
    assert all(policy.planner.geometry_deviation(a, b) <= execution.config.alignment_tolerance_m
               for a, b in pairwise(samples))


def test_physical_speed_admission_rejects_a_too_fast_window_without_committing(windowed):
    execution, policy, state, _ = windowed
    previous = execution.command_q.copy()
    end = full_reference.full_target((execution, policy, state, None, None), push_offset=.001)
    samples = execution._window_samples(previous, end)
    limits = dict.fromkeys(execution.robot.independent, 1e-7)
    raw = execution.robot.configuration(state.positions)
    root = state.world_from_model
    reason = policy._reference_window_failure(
        state, raw, samples, root.inverse()*state.hinge_pose, root.rotation.T@state.hinge_axis,
        state.obstacles, reference_q=end, previous_command_q=samples[0][1], velocity_limits=limits,
    )
    assert reason == "serial reference window physical velocity bound"
    np.testing.assert_array_equal(execution.command_q, previous)
    np.testing.assert_array_equal(execution.robot.pose(policy.pull.frame).homogeneous,
                                  policy.hold.homogeneous)


def test_c1_revalidates_each_frame_without_preview_observation_or_consumption(windowed, monkeypatch):
    execution, policy, state, calls = windowed
    command = execution.step(state)
    pending = execution._reference_window_transaction
    before = policy.transfer_path.index, policy.transfer_path._last_timestamp, policy.last_progress
    count = len(calls)
    monkeypatch.setattr(policy.transfer_path, "_preview_reference_window", lambda *a, **k: pytest.fail("C1 preview"))
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt)
    retained = revalidate(execution, fresh)
    assert retained.reference_window == command.reference_window
    assert len(calls)-count == len(command.reference_window.frames)
    assert (policy.transfer_path.index, policy.transfer_path._last_timestamp, policy.last_progress) == before
    assert execution._reference_window_transaction is pending
    np.testing.assert_array_equal(execution.command_q, pending.previous_command_q)


def test_c0_nominal_receipt_is_local_and_c1_rechecks_real_nominal_component(windowed, monkeypatch):
    execution, _policy, state, _ = windowed
    execution.step(state)
    assert execution.diagnostics["transfer_nominal_guard_reuses"] >= 1
    original = SerialDoorHandoff._transfer_nominal_failure
    checked = []

    def inspected(active, *args, **kwargs):
        checked.append(True)
        return original(active, *args, **kwargs)

    monkeypatch.setattr(SerialDoorHandoff, "_transfer_nominal_failure", inspected)
    result = revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert len(checked) >= len(result.reference_window.frames)


def test_c1_rejects_a_tampered_internal_active_frame(windowed):
    execution, policy, state, _ = windowed
    command = execution.step(state)
    frames = list(command.reference_window.frames)
    name = execution.robot.model.names[
        execution.robot.model.frames[execution.robot.model.getFrameId(policy.push.frame)].parentJoint
    ]
    frames[2] = WholeBodyReferenceFrame(frames[2].time_from_start_s,
                                        {**frames[2].positions, name: frames[2].positions[name]+.00001})
    tampered = WholeBodyReferenceWindow(command.reference_window.basis_timestamp_s, tuple(frames))
    with pytest.raises(RuntimeError, match="active frame changed"):
        revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt), tampered)


def test_zero_application_restore_preserves_real_observations_and_original_deadline(windowed):
    execution, policy, state, _ = windowed
    old_progress = policy.last_progress
    execution.step(state)
    pending = execution._reference_window_transaction
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt)
    execution._restore_unapplied_reference_window(fresh, execution.robot.positions(pending.previous_command_q))
    assert execution._reference_window_transaction is None
    assert policy.transfer_path.index == pending.path_preview.index_before
    assert policy.transfer_path._last_timestamp == state.timestamp
    assert policy.last_progress == old_progress
    assert policy._entry_deferred_deadline_s == pending.phase_deadline_s
    np.testing.assert_array_equal(execution._transfer_tracker.command_q, pending.previous_command_q)


def test_zero_restore_cannot_accept_changed_ack_or_expired_clock(windowed):
    execution, _, state, _ = windowed
    execution.step(state)
    transaction = execution._reference_window_transaction
    previous = execution.robot.positions(transaction.previous_command_q)
    name = next(name for name in execution.motion.free_joints if name not in execution._prepared_command.inactive_names)
    with pytest.raises(RuntimeError, match="ACK changed"):
        execution._restore_unapplied_reference_window(state, {**previous, name: previous[name]+.001})
    with pytest.raises(RuntimeError, match="original deadline"):
        execution._restore_unapplied_reference_window(
            replace(state, timestamp=transaction.phase_deadline_s+.001), previous,
        )
