"""Only explicitly unapplied entry commands may restore private control history."""

from copy import copy

import pytest
from tests.task import test_serial_entry_reference_pacing as fixtures

from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
body_policy = fixtures.body_policy
terminal = fixtures.terminal
entering = fixtures.entering


@pytest.fixture
def transactional(entering):
    policy, _, _ = entering
    policy._enable_entry_command_transactions()
    return entering


def advance(case, timestamp):
    policy, _, _ = case
    current = policy.robot.positions(policy.transfer_path.current_q)
    return fixtures.fixtures.follow(case, timestamp, actual=current, issued=current)


def assert_partial_reference(policy, previous):
    path = policy.transfer_path
    assert path.index == 1
    delta = fixtures.pin.difference(policy.robot.model, previous, path.current_q)
    assert np.max(np.abs(delta)) > 1e-12
    assert path._geometry_step_m == 2*policy.config.alignment_tolerance_m
    assert policy.planner.geometry_deviation(previous, path.current_q) <= path._tracking_tolerance
    np.testing.assert_array_equal(path.full_reference_q, path.configurations[2])
    assert not np.array_equal(path.current_q, path.full_reference_q)


def test_standalone_entry_does_not_invent_application_or_claim_transactions(entering):
    policy, _, _ = entering
    advance(entering, .1)
    assert policy._entry_command_checkpoint is None
    assert policy.transfer_path._unapplied_checkpoint is None
    assert not policy._entry_command_transactions


def test_restore_rewinds_only_the_unsent_reference_and_progress_credit(transactional):
    policy, _, _ = transactional
    path = policy.transfer_path
    initial = path.current_q.copy()
    progress, error = policy.last_progress, policy.best_error
    hold, waiting = policy.hold.homogeneous.copy(), policy.waiting_world.homogeneous.copy()
    advance(transactional, .1)
    token = policy._entry_command_checkpoint
    assert token.owner is policy and token.path is path and token.path_checkpoint.index == 1
    assert not token.path_checkpoint.current_q.flags.writeable
    assert_partial_reference(policy, initial)
    assert policy.last_progress == .1
    # These are real observations, not numerical proposal state to rewind.
    policy.last_time = .15
    policy.stationary_since, policy.stationary_angle = .14, .25
    path._waiting_since = .13
    observed_tracking = path.last_tracking_error_m
    policy._restore_unapplied_entry_command(token, .2)
    assert policy.transfer_path is path and path.index == 1 and path._last_advance is None
    np.testing.assert_array_equal(path.current_q, initial)
    assert path.full_reference_q is token.path_checkpoint.full_reference_q
    assert policy._entry_full_reference_q is token.full_reference_q
    assert policy.last_progress == progress and policy.best_error == error
    assert policy.last_time == .15 and policy.stationary_since == .14 and policy.stationary_angle == .25
    assert path._last_timestamp == .1 and path._waiting_since == .13
    assert path.last_tracking_error_m == observed_tracking
    assert policy.transfer_command_q is None and policy._entry_command_checkpoint is None
    assert policy._entry_deferred_deadline_s == token.deadline_s
    np.testing.assert_array_equal(policy.hold.homogeneous, hold)
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)


def test_a_claimed_command_cannot_be_overwritten_by_another_c0(transactional):
    policy, _, _ = transactional
    advance(transactional, .1)
    token, index = policy._entry_command_checkpoint, policy.transfer_path.index
    with pytest.raises(RuntimeError, match="awaits application or discard"):
        advance(transactional, .2)
    assert policy._entry_command_checkpoint is token and policy.transfer_path.index == index


def test_repeated_unapplied_attempts_cannot_renew_the_original_deadline(transactional):
    policy, _, _ = transactional
    advance(transactional, .1)
    first = policy._entry_command_checkpoint
    policy._restore_unapplied_entry_command(first, .2)
    advance(transactional, .3)
    second = policy._entry_command_checkpoint
    assert second.deadline_s == first.deadline_s and policy.last_progress == .3
    policy._restore_unapplied_entry_command(second, .4)
    assert policy.last_progress == 0. and policy._entry_deferred_deadline_s == first.deadline_s
    with pytest.raises(RuntimeError, match="original progress deadline"):
        advance(transactional, first.deadline_s+.01)
    assert policy.transfer_path.index == 1 and policy.last_progress == 0.


def test_only_explicit_acknowledgement_clears_the_deferred_deadline(transactional):
    policy, _, _ = transactional
    advance(transactional, .1)
    policy._restore_unapplied_entry_command(policy._entry_command_checkpoint, .2)
    advance(transactional, .3)
    token = policy._entry_command_checkpoint
    pending = policy.transfer_path.current_q.copy()
    assert_partial_reference(policy, token.path_checkpoint.current_q)
    policy._acknowledge_entry_command(token)
    assert policy._entry_command_checkpoint is None and policy._entry_deferred_deadline_s is None
    assert policy.transfer_path._unapplied_checkpoint is None
    assert policy.transfer_path.index == 1 and policy.last_progress == .3
    np.testing.assert_array_equal(policy.transfer_path.current_q, pending)
    np.testing.assert_array_equal(policy.transfer_path.full_reference_q, policy.transfer_path.configurations[2])
    with pytest.raises(ValueError, match="current command transaction"):
        policy._acknowledge_entry_command(token)


@pytest.mark.parametrize("mutation", ["owner", "path", "phase", "consumed"])
def test_restore_rejects_a_foreign_changed_or_consumed_transaction(transactional, mutation):
    policy, _, _ = transactional
    advance(transactional, .1)
    token = policy._entry_command_checkpoint
    assert_partial_reference(policy, token.path_checkpoint.current_q)
    if mutation == "owner":
        policy = copy(policy)
    elif mutation == "path":
        policy.transfer_path = copy(policy.transfer_path)
    elif mutation == "phase":
        policy.phase = "withdraw"
    else:
        policy._restore_unapplied_entry_command(token, .2)
    with pytest.raises(ValueError, match="current command transaction"):
        policy._restore_unapplied_entry_command(token, .3)


@pytest.mark.parametrize("timestamp", [float("nan"), .05, 100.])
def test_restore_does_not_invent_a_new_time_budget(transactional, timestamp):
    policy, _, _ = transactional
    advance(transactional, .1)
    token = policy._entry_command_checkpoint
    pending = policy.transfer_path.current_q.copy()
    assert_partial_reference(policy, token.path_checkpoint.current_q)
    with pytest.raises(RuntimeError, match="original progress deadline"):
        policy._restore_unapplied_entry_command(token, timestamp)
    assert policy._entry_command_checkpoint is token and policy.transfer_path.index == 1
    np.testing.assert_array_equal(policy.transfer_path.current_q, pending)
    np.testing.assert_array_equal(policy.transfer_path.full_reference_q, policy.transfer_path.configurations[2])


def test_first_entry_transition_is_the_checkpoint_phase_not_withdrawal(transactional):
    policy, _, _ = transactional
    policy.phase = "withdraw"
    policy._transition("enter", .1)
    advance(transactional, .2)
    token = policy._entry_command_checkpoint
    assert token.last_progress == .1 and token.timestamp == .2
    policy._restore_unapplied_entry_command(token, .3)
    assert policy.phase == "enter" and policy.stage_started == .1 and policy.last_progress == .1


def test_observed_entry_completion_discards_unused_bookkeeping_without_a_fake_ack(transactional):
    policy, _, _ = transactional
    path = policy.transfer_path
    path.index, path._current_q = path.sample_count, path.configurations[-1]
    assert advance(transactional, .1) == {}
    assert policy._entry_command_checkpoint is None and path._unapplied_checkpoint is None
    assert not policy.waypoints and path.complete


def test_tracker_restore_preserves_the_previous_drive_and_nominal_without_solver_reset(entering):
    policy, observed, limits = entering
    robot = policy.robot
    raw = robot.configuration(observed.positions)
    initial = robot.configuration({**observed.positions, "right_x": observed.positions["right_x"]+.001})
    tracker = FeedbackJointTracker(robot, policy.config, limits["velocity"], initial, raw)
    checkpoint = tracker._command_checkpoint()
    assert not checkpoint.command_q.flags.writeable and not checkpoint.reference_q.flags.writeable
    nominal = robot.configuration({**observed.positions, "left_x": observed.positions["left_x"]+.0001})
    tracker.step(nominal, raw, policy._body_holds(observed.positions), policy.planner, observed.obstacles)
    robot.update(raw)
    expected_fk = tuple(pose.homogeneous.copy() for pose in robot.data.oMi)
    tracker._restore_unapplied_command(checkpoint)
    np.testing.assert_array_equal(tracker.command_q, initial)
    np.testing.assert_array_equal(tracker.reference_q, raw)
    assert tracker.last_command_error_si is None and tracker.last_tracking_error_m is None
    assert policy.planner.planning_runs == 0
    for expected, pose in zip(expected_fk, robot.data.oMi, strict=True):
        np.testing.assert_array_equal(expected, pose.homogeneous)
    with pytest.raises(ValueError, match="current tracker transaction"):
        tracker._restore_unapplied_command(checkpoint)


def test_tracker_transactions_require_explicit_consumption(entering):
    policy, observed, limits = entering
    q = policy.robot.configuration(observed.positions)
    tracker = FeedbackJointTracker(policy.robot, policy.config, limits["velocity"], q, q)
    token = tracker._command_checkpoint()
    with pytest.raises(RuntimeError, match="awaits application or discard"):
        tracker._command_checkpoint()
    with pytest.raises(ValueError, match="current tracker transaction"):
        copy(tracker)._restore_unapplied_command(token)
    tracker._acknowledge_command_checkpoint(token)
    assert tracker._unapplied_checkpoint is None
    np.testing.assert_array_equal(tracker.command_q, q)


def test_timed_transactions_do_not_accept_reused_or_other_path_tokens(transactional):
    policy, _, _ = transactional
    path = policy.transfer_path
    token = path._command_checkpoint()
    with pytest.raises(RuntimeError, match="awaits application or discard"):
        path._command_checkpoint()
    with pytest.raises(ValueError, match="current path transaction"):
        copy(path)._restore_unapplied_command(token)
    path._acknowledge_command_checkpoint(token)
    with pytest.raises(ValueError, match="current path transaction"):
        path._restore_unapplied_command(token)
