"""Only a fully safe, unapplied entry transaction can defer its new reserve."""

from dataclasses import replace

import pytest
from tests.task import test_serial_entry_hold_reserve_c1 as fixtures

from fastsim_plugin_mission.task.motions.bounded_frame_plan import FramePlanResult
from fastsim_plugin_mission.task.motions.door_execution import _DeferredDoorEntryCommand, _EntryCommandTransaction
from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

np = fixtures.np
pin = fixtures.pin
coal = fixtures.coal
Obstacle = fixtures.Obstacle
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
parking_prepared = fixtures.parking_prepared
entry_prepared = fixtures.entry_prepared


@pytest.fixture
def unapplied(entry_prepared):
    execution, policy, state, _, _ = entry_prepared
    robot = execution.robot
    original = robot.configuration(state.positions)
    pull_joint = robot.model.frames[robot.model.getFrameId(policy.pull.frame)].parentJoint
    push_joint = robot.model.frames[robot.model.getFrameId(policy.push.frame)].parentJoint
    pull, push = robot.model.names[pull_joint], robot.model.names[push_joint]
    endpoint = robot.configuration({**state.positions, pull: state.positions[pull]+.0004,
                                    push: state.positions[push]+.002})
    plan = FramePlanResult(True, "succeeded", (original, endpoint), 1, 0., 0., 1, 0., 1)
    limits = {kind: dict.fromkeys(robot.independent, value)
              for kind, value in (("velocity", 1.), ("acceleration", 10.), ("jerk", 100.))}
    path = TimedJointPath(robot, plan, limits, execution.config)
    policy.transfer_path = path
    robot.update(endpoint)
    policy.waypoints = [{policy.pull.frame: robot.pose(policy.pull.frame).copy(),
                         policy.push.frame: robot.pose(policy.push.frame).copy()}]
    robot.update(original)
    execution._enable_entry_command_transactions()
    previous = robot.configuration({**state.positions, pull: state.positions[pull]+.003})
    execution.command_q = previous.copy()
    policy._issued_positions = robot.positions(previous)
    assert policy._follow(state, state.obstacles)
    checkpoint = policy._entry_command_checkpoint
    assert checkpoint is not None and path.index == checkpoint.path_checkpoint.index+1
    tracker = FeedbackJointTracker(robot, execution.config, limits["velocity"], previous, original)
    execution._transfer_tracker, execution._transfer_tracker_path = tracker, path
    token = tracker._command_checkpoint()
    old = previous.copy()
    old.setflags(write=False)
    transaction = _EntryCommandTransaction(checkpoint, token, tracker, path, old)
    execution._entry_transaction = transaction
    reference = policy.transfer_command_q.copy()

    def guard(candidate):
        return policy._transfer_command_failure(state, original, candidate, state.hinge_pose, state.hinge_axis,
                                                state.obstacles, reference_q=reference, previous_command_q=previous)

    candidate = tracker.step(reference, original, policy._body_holds(state.positions), policy.planner,
                             state.obstacles, command_guard=guard)
    increment = robot.positions(candidate)[pull]-robot.positions(previous)[pull]
    assert 0. < increment < .0005
    execution.command_q = candidate.copy()
    command = WholeBodyCommand(robot.positions(candidate), False, state.measured_angle, .1, 0., None, phase="enter")
    execution._remember_prepared_command(state, command, candidate, reference, previous,
                                         state.obstacles, policy._body_holds(state.positions))
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt,
                    positions={**state.positions, pull: state.positions[pull]+.0005-increment*.5})
    return execution, policy, state, fresh, transaction, pull


def validate(case, fresh=None):
    execution, _, _, current, _, _ = case
    return fixtures.parking.retained.revalidate(execution, current if fresh is None else fresh)


def test_safe_c1_returns_normal_deferred_data_then_restores_only_unapplied_control_history(unapplied):
    execution, policy, _state, fresh, transaction, _ = unapplied
    path, tracker = transaction.path, transaction.tracker
    index = path.index
    nominal, command = tracker.reference_q.copy(), tracker.command_q.copy()
    target = (policy.reference_world*policy.hold).homogeneous.copy()
    observation = path._last_timestamp, path._waiting_since, policy.last_time
    deferred = validate(unapplied)
    assert isinstance(deferred, _DeferredDoorEntryCommand) and not execution.closed
    assert path.index == index and execution._prepared_command is not None
    np.testing.assert_array_equal(tracker.command_q, command)
    np.testing.assert_array_equal(tracker.reference_q, nominal)
    assert deferred.diagnostics["sim_time_s"] == fresh.timestamp
    assert deferred.phase_deadline_s == transaction.policy_checkpoint.deadline_s
    previous = execution.robot.positions(transaction.previous_command_q)
    execution._restore_deferred_entry_command(deferred, fresh, previous)
    assert path.index == transaction.policy_checkpoint.path_checkpoint.index
    assert policy.last_progress == transaction.policy_checkpoint.last_progress
    assert (path._last_timestamp, path._waiting_since, policy.last_time) == observation
    np.testing.assert_array_equal(tracker.reference_q, transaction.tracker_checkpoint.reference_q)
    np.testing.assert_array_equal(tracker.command_q, transaction.tracker_checkpoint.command_q)
    np.testing.assert_array_equal(execution.command_q, transaction.previous_command_q)
    np.testing.assert_array_equal((policy.reference_world*policy.hold).homogeneous, target)
    assert execution._entry_transaction is execution._prepared_command is None
    with pytest.raises(RuntimeError, match="original transaction"):
        execution._restore_deferred_entry_command(deferred, fresh, previous)


def test_pending_transaction_refuses_another_c0_before_mutating_any_history(unapplied):
    execution, policy, _, fresh, transaction, _ = unapplied
    prepared = execution._prepared_command
    history = fixtures.history(policy)
    with pytest.raises(RuntimeError, match="acknowledgment or zero-applied restoration"):
        execution.step(fresh)
    assert execution._prepared_command is prepared and execution._entry_transaction is transaction
    assert fixtures.history(policy) == history and not execution.closed


def test_real_body_ack_clears_checkpoint_without_rewinding_the_submitted_reference(unapplied):
    execution, policy, _, _, transaction, _ = unapplied
    index, current = transaction.path.index, execution.command_q.copy()
    execution._acknowledge_entry_command()
    assert execution._entry_transaction is None and policy._entry_command_checkpoint is None
    assert transaction.path.index == index
    np.testing.assert_array_equal(execution.command_q, current)


def test_original_hard_hold_failure_cannot_be_classified_as_deferred(unapplied):
    execution, _, state, fresh, _, pull = unapplied
    invalid = replace(fresh, positions={**fresh.positions, pull: state.positions[pull]+.0021})
    with pytest.raises(RuntimeError, match="reference rejected: steady_frame_pose"):
        validate(unapplied, invalid)
    assert execution._prepared_command is None


def test_original_deadline_cannot_be_extended_by_fresh_revalidation(unapplied):
    _, _, _, fresh, transaction, _ = unapplied
    invalid = replace(fresh, timestamp=transaction.policy_checkpoint.deadline_s+.001)
    with pytest.raises(RuntimeError, match="original phase progress deadline"):
        validate(unapplied, invalid)


def test_post_retreat_parking_failure_retains_original_exception_identity(unapplied, monkeypatch):
    failure = RuntimeError("fresh post-retreat parking refused")
    checked = []

    def rejected(*args, **kwargs):
        checked.append(True)
        raise failure

    monkeypatch.setattr(SerialDoorHandoff, "_check_parked_tool", rejected)
    with pytest.raises(RuntimeError) as result:
        validate(unapplied)
    assert result.value is failure and checked


def test_reserve_defer_runs_both_original_post_retreat_parking_checks(unapplied, monkeypatch):
    original = SerialDoorHandoff._check_parked_tool
    captures = []

    def checked(policy, *args, **kwargs):
        captures.append(dict(kwargs["measured_positions"]))
        return original(policy, *args, **kwargs)

    monkeypatch.setattr(SerialDoorHandoff, "_check_parked_tool", checked)
    deferred = validate(unapplied)
    assert isinstance(deferred, _DeferredDoorEntryCommand) and len(captures) == 2
    assert captures[0] == unapplied[3].positions


def test_unsafe_previous_drive_cannot_be_restored_after_a_safe_defer(unapplied):
    execution, _, _, fresh, transaction, pull = unapplied
    deferred = validate(unapplied)
    previous = execution.robot.positions(transaction.previous_command_q)
    previous[pull] += .051
    with pytest.raises(RuntimeError, match="tracking bound"):
        execution._restore_deferred_entry_command(deferred, fresh, previous)
    assert execution._entry_transaction is transaction
