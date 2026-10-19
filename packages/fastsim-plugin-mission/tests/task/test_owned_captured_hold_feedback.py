"""Tracker proposals and checkpoints separate owned latches from raw held axes."""

import pytest
from tests.task import test_feedback_joint_tracker as fixtures

from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker

np = fixtures.np
setup = fixtures.setup


def tracker_case(setup):
    robot, config, limits = setup
    previous = fixtures.q_at(robot, slide=.1999999, jaw=.001)
    tracker = FeedbackJointTracker(robot, config, limits, previous, previous)
    captured = {"slide": .2, "jaw": .001}
    tracker._bind_owned_captured_holds(owned_joint_ids=("slide", "yaw"), captured_hold_positions=captured)
    captured["slide"] = .8
    return robot, tracker, previous


def test_actual_previous_ack_and_raw_start_are_preserved_before_literal_owned_endpoint_guards(setup):
    robot, tracker, previous = tracker_case(setup)
    planner = fixtures.RecordingPlanner(robot)
    actual = fixtures.q_at(robot, slide=.2001, jaw=.002)
    target = fixtures.q_at(robot, slide=.2003, yaw=.001, jaw=.003)
    before = actual.copy()
    command = tracker.step(target, actual, {"slide": .2001, "jaw": .002}, planner, ())
    assert robot.positions(command)["slide"] == .2
    assert robot.positions(tracker.command_q)["slide"] == .2
    assert robot.positions(tracker.reference_q)["slide"] == .2
    assert robot.positions(tracker._consumed_reference_q)["slide"] == .2
    assert robot.positions(command)["jaw"] == .002
    first, measured = planner.segments
    assert robot.positions(first[0])["slide"] == robot.positions(previous)["slide"] == .1999999
    np.testing.assert_array_equal(measured[0], actual)
    assert first[3]["slide"] == measured[3]["slide"] == .2
    assert all(robot.positions(row[1])["slide"] == .2 for row in planner.segments)
    np.testing.assert_array_equal(actual, before)


@pytest.mark.parametrize("acknowledged", [False, True])
def test_window_proposal_and_known_zero_restore_keep_original_ack_literals(setup, acknowledged):
    robot, tracker, previous = tracker_case(setup)
    tracker._enable_reference_remainder()
    checkpoint = tracker._command_checkpoint()
    actual = fixtures.q_at(robot, slide=.2001, jaw=.002)
    command = tracker.step(fixtures.q_at(robot, slide=.2003, yaw=.001), actual,
                           {"slide": .2, "jaw": .002}, fixtures.RecordingPlanner(robot), ())
    assert robot.positions(command)["slide"] == .2
    proposal = tracker._stage_reference_window(checkpoint)
    np.testing.assert_array_equal(tracker.command_q, previous)
    assert robot.positions(proposal.command_q)["slide"] == .2
    if acknowledged:
        tracker._commit_reference_window(proposal)
        assert robot.positions(tracker.command_q)["slide"] == .2
    else:
        tracker._restore_reference_window(proposal)
        np.testing.assert_array_equal(tracker.command_q, previous)
        assert robot.positions(tracker.command_q)["slide"] == .1999999
        next_command = tracker.step(fixtures.q_at(robot, yaw=.001), actual,
                                    {"slide": .2, "jaw": .002}, fixtures.RecordingPlanner(robot), ())
        assert robot.positions(next_command)["slide"] == .2


def test_missing_owned_hold_and_rebinding_are_explicit_failures(setup):
    robot, tracker, _ = tracker_case(setup)
    with pytest.raises(RuntimeError, match="idle initial binding"):
        tracker._bind_owned_captured_holds(owned_joint_ids=("slide",), captured_hold_positions={"slide": .2})
    with pytest.raises(ValueError, match="lost an owned captured hold"):
        tracker.step(fixtures.q_at(robot), fixtures.q_at(robot), {}, fixtures.RecordingPlanner(robot), ())


def test_actual_unowned_axis_is_fresh_geometry_even_without_a_caller_hold_hint(setup):
    robot, tracker, _ = tracker_case(setup)
    actual = fixtures.q_at(robot, slide=.2001, jaw=.002)
    planner = fixtures.RecordingPlanner(robot)
    command = tracker.step(fixtures.q_at(robot, yaw=.001, jaw=.003), actual, {"slide": .2}, planner, ())
    assert robot.positions(command)["jaw"] == .002
    assert robot.positions(tracker.reference_q)["jaw"] == .002
    assert all(row[3]["jaw"] == .002 for row in planner.segments)
