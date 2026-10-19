"""Scalar antiwindup uses real joint manifolds, without claiming SDK application."""

import pytest
from tests.task import test_feedback_joint_tracker as fixtures

from fastsim_plugin_mission.task.motions.feedback_joint_tracker import (
    FeedbackJointTracker,
    _FeedbackAdmissionBudgetExhausted,
)

np = fixtures.np
pin = fixtures.pin
setup = fixtures.setup
q_at = fixtures.q_at
RecordingPlanner = fixtures.RecordingPlanner


def tracker_at(setup, command, consumed, *, enabled=True):
    robot, config, limits = setup
    limits.update(slide=10., yaw=10.)
    tracker = FeedbackJointTracker(robot, config, limits, command, consumed)
    if enabled:
        tracker._enable_reference_remainder()
    return tracker


def increment(robot, start, end, name):
    joint = robot.model.joints[robot.model.getJointId(name)]
    return float(pin.difference(robot.model, start, end)[joint.idx_v])


@pytest.mark.parametrize("sign", [-1., 1.])
def test_blocked_scalar_keeps_its_debt_while_other_axis_moves(setup, sign):
    robot, _, _ = setup
    previous, consumed = q_at(robot, slide=sign), q_at(robot, slide=sign*.99)
    requested = q_at(robot, slide=sign, yaw=.02)
    tracker = tracker_at(setup, previous, consumed)
    planner = RecordingPlanner(robot)
    result = tracker.step(requested, consumed, {}, planner, ())
    assert robot.positions(result)["slide"] == sign
    assert robot.positions(result)["yaw"] == pytest.approx(.02)
    assert robot.positions(tracker._consumed_reference_q)["slide"] == sign*.99
    assert robot.positions(tracker._consumed_reference_q)["yaw"] == pytest.approx(.02)
    np.testing.assert_array_equal(tracker.reference_q, requested)
    assert len(planner.segments) == 2
    assert [segment[-1] for segment in planner.segments] == [False, True]
    assert not tracker._consumed_reference_q.flags.writeable


def test_recorded_near_1_6_limit_does_not_freeze_other_axis(setup):
    robot, _, _ = setup
    slide = robot.model.joints[robot.model.getJointId("slide")]
    robot.model.upperPositionLimit[slide.idx_q] = 1.6
    previous = q_at(robot, slide=1.5999999999999992)
    consumed = q_at(robot, slide=1.599998772615596)
    actual = q_at(robot, slide=1.599996566772461)
    requested = q_at(robot, slide=1.599999386307798, yaw=.02)
    tracker = tracker_at(setup, previous, consumed)
    result = tracker.step(requested, actual, {}, RecordingPlanner(robot), ())
    assert robot.positions(result)["slide"] == 1.5999999999999992
    assert robot.positions(tracker._consumed_reference_q)["slide"] == 1.599998772615596
    assert robot.positions(result)["yaw"] == pytest.approx(.02)
    assert increment(robot, tracker._consumed_reference_q, requested, "slide") > 0.
    np.testing.assert_array_equal(tracker.reference_q, requested)
    assert tracker.last_command_error_si < tracker._max_tracking_error


@pytest.mark.parametrize("sign", [-1., 1.])
def test_inward_reference_releases_a_blocked_scalar_without_erasing_preload(setup, sign):
    robot, _, _ = setup
    previous, consumed = q_at(robot, slide=sign), q_at(robot, slide=sign*.99)
    requested = q_at(robot, slide=sign*.98, yaw=.01)
    tracker = tracker_at(setup, previous, consumed)
    result = tracker.step(requested, consumed, {}, RecordingPlanner(robot), ())
    assert robot.positions(result)["slide"] == pytest.approx(sign*.99)
    np.testing.assert_allclose(pin.difference(robot.model, tracker._consumed_reference_q, requested), 0., atol=1e-15)
    assert increment(robot, tracker._consumed_reference_q, result, "slide") == pytest.approx(sign*.01)
    assert robot.positions(result)["yaw"] == pytest.approx(.01)


def test_partial_position_room_and_admission_half_consume_only_real_axis_feedforward(setup):
    robot, _, _ = setup
    previous, consumed = q_at(robot, slide=.999), q_at(robot, slide=.99)
    requested = q_at(robot, slide=1., yaw=.02)
    tracker = tracker_at(setup, previous, consumed)
    checked = []

    def guard(candidate):
        checked.append(candidate.copy())
        return "positive_rejected" if robot.positions(candidate)["yaw"] > .015 else None

    result = tracker.step(requested, consumed, {}, RecordingPlanner(robot), (), command_guard=guard)
    assert len(checked) == 3
    assert .999 < robot.positions(result)["slide"] < 1.
    assert robot.positions(result)["yaw"] == pytest.approx(.01)
    assert increment(robot, consumed, tracker._consumed_reference_q, "slide") == pytest.approx(
        increment(robot, previous, result, "slide"), abs=2e-16)
    assert robot.positions(tracker._consumed_reference_q)["yaw"] == pytest.approx(.01)
    assert increment(robot, tracker._consumed_reference_q, result, "slide") == pytest.approx(.009)
    np.testing.assert_array_equal(tracker.reference_q, requested)


@pytest.mark.parametrize("limit", ["velocity", "tracking"])
def test_global_bounds_apply_after_axis_projection(setup, limit):
    robot, config, limits = setup
    previous, consumed = q_at(robot, slide=.999), q_at(robot, slide=.99)
    requested = q_at(robot, slide=1., yaw=.1)
    limits.update(slide=10., yaw=.2 if limit == "velocity" else 10.)
    if limit == "tracking":
        config.max_tracking_error_si = .01
    tracker = FeedbackJointTracker(robot, config, limits, previous, consumed)
    tracker._enable_reference_remainder()
    result = tracker.step(requested, consumed, {}, RecordingPlanner(robot), ())
    alpha = increment(robot, previous, result, "yaw")/.1
    assert 0. < alpha <= .1+1e-15
    assert robot.positions(result)["slide"] < .9991+1e-15
    assert increment(robot, consumed, tracker._consumed_reference_q, "slide") == pytest.approx(
        increment(robot, previous, result, "slide"), abs=2e-16)
    assert tracker.last_command_error_si <= config.max_tracking_error_si
    scale = tracker.last_velocity_scale if limit == "velocity" else tracker.last_tracking_scale
    assert alpha == pytest.approx(scale)
    np.testing.assert_array_equal(tracker.reference_q, requested)


def test_held_scalar_sync_does_not_block_active_continuous_axis(setup):
    robot, _, _ = setup
    previous, consumed = q_at(robot, slide=.999), q_at(robot, slide=.99)
    actual, requested = q_at(robot, slide=1.), q_at(robot, slide=-.8, yaw=.02)
    tracker = tracker_at(setup, previous, consumed)
    planner = RecordingPlanner(robot)
    result = tracker.step(requested, actual, {"slide": 0.}, planner, ())
    for value in (result, tracker.reference_q, tracker._consumed_reference_q):
        assert robot.positions(value)["slide"] == 1.
        assert robot.positions(value)["yaw"] == pytest.approx(.02)
    assert all(segment[3] == {"slide": 1.} for segment in planner.segments)


def test_all_positive_guard_rejections_preserve_debt_and_command_history(setup):
    robot, _, _ = setup
    previous, consumed = q_at(robot, slide=1.), q_at(robot, slide=.99)
    tracker = tracker_at(setup, previous, consumed)
    checked = []
    robot.update(consumed)
    measured_pose = robot.pose("wrist").homogeneous.copy()

    def guard(candidate):
        checked.append(candidate.copy())
        return None if increment(robot, previous, candidate, "yaw") == 0. else "positive_rejected"

    with pytest.raises(_FeedbackAdmissionBudgetExhausted) as failed:
        tracker.step(q_at(robot, slide=1., yaw=.02), consumed, {}, RecordingPlanner(robot), (),
                     command_guard=guard)
    assert failed.value.admission_attempts == len(checked) == 10
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, consumed)
    np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)
    np.testing.assert_array_equal(robot.pose("wrist").homogeneous, measured_pose)


def test_unapplied_restore_preserves_partial_axis_debt_and_original_metrics(setup):
    robot, _, _ = setup
    previous, consumed = q_at(robot, slide=.999), q_at(robot, slide=.99)
    tracker = tracker_at(setup, previous, consumed)
    token = tracker._command_checkpoint()
    tracker.step(q_at(robot, slide=1., yaw=.02), consumed, {}, RecordingPlanner(robot), ())
    measured_pose = robot.pose("wrist").homogeneous.copy()
    tracker._restore_unapplied_command(token)
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, consumed)
    np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)
    assert tracker.last_velocity_scale is None and tracker.last_tracking_scale is None
    np.testing.assert_array_equal(robot.pose("wrist").homogeneous, measured_pose)
    with pytest.raises(ValueError, match="current tracker transaction"):
        tracker._restore_unapplied_command(token)


def test_existing_command_tracking_violation_is_not_cured_by_position_projection(setup):
    robot, config, _ = setup
    config.max_tracking_error_si = .005
    previous, consumed = q_at(robot, slide=1.), q_at(robot, slide=.99)
    tracker = tracker_at(setup, previous, consumed)
    with pytest.raises(RuntimeError, match="previous command tracking error"):
        tracker.step(q_at(robot, slide=1., yaw=.02), consumed, {}, RecordingPlanner(robot), ())
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)


def test_default_mode_retains_scalar_clipping_and_full_reference_feedback(setup):
    robot, _, _ = setup
    previous, consumed = q_at(robot, slide=.999), q_at(robot, slide=.99)
    requested = q_at(robot, slide=1., yaw=.02)
    tracker = tracker_at(setup, previous, consumed, enabled=False)
    result = tracker.step(requested, consumed, {}, RecordingPlanner(robot), ())
    assert robot.positions(result)["slide"] == 1.
    assert robot.positions(result)["yaw"] == pytest.approx(.02)
    np.testing.assert_array_equal(tracker.reference_q, requested)
    np.testing.assert_array_equal(tracker._consumed_reference_q, requested)
