"""Private entry feed-forward consumption follows the admitted common scale."""

from copy import copy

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


def tracker_at(setup, *, command=None, reference=None, enabled=True):
    robot, config, limits = setup
    command = q_at(robot) if command is None else command
    reference = q_at(robot) if reference is None else reference
    tracker = FeedbackJointTracker(robot, config, limits, command, reference)
    if enabled:
        tracker._enable_reference_remainder()
    return tracker


def step_cap(robot, previous, maximum=.002):
    def guard(candidate):
        step = pin.difference(robot.model, previous, candidate)
        return None if np.max(np.abs(step)) <= maximum+1e-12 else "entry_drive_geometry_step"
    return guard


@pytest.mark.parametrize("sign", [-1., 1.])
def test_shortened_reference_debt_finishes_on_same_request_without_double_feedback(setup, sign):
    robot, _, _ = setup
    tracker = tracker_at(setup)
    start, requested = q_at(robot), q_at(robot, slide=sign*.004)
    planner = RecordingPlanner(robot)
    first = tracker.step(requested, start, {}, planner, (), command_guard=step_cap(robot, start))
    assert robot.positions(first)["slide"] == pytest.approx(sign*.002)
    np.testing.assert_array_equal(tracker.reference_q, requested)
    np.testing.assert_array_equal(tracker._consumed_reference_q, first)
    tracker._enable_reference_remainder()  # Idempotence must not erase debt.
    second = tracker.step(requested, first, {}, planner, (), command_guard=step_cap(robot, first))
    assert robot.positions(second)["slide"] == pytest.approx(sign*.004)
    np.testing.assert_array_equal(tracker._consumed_reference_q, requested)
    third = tracker.step(requested, second, {}, planner, (), command_guard=step_cap(robot, second))
    np.testing.assert_array_equal(third, second)
    assert not tracker._consumed_reference_q.flags.writeable


def test_default_keeps_original_requested_reference_feedback_and_clipping(setup):
    robot, _, _ = setup
    tracker = tracker_at(setup, enabled=False)
    start, requested = q_at(robot), q_at(robot, slide=.004)
    first = tracker.step(requested, start, {}, RecordingPlanner(robot), (), command_guard=step_cap(robot, start))
    second = tracker.step(requested, first, {}, RecordingPlanner(robot), (), command_guard=step_cap(robot, first))
    assert robot.positions(first)["slide"] == pytest.approx(.002)
    assert robot.positions(second)["slide"] == pytest.approx(.0024)
    saturated = tracker_at(setup, command=q_at(robot, slide=.999), reference=q_at(robot, slide=.99),
                           enabled=False)
    result = saturated.step(q_at(robot, slide=1.), q_at(robot, slide=.97), {}, RecordingPlanner(robot), ())
    assert robot.positions(result)["slide"] == 1.


def test_consuming_only_feed_forward_preserves_existing_servo_preload(setup):
    robot, _, _ = setup
    start, previous = q_at(robot), q_at(robot, slide=.01)
    tracker = tracker_at(setup, command=previous)
    requested = q_at(robot, slide=.004)
    first = tracker.step(requested, start, {}, RecordingPlanner(robot), (), command_guard=step_cap(robot, previous))
    consumed = tracker._consumed_reference_q
    assert robot.positions(first)["slide"] == pytest.approx(.012)
    assert robot.positions(consumed)["slide"] == pytest.approx(.002)
    assert pin.difference(robot.model, consumed, first)[0] == pytest.approx(.01)
    actual = q_at(robot, slide=.002)  # Ideal plant with the same constant load offset.
    second = tracker.step(requested, actual, {}, RecordingPlanner(robot), (), command_guard=step_cap(robot, first))
    assert robot.positions(second)["slide"] == pytest.approx(.014)
    assert pin.difference(robot.model, tracker._consumed_reference_q, second)[0] == pytest.approx(.01)


@pytest.mark.parametrize("limiting", ["velocity", "tracking"])
def test_velocity_and_tracking_bounds_share_one_consumption_scale_away_from_position_limits(setup, limiting):
    robot, config, limits = setup
    config.max_tracking_error_si = .03 if limiting != "tracking" else .01901
    limits["slide"] = .001 if limiting == "velocity" else 10.
    limits["yaw"] = 10.
    actual = q_at(robot)
    previous, consumed = q_at(robot, slide=.019), q_at(robot, slide=.01)
    requested = q_at(robot, slide=.02, yaw=.02)
    tracker = tracker_at(setup, command=previous, reference=consumed)
    result = tracker.step(requested, actual, {}, RecordingPlanner(robot), ())
    command_delta = pin.difference(robot.model, previous, result)
    ff = pin.difference(robot.model, consumed, requested)
    full_delta = ff+.2*pin.difference(robot.model, actual, consumed)
    yaw = tracker._joints["yaw"]
    alpha = command_delta[yaw.idx_v]/full_delta[yaw.idx_v]
    np.testing.assert_allclose(command_delta, full_delta*alpha, atol=2e-16)
    np.testing.assert_allclose(pin.difference(robot.model, consumed, tracker._consumed_reference_q),
                               ff*alpha, atol=2e-16)
    assert 0. < alpha < 1.
    assert robot.positions(result)["slide"] <= 1.
    assert alpha <= tracker.last_velocity_scale and alpha <= tracker.last_tracking_scale
    if limiting == "tracking":
        assert tracker.last_tracking_scale < tracker.last_velocity_scale
    else:
        assert tracker.last_velocity_scale < tracker.last_tracking_scale


@pytest.mark.parametrize("sign", [-1., 1.])
def test_outward_at_scalar_limit_leaves_feed_forward_debt_unconsumed(setup, sign):
    robot, _, _ = setup
    previous, consumed = q_at(robot, slide=sign), q_at(robot, slide=sign*.99)
    tracker = tracker_at(setup, command=previous, reference=consumed)
    requested = q_at(robot, slide=sign)
    checked = []
    result = tracker.step(requested, q_at(robot, slide=sign*.98), {}, RecordingPlanner(robot), (),
                          command_guard=lambda candidate: checked.append(candidate.copy()))
    np.testing.assert_array_equal(result, previous)
    np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)
    np.testing.assert_array_equal(tracker.reference_q, requested)
    assert len(checked) == 1  # The original zero command is still fully admitted.


@pytest.mark.parametrize("sign", [-1., 1.])
def test_inward_from_scalar_limit_preserves_direction_and_feedback_preload(setup, sign):
    robot, _, _ = setup
    previous, consumed = q_at(robot, slide=sign), q_at(robot, slide=sign*.99)
    tracker = tracker_at(setup, command=previous, reference=consumed)
    requested = q_at(robot, slide=sign*.98)
    result = tracker.step(requested, previous, {}, RecordingPlanner(robot), ())
    assert robot.positions(result)["slide"] == pytest.approx(sign*.988)
    np.testing.assert_array_equal(tracker._consumed_reference_q, requested)


@pytest.mark.parametrize("accepted_exponent", [1, 8])
def test_consumption_includes_the_actual_admission_half(setup, accepted_exponent):
    robot, _, _ = setup
    start, requested = q_at(robot), q_at(robot, slide=.004)
    tracker = tracker_at(setup)
    checked = []

    def guard(candidate):
        checked.append(candidate.copy())
        return None if robot.positions(candidate)["slide"] <= .004/2**accepted_exponent else "positive_rejected"

    result = tracker.step(requested, start, {}, RecordingPlanner(robot), (), command_guard=guard)
    assert len(checked) == accepted_exponent+2
    assert robot.positions(result)["slide"] == pytest.approx(.004/2**accepted_exponent)
    np.testing.assert_array_equal(tracker._consumed_reference_q, result)
    np.testing.assert_array_equal(tracker.reference_q, requested)


def test_eight_rejections_do_not_commit_either_reference_or_command(setup):
    robot, _, _ = setup
    start = q_at(robot)
    tracker = tracker_at(setup)
    checked = []

    def guard(candidate):
        checked.append(candidate.copy())
        return None if np.array_equal(candidate, start) else "positive_rejected"

    with pytest.raises(_FeedbackAdmissionBudgetExhausted) as failure:
        tracker.step(q_at(robot, slide=.004), start, {}, RecordingPlanner(robot), (), command_guard=guard)
    assert failure.value.admission_attempts == len(checked) == 10
    for value in (tracker.command_q, tracker.reference_q, tracker._consumed_reference_q):
        np.testing.assert_array_equal(value, start)
    np.testing.assert_array_equal(robot.pose("wrist").homogeneous, pin.SE3.Identity().homogeneous)


def test_original_segment_failure_preserves_consumed_reference(setup):
    robot, _, _ = setup
    tracker = tracker_at(setup)
    start = q_at(robot)
    with pytest.raises(RuntimeError, match="scene_collision"):
        tracker.step(q_at(robot, slide=.004), start, {}, RecordingPlanner(robot, ("scene_collision",)), ())
    for value in (tracker.command_q, tracker.reference_q, tracker._consumed_reference_q):
        np.testing.assert_array_equal(value, start)


def test_held_coordinates_follow_fresh_measurements_without_consuming_active_debt(setup):
    robot, _, _ = setup
    tracker = tracker_at(setup)
    requested, actual = q_at(robot, slide=.004, jaw=-.08), q_at(robot, jaw=.025)
    planner = RecordingPlanner(robot)
    first = tracker.step(requested, actual, {"jaw": 0.}, planner, (), command_guard=step_cap(robot, actual))
    for value in (first, tracker.reference_q, tracker._consumed_reference_q):
        assert robot.positions(value)["jaw"] == pytest.approx(.025)
    actual = q_at(robot, slide=.002, jaw=.03)
    second = tracker.step(requested, actual, {"jaw": 0.}, planner, (), command_guard=step_cap(robot, actual))
    assert robot.positions(second)["slide"] == pytest.approx(.004)
    for value in (second, tracker.reference_q, tracker._consumed_reference_q):
        assert robot.positions(value)["jaw"] == pytest.approx(.03)
    np.testing.assert_allclose(robot.pose("finger").translation, [.032, .7, 0.])


def test_continuous_reference_debt_uses_the_short_arc_across_pi(setup):
    robot, _, _ = setup
    start, requested = q_at(robot, yaw=np.pi-.002), q_at(robot, yaw=-np.pi+.002)
    tracker = tracker_at(setup, command=start, reference=start)
    first = tracker.step(requested, start, {}, RecordingPlanner(robot), (), command_guard=step_cap(robot, start))
    assert pin.isNormalized(robot.model, first, 1e-12)
    assert abs(pin.difference(robot.model, start, first)[tracker._joints["yaw"].idx_v]) <= .002+1e-12
    second = tracker.step(requested, first, {}, RecordingPlanner(robot), (), command_guard=step_cap(robot, first))
    np.testing.assert_allclose(pin.difference(robot.model, second, requested), 0., atol=1e-15)
    np.testing.assert_allclose(pin.difference(robot.model, tracker._consumed_reference_q, requested), 0., atol=1e-15)


def test_checkpoint_restores_partial_debt_public_request_and_metrics_without_fk_changes(setup):
    robot, _, _ = setup
    tracker = tracker_at(setup)
    start, requested = q_at(robot), q_at(robot, slide=.004)
    first = tracker.step(requested, start, {}, RecordingPlanner(robot), (), command_guard=step_cap(robot, start))
    token = tracker._command_checkpoint()
    assert token.reference_remainder_enabled and not token.consumed_reference_q.flags.writeable
    tracker.step(requested, first, {}, RecordingPlanner(robot, error=.009), ())
    current_fk = robot.pose("wrist").homogeneous.copy()
    tracker._restore_unapplied_command(token)
    np.testing.assert_array_equal(tracker.command_q, first)
    np.testing.assert_array_equal(tracker.reference_q, requested)
    np.testing.assert_array_equal(tracker._consumed_reference_q, first)
    assert tracker.last_tracking_error_m == .001
    np.testing.assert_array_equal(robot.pose("wrist").homogeneous, current_fk)
    with pytest.raises(ValueError, match="current tracker transaction"):
        tracker._restore_unapplied_command(token)


def test_checkpoint_ownership_acknowledgement_and_enable_lifetime(setup):
    tracker = tracker_at(setup)
    token = tracker._command_checkpoint()
    with pytest.raises(ValueError, match="current tracker transaction"):
        copy(tracker)._restore_unapplied_command(token)
    tracker._enable_reference_remainder()
    tracker._acknowledge_command_checkpoint(token)
    assert tracker._reference_remainder_enabled and tracker._unapplied_checkpoint is None
    disabled = tracker_at(setup, enabled=False)
    token = disabled._command_checkpoint()
    with pytest.raises(RuntimeError, match="during a feedback transaction"):
        disabled._enable_reference_remainder()
    disabled._restore_unapplied_command(token)
    assert not disabled._reference_remainder_enabled


def test_meaningful_post_integration_clip_rejects_without_consumption(setup, monkeypatch):
    robot, _, _ = setup
    previous, consumed = q_at(robot, slide=.999), q_at(robot, slide=.99)
    tracker = tracker_at(setup, command=previous, reference=consumed)
    integrate = pin.integrate

    def corrupt_candidate(model, q, velocity):
        result = integrate(model, q, velocity)
        result[tracker._joints["slide"].idx_q] = 1.00001
        return result

    monkeypatch.setattr(pin, "integrate", corrupt_candidate)
    with pytest.raises(RuntimeError, match="common position scale exceeded"):
        tracker.step(q_at(robot, slide=1.), consumed, {}, RecordingPlanner(robot), ())
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, consumed)
    np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)
