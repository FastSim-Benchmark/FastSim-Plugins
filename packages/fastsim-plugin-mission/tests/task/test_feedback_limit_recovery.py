"""Bounded measured-limit recovery preserves unapplied reference debt.

The constant-load scalar plant is a deterministic toy, not native robot
reconstruction, force evidence or proof of physical recovery.
"""

from itertools import pairwise

import pytest
from tests.task import test_feedback_joint_tracker as fixtures

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.motions.feedback_joint_tracker import (
    FeedbackJointTracker,
    _FeedbackAdmissionBudgetExhausted,
)

np = fixtures.np
pin = fixtures.pin
setup = fixtures.setup
q_at = fixtures.q_at


def at_bound(setup, sign, *, excess=.0001, debt=.001, enabled=True, dt=.1):
    robot, config, limits = setup
    config.dt = dt
    previous = q_at(robot, slide=sign)
    consumed = q_at(robot, slide=sign*(1-debt))
    reference = q_at(robot, slide=sign)
    actual = q_at(robot, slide=sign*(1+excess))
    tracker = FeedbackJointTracker(robot, config, limits, previous, consumed)
    if enabled:
        tracker._enable_reference_remainder()
    return tracker, actual, reference, previous, consumed


@pytest.mark.parametrize("sign", [-1., 1.])
def test_outside_scalar_limit_cannot_be_deadlocked_by_outward_unconsumed_feedforward(setup, sign):
    robot, config, _ = setup
    tracker, actual, reference, previous, consumed = at_bound(setup, sign)
    robot.update(actual)
    expected = robot.pose("wrist").homogeneous.copy()
    checked = []
    result = tracker.step(reference, actual, {}, BoundedFramePlanner(robot, None, config), (),
                          command_guard=lambda candidate: checked.append(candidate.copy()))
    assert sign*(robot.positions(result)["slide"]-sign) < 0.
    assert robot.positions(result)["slide"] == pytest.approx(sign-sign*.0001)
    np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)
    np.testing.assert_array_equal(tracker.reference_q, reference)
    assert len(checked) == 1 and robot.positions(previous)["slide"] == sign
    np.testing.assert_array_equal(robot.pose("wrist").homogeneous, expected)


@pytest.mark.parametrize("sign", [-1., 1.])
@pytest.mark.parametrize("dt", [.02, .1, .5])
def test_unit_recovery_is_independent_of_dt_and_other_axis_keeps_its_feedforward(setup, sign, dt):
    robot, config, _ = setup
    tracker, actual, reference, _, consumed = at_bound(setup, sign, dt=dt)
    reference = q_at(robot, slide=sign, yaw=.001)
    result = tracker.step(reference, actual, {}, BoundedFramePlanner(robot, None, config), ())
    assert robot.positions(result)["slide"] == pytest.approx(sign-sign*.0001, rel=0., abs=1e-15)
    assert robot.positions(result)["yaw"] == pytest.approx(.001)
    assert robot.positions(tracker._consumed_reference_q)["slide"] == robot.positions(consumed)["slide"]
    assert robot.positions(tracker._consumed_reference_q)["yaw"] == pytest.approx(.001)


@pytest.mark.parametrize("sign", [-1., 1.])
def test_unit_recovery_remains_inward_when_the_applied_command_is_already_inside(setup, sign):
    robot, config, limits = setup
    config.dt = .1
    previous = q_at(robot, slide=sign*(1.-.0002))
    consumed = q_at(robot, slide=sign*(1.-.001))
    actual, reference = q_at(robot, slide=sign*(1.+.0001)), q_at(robot, slide=sign)
    tracker = FeedbackJointTracker(robot, config, limits, previous, consumed)
    tracker._enable_reference_remainder()
    result = tracker.step(reference, actual, {}, BoundedFramePlanner(robot, None, config), ())
    assert robot.positions(result)["slide"] == pytest.approx(sign*(1.-.0003), rel=0., abs=1e-15)
    assert sign*float(pin.difference(robot.model, previous, result)[0]) < 0.
    np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)
    np.testing.assert_array_equal(tracker.reference_q, reference)


@pytest.mark.parametrize("sign", [-1., 1.])
@pytest.mark.parametrize("excess", [0., -.0001])
def test_legal_measurements_keep_the_original_outward_saturation_behavior(setup, sign, excess):
    robot, config, _ = setup
    tracker, actual, reference, previous, consumed = at_bound(setup, sign, excess=excess)
    result = tracker.step(reference, actual, {}, BoundedFramePlanner(robot, None, config), ())
    np.testing.assert_array_equal(result, previous)
    np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)


def test_default_mode_retains_its_original_clipped_feedforward_behavior(setup):
    robot, config, _ = setup
    tracker, actual, reference, previous, _ = at_bound(setup, 1., enabled=False)
    result = tracker.step(reference, actual, {}, BoundedFramePlanner(robot, None, config), ())
    np.testing.assert_array_equal(result, previous)
    np.testing.assert_array_equal(tracker._consumed_reference_q, reference)


@pytest.mark.parametrize("dt", [.02, .1, .5])
def test_continuous_feedback_keeps_the_original_gain_while_the_finite_axis_recovers(setup, dt):
    robot, config, _ = setup
    tracker, _, _, _, _ = at_bound(setup, 1., dt=dt)
    actual, reference = q_at(robot, slide=1.0001, yaw=.02), q_at(robot, slide=1., yaw=.01)
    result = tracker.step(reference, actual, {}, BoundedFramePlanner(robot, None, config), ())
    assert robot.positions(result)["yaw"] == pytest.approx(.01-min(1., 4*dt)*.02)
    assert robot.positions(tracker._consumed_reference_q)["yaw"] == pytest.approx(.01)


@pytest.mark.parametrize("reason", ["large_raw", "held", "invalid_previous", "nonfinite"])
def test_recovery_never_exempts_an_original_rejection_or_commits_history(setup, reason):
    robot, config, _ = setup
    tracker, actual, reference, previous, consumed = at_bound(
        setup, 1., excess=.003 if reason == "large_raw" else .0001,
    )
    held = {"slide": 1.} if reason == "held" else {}
    if reason == "invalid_previous":
        tracker._command_q = q_at(robot, slide=1.001)
        previous = tracker.command_q.copy()
    if reason == "nonfinite":
        actual = actual.copy()
        actual[0] = float("nan")
    else:
        robot.update(actual)
    pose = robot.pose("wrist").homogeneous.copy()
    expected = {"large_raw": "segment rejected", "held": "segment rejected",
                "invalid_previous": "position scale", "nonfinite": "finite"}
    with pytest.raises((RuntimeError, ValueError), match=expected[reason]):
        tracker.step(reference, actual, held, BoundedFramePlanner(robot, None, config), ())
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)
    np.testing.assert_array_equal(robot.pose("wrist").homogeneous, pose)


@pytest.mark.parametrize("limiting", ["velocity", "tracking"])
def test_original_common_scale_limits_the_recovery_and_the_other_axis_together(setup, limiting):
    robot, config, limits = setup
    if limiting == "velocity":
        limits["slide"] = .00001
    else:
        config.max_tracking_error_si = .00012
    tracker, actual, _, previous, consumed = at_bound(setup, 1.)
    reference = q_at(robot, slide=1., yaw=.001)
    result = tracker.step(reference, actual, {}, BoundedFramePlanner(robot, None, config), ())
    tangent = pin.difference(robot.model, previous, result)
    slide = robot.model.joints[robot.model.getJointId("slide")]
    yaw = robot.model.joints[robot.model.getJointId("yaw")]
    alpha = float(tangent[slide.idx_v])/(-.0001)
    assert 0. < alpha < 1.
    assert tangent[yaw.idx_v] == pytest.approx(.001*alpha)
    assert robot.positions(tracker._consumed_reference_q)["slide"] == robot.positions(consumed)["slide"]
    assert robot.positions(tracker._consumed_reference_q)["yaw"] == pytest.approx(.001*alpha)
    assert tracker.last_command_error_si <= config.max_tracking_error_si
    scale = tracker.last_velocity_scale if limiting == "velocity" else tracker.last_tracking_scale
    assert alpha == pytest.approx(scale)


def test_admission_halving_preserves_feedback_direction_and_unconsumed_debt(setup):
    robot, config, _ = setup
    tracker, actual, reference, _, consumed = at_bound(setup, 1.)
    checked = []

    def guard(candidate):
        checked.append(candidate.copy())
        return "shorten" if 1.-robot.positions(candidate)["slide"] > .000051 else None

    result = tracker.step(reference, actual, {}, BoundedFramePlanner(robot, None, config), (), command_guard=guard)
    assert len(checked) == 3
    assert robot.positions(result)["slide"] == pytest.approx(1.-.00005)
    np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)


def test_all_eight_halves_still_reject_without_adding_recovery_state(setup):
    robot, config, _ = setup
    tracker, actual, reference, previous, consumed = at_bound(setup, 1.)
    checked = []

    def guard(candidate):
        checked.append(candidate.copy())
        return None if np.array_equal(candidate, previous) else "recovery_refused"

    with pytest.raises(_FeedbackAdmissionBudgetExhausted) as failure:
        tracker.step(reference, actual, {}, BoundedFramePlanner(robot, None, config), (), command_guard=guard)
    assert failure.value.admission_attempts == len(checked) == 10
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)


@pytest.mark.parametrize("outcome", ["complete", "zero", "partial", "unknown"])
def test_recovery_reference_window_retains_original_settlement_authority(setup, outcome):
    robot, config, _ = setup
    tracker, actual, reference, previous, consumed = at_bound(setup, 1.)
    token = tracker._command_checkpoint()
    candidate = tracker.step(reference, actual, {}, BoundedFramePlanner(robot, None, config), ())
    proposal = tracker._stage_reference_window(token)
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)
    if outcome == "complete":
        tracker._commit_reference_window(proposal)
        np.testing.assert_array_equal(tracker.command_q, candidate)
        np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)
        with pytest.raises(ValueError):
            tracker._commit_reference_window(proposal)
    elif outcome == "zero":
        tracker._restore_reference_window(proposal)
        np.testing.assert_array_equal(tracker.command_q, previous)
        assert tracker.last_velocity_scale is None and tracker.last_tracking_scale is None
        retry = tracker.step(reference, actual, {}, BoundedFramePlanner(robot, None, config), ())
        np.testing.assert_array_equal(retry, candidate)
    else:
        tracker._invalidate_reference_window(proposal)
        np.testing.assert_array_equal(tracker.command_q, previous)
        with pytest.raises(RuntimeError, match="unknown"):
            tracker.step(reference, actual, {}, BoundedFramePlanner(robot, None, config), ())
    np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)


def test_recorded_scalar_magnitude_converges_in_a_bounded_constant_load_toy(setup):
    robot, config, limits = setup
    config.dt = .1
    joint = robot.model.joints[robot.model.getJointId("slide")]
    upper, offset = 1.3823100000000001, 5.415386199936201e-5
    robot.model.upperPositionLimit[joint.idx_q] = upper
    previous, consumed = q_at(robot, slide=upper), q_at(robot, slide=upper-.001)
    reference, actual = previous.copy(), q_at(robot, slide=upper+offset)
    tracker = FeedbackJointTracker(robot, config, limits, previous, consumed)
    tracker._enable_reference_remainder()
    planner = BoundedFramePlanner(robot, None, config)
    errors = []
    for _ in range(32):
        command = tracker.step(reference, actual, {}, planner, ())
        assert robot.positions(command)["slide"] < upper
        np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)
        actual = q_at(robot, slide=robot.positions(command)["slide"]+offset)
        errors.append(robot.positions(actual)["slide"]-upper)
        if planner.joint_limit_status(actual) is None:
            break
    assert errors[-1] < 1e-10 and errors[-1] < offset/100000
    assert all(later <= earlier for earlier, later in pairwise(errors))
