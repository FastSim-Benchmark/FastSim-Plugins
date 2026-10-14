"""Task admission precedes feedback history commit and bounds any backtracking."""

import asyncio

import pytest
from tests.task import test_feedback_joint_tracker as fixtures

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.motions.cartesian_frame_plan import validate_cartesian_path
from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker

np = fixtures.np
pin = fixtures.pin
coal = fixtures.coal
native = fixtures.native
setup = fixtures.setup
q_at = fixtures.q_at
RecordingPlanner = fixtures.RecordingPlanner


def test_full_rejection_and_half_acceptance_commit_once_with_preload_and_full_reference(setup):
    robot, config, limits = setup
    actual, previous = q_at(robot), q_at(robot, slide=.01)
    reference = q_at(robot, slide=.02)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    planner = RecordingPlanner(robot)
    checked = []

    def guard(candidate):
        checked.append(candidate.copy())
        np.testing.assert_array_equal(tracker.command_q, previous)
        np.testing.assert_array_equal(tracker.reference_q, actual)
        return "strict_scene" if robot.positions(candidate)["slide"] > .025 else None

    accepted = tracker.step(reference, actual, {}, planner, (), command_guard=guard)
    assert [robot.positions(q)["slide"] for q in checked] == pytest.approx([.03, .01, .02])
    assert robot.positions(accepted)["slide"] == pytest.approx(.02)
    np.testing.assert_array_equal(tracker.command_q, accepted)
    np.testing.assert_array_equal(tracker.reference_q, reference)
    assert not tracker.command_q.flags.writeable and not tracker.reference_q.flags.writeable
    assert [row[-1] for row in planner.segments] == [False, True]*3
    np.testing.assert_allclose(robot.pose("wrist").translation, [0., 0., 0.])


def test_an_unsafe_previous_command_rejects_without_trying_any_shorter_increment(setup):
    robot, config, limits = setup
    actual, previous = q_at(robot, slide=.001), q_at(robot, slide=.01)
    reference = q_at(robot, slide=.02)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    checked = []

    def reject(candidate):
        checked.append(candidate.copy())
        return "unsafe_previous" if np.array_equal(candidate, previous) else "unsafe_full"

    with pytest.raises(RuntimeError, match="unsafe_previous"):
        tracker.step(reference, actual, {}, RecordingPlanner(robot), (), command_guard=reject)
    assert len(checked) == 2
    np.testing.assert_array_equal(checked[-1], previous)
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, actual)
    np.testing.assert_allclose(robot.pose("wrist").translation, [.001, 0., 0.])


def test_eight_positive_trials_exhaust_without_silently_committing_the_safe_zero_increment(setup):
    robot, config, limits = setup
    actual = q_at(robot)
    reference = q_at(robot, slide=.02)
    tracker = FeedbackJointTracker(robot, config, limits, actual, actual)
    planner = RecordingPlanner(robot)
    checked = []

    def guard(candidate):
        checked.append(float(robot.positions(candidate)["slide"]))
        return None if np.array_equal(candidate, actual) else "positive_motion_blocked"

    with pytest.raises(RuntimeError, match="budget exhausted"):
        tracker.step(reference, actual, {}, planner, (), command_guard=guard)
    assert checked == pytest.approx([.02, 0., *(.02/2**index for index in range(1, 9))])
    assert len(planner.segments) == 20
    np.testing.assert_array_equal(tracker.command_q, actual)
    np.testing.assert_array_equal(tracker.reference_q, actual)
    np.testing.assert_allclose(robot.pose("wrist").translation, [0., 0., 0.])


def test_real_strict_scene_collision_shortens_only_after_the_previous_geometry_is_clear(setup):
    from fastsim_wholebody_qp.model import distance

    robot, config, limits = setup
    config.safe_distance = .002
    actual = q_at(robot)
    reference = q_at(robot, slide=.025)
    tracker = FeedbackJointTracker(robot, config, limits, actual, actual)
    planner = BoundedFramePlanner(robot, None, config)
    obstacle = native.Obstacle("door_handle", coal.Box(.002, .1, .1),
                               pin.SE3(np.eye(3), np.array([.437, 0., 0.])))
    checked = []

    def guard(candidate):
        reason = validate_cartesian_path(
            planner, (actual, candidate), (obstacle,), {}, steady_targets={},
            strict_tool_frames=("wrist", "finger"),
        )
        checked.append((candidate.copy(), reason))
        return reason

    accepted = tracker.step(reference, actual, {}, planner, (obstacle,), command_guard=guard)
    assert checked[0][1] == "strict_tool_scene_clearance:wrist:door_handle"
    assert checked[1][1] is None and checked[2][1] is None
    assert robot.positions(accepted)["slide"] == pytest.approx(.0125)
    wrist = next(item for item in robot.geometry.geometryObjects
                 if robot.model.frames[item.parentFrame].name == "wrist")
    robot.update(checked[0][0])
    pose = robot.data.oMi[wrist.parentJoint]*wrist.placement
    assert distance(wrist.geometry, pose, obstacle.shape, obstacle.pose)[0] < config.safe_distance
    robot.update(accepted)
    pose = robot.data.oMi[wrist.parentJoint]*wrist.placement
    assert distance(wrist.geometry, pose, obstacle.shape, obstacle.pose)[0] >= config.safe_distance
    np.testing.assert_array_equal(tracker.reference_q, reference)


def test_one_uniform_manifold_scale_preserves_continuous_yaw_and_preload(setup):
    robot, config, limits = setup
    limits["yaw"] = 2.
    actual = q_at(robot, yaw=np.pi-.02)
    previous = q_at(robot, slide=.01, yaw=np.pi-.01)
    reference = q_at(robot, slide=.02, yaw=-np.pi+.02)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    checked = []

    def guard(candidate):
        delta = pin.difference(robot.model, previous, candidate)
        checked.append(delta.copy())
        return "large_increment" if np.max(np.abs(delta)) > .021 else None

    accepted = tracker.step(reference, actual, {}, RecordingPlanner(robot), (), command_guard=guard)
    assert len(checked) == 3
    np.testing.assert_allclose(pin.difference(robot.model, previous, accepted), checked[0]*.5, atol=1e-12)
    assert pin.isNormalized(robot.model, accepted, 1e-12)
    assert robot.positions(accepted)["yaw"] == pytest.approx(-np.pi+.01)
    np.testing.assert_array_equal(tracker.reference_q, reference)


def test_all_trials_keep_held_geometry_at_the_raw_measurement(setup):
    robot, config, limits = setup
    initial, actual = q_at(robot, jaw=.005), q_at(robot, jaw=.025)
    reference = q_at(robot, slide=.01, jaw=-.08)
    tracker = FeedbackJointTracker(robot, config, limits, initial, q_at(robot))
    planner = RecordingPlanner(robot)
    checked = []

    def guard(candidate):
        checked.append(candidate.copy())
        assert robot.positions(candidate)["jaw"] == .025
        return "shorter_needed" if robot.positions(candidate)["slide"] > .006 else None

    accepted = tracker.step(reference, actual, {"jaw": 0.}, planner, (), command_guard=guard)
    assert robot.positions(accepted)["slide"] == pytest.approx(.005)
    assert robot.positions(tracker.reference_q)["slide"] == .01
    assert robot.positions(tracker.reference_q)["jaw"] == .025
    for start, end, _, held, _ in planner.segments:
        assert held == {"jaw": .025}
        assert robot.positions(start)["jaw"] == .025 and robot.positions(end)["jaw"] == .025
    assert len(checked) == 3
    np.testing.assert_allclose(robot.pose("finger").translation, [.025, .7, 0.])


def test_backtracking_does_not_expand_tracking_or_velocity_limits(setup):
    robot, config, limits = setup
    config.max_tracking_error_si = .01
    actual, previous = q_at(robot), q_at(robot, slide=.00998)
    reference = q_at(robot, slide=.4)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)

    def guard(candidate):
        return "shorter_needed" if robot.positions(candidate)["slide"] > .009988 else None

    accepted = tracker.step(reference, actual, {}, RecordingPlanner(robot), (), command_guard=guard)
    assert .00998 < robot.positions(accepted)["slide"] <= .009988
    delta = pin.difference(robot.model, previous, accepted)
    for name, speed in limits.items():
        joint = robot.model.joints[robot.model.getJointId(name)]
        assert abs(delta[joint.idx_v]) <= speed*config.dt+1e-12
    assert np.max(np.abs(pin.difference(robot.model, actual, accepted))) <= config.max_tracking_error_si
    np.testing.assert_array_equal(tracker.reference_q, reference)


def test_projected_limit_remains_legal_for_each_trial_and_does_not_accumulate_windup(setup):
    robot, config, limits = setup
    actual, previous = q_at(robot, slide=.97), q_at(robot, slide=.999)
    old_reference, reference = q_at(robot, slide=.99), q_at(robot, slide=1.)
    tracker = FeedbackJointTracker(robot, config, limits, previous, old_reference)
    checked = []

    def guard(candidate):
        checked.append(candidate.copy())
        assert robot.positions(candidate)["slide"] <= 1.
        return "shorter_needed" if robot.positions(candidate)["slide"] > .9994 else None

    accepted = tracker.step(reference, actual, {}, RecordingPlanner(robot), (), command_guard=guard)
    assert robot.positions(accepted)["slide"] == pytest.approx(.99925)
    assert len(checked) == 4
    np.testing.assert_array_equal(tracker.reference_q, reference)


@pytest.mark.parametrize("value", [False, 0, {}, ["reason"], ""])
def test_invalid_guard_result_is_fatal_and_does_not_change_history(setup, value):
    robot, config, limits = setup
    actual, previous = q_at(robot, slide=.001), q_at(robot, slide=.01)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    with pytest.raises(ValueError, match="guard"):
        tracker.step(q_at(robot, slide=.02), actual, {}, RecordingPlanner(robot), (),
                     command_guard=lambda candidate: value)
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, actual)
    np.testing.assert_allclose(robot.pose("wrist").translation, [.001, 0., 0.])


@pytest.mark.parametrize("failure_type", [LookupError, asyncio.CancelledError])
def test_guard_exception_propagates_without_turning_it_into_another_trial(setup, failure_type):
    robot, config, limits = setup
    actual, previous = q_at(robot, slide=.001), q_at(robot, slide=.01)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    failure = failure_type("capture identity changed")
    checked = []

    def guard(candidate):
        checked.append(candidate)
        robot.update(q_at(robot, slide=.8))
        raise failure

    with pytest.raises(failure_type) as error:
        tracker.step(q_at(robot, slide=.02), actual, {}, RecordingPlanner(robot), (), command_guard=guard)
    assert error.value is failure and len(checked) == 1
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, actual)
    np.testing.assert_allclose(robot.pose("wrist").translation, [.001, 0., 0.])


def test_a_rejected_nominal_reference_cannot_be_fixed_by_shortening_the_drive_command(setup):
    robot, config, limits = setup
    actual, previous = q_at(robot), q_at(robot, slide=.001)
    reference = q_at(robot, slide=.0021)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    planner = BoundedFramePlanner(robot, None, config)
    robot.update(actual)
    original_hold = robot.pose("wrist").copy()
    checked = []

    def guard(candidate):
        checked.append(candidate.copy())
        return validate_cartesian_path(
            planner, (actual, reference), (), {}, steady_targets={"wrist": original_hold},
            strict_tool_frames=("wrist", "finger"),
        )

    with pytest.raises(RuntimeError, match="steady_frame_pose:wrist"):
        tracker.step(reference, actual, {}, planner, (), command_guard=guard)
    assert len(checked) == 2
    np.testing.assert_array_equal(checked[-1], previous)
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, actual)
    np.testing.assert_array_equal(robot.pose("wrist").homogeneous, original_hold.homogeneous)


def test_changed_raw_collision_refuses_a_geometrically_safe_previous_endpoint(setup):
    robot, config, limits = setup
    config.safe_distance = .002
    actual, previous = q_at(robot), q_at(robot, slide=-.01)
    reference = q_at(robot, slide=-.02)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    planner = BoundedFramePlanner(robot, None, config)
    obstacle = native.Obstacle("changed_handle", coal.Box(.002, .1, .1),
                               pin.SE3(np.eye(3), np.array([.412, 0., 0.])))
    checked = []

    def guard(candidate):
        checked.append(candidate.copy())
        return validate_cartesian_path(
            planner, (actual, candidate), (obstacle,), {}, steady_targets={},
            strict_tool_frames=("wrist", "finger"),
        )

    assert validate_cartesian_path(planner, (previous,), (obstacle,), {}, steady_targets={},
                                   strict_tool_frames=("wrist", "finger")) is None
    with pytest.raises(RuntimeError, match="strict_tool_scene_clearance:wrist:changed_handle"):
        tracker.step(reference, actual, {}, planner, (obstacle,), command_guard=guard)
    assert len(checked) == 2
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, actual)
    np.testing.assert_allclose(robot.pose("wrist").translation, [0., 0., 0.])


def test_next_capture_finishes_the_same_full_reference_after_a_shortened_command(setup):
    robot, config, limits = setup
    actual, previous = q_at(robot), q_at(robot, slide=.01)
    reference = q_at(robot, slide=.03)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    planner = BoundedFramePlanner(robot, None, config)
    first = tracker.step(reference, actual, {}, planner, (), command_guard=lambda q: (
        "shorter_needed" if robot.positions(q)["slide"] > .03 else None))
    assert robot.positions(first)["slide"] == pytest.approx(.0225)
    np.testing.assert_array_equal(tracker.reference_q, reference)
    second = tracker.step(reference, first, {}, planner, (), command_guard=lambda q: None)
    assert robot.positions(first)["slide"] < robot.positions(second)["slide"] < .03
    for _ in range(40):
        second = tracker.step(reference, second, {}, planner, (), command_guard=lambda q: None)
    assert robot.positions(second)["slide"] == pytest.approx(.03, abs=2e-6)
    np.testing.assert_array_equal(tracker.reference_q, reference)


def test_existing_previous_tracking_violation_is_not_repaired_by_the_new_guard(setup):
    robot, config, limits = setup
    config.max_tracking_error_si = .05
    actual, previous = q_at(robot), q_at(robot, slide=.06)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    checked = []
    with pytest.raises(RuntimeError, match="previous command tracking error"):
        tracker.step(q_at(robot, slide=-.02), actual, {}, RecordingPlanner(robot), (),
                     command_guard=lambda candidate: checked.append(candidate))
    assert not checked
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, actual)
