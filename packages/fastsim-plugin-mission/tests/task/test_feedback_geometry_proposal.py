"""Bounded geometry proposals still require the original command admission."""

from dataclasses import replace

import pytest
from tests.task import test_feedback_joint_tracker as fixtures
from tests.task import test_serial_consumed_reference_optin as execution_fixtures

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.motions.feedback_joint_tracker import (
    FeedbackJointTracker,
    _FeedbackAdmissionBudgetExhausted,
)

np = fixtures.np
pin = fixtures.pin
setup = fixtures.setup
q_at = fixtures.q_at
scene = execution_fixtures.scene
release_scene = execution_fixtures.release_scene
serial_scene = execution_fixtures.serial_scene
shared_carrier_scene = execution_fixtures.shared_carrier_scene
controller = execution_fixtures.controller
parking_prepared = execution_fixtures.parking_prepared
entry_prepared = execution_fixtures.entry_prepared
entering = execution_fixtures.entering


class GeometryPlanner(fixtures.RecordingPlanner):
    def __init__(self, robot, config):
        super().__init__(robot)
        self.bounds = BoundedFramePlanner(robot, None, config)
        self.measures = []

    def geometry_deviation(self, start, end):
        result = self.bounds.geometry_deviation(start, end)
        self.measures.append((start.copy(), end.copy(), result))
        return result


def tracker_at(setup, *, previous=None, consumed=None, proposal=True):
    robot, config, limits = setup
    limits.update(slide=10., yaw=10.)
    config.max_tracking_error_si = .5
    previous = q_at(robot) if previous is None else previous
    consumed = previous if consumed is None else consumed
    tracker = FeedbackJointTracker(robot, config, limits, previous, consumed)
    tracker._enable_reference_remainder()
    if proposal:
        tracker._enable_geometry_proposal(config.alignment_tolerance_m)
    return tracker


def test_rotating_colliders_use_second_measured_correction_before_full_admission(setup):
    robot, config, _ = setup
    start, requested = q_at(robot), q_at(robot, yaw=.2)
    tracker = tracker_at(setup)
    planner = GeometryPlanner(robot, config)
    checked = []

    def guard(candidate):
        step = planner.bounds.geometry_deviation(start, candidate)
        checked.append(step)
        return None if step <= config.alignment_tolerance_m else "entry_drive_geometry_step"

    result = tracker.step(requested, start, {}, planner, (), command_guard=guard)
    # Real full-collider FK has the rotation chord's curvature. One linear
    # ratio remains above the limit; the bounded second proposal stays near it.
    assert planner.measures[0][2] > config.alignment_tolerance_m
    assert planner.measures[1][2] > config.alignment_tolerance_m
    assert len(planner.measures) == 3  # Two proposals and the original tracking metric.
    assert len(checked) == 1
    assert .99*config.alignment_tolerance_m < checked[0] <= config.alignment_tolerance_m
    assert len(planner.segments) == 2
    np.testing.assert_array_equal(tracker.reference_q, requested)
    np.testing.assert_allclose(pin.difference(robot.model, tracker._consumed_reference_q, result), 0., atol=1e-15)
    np.testing.assert_array_equal(robot.pose("wrist").homogeneous, pin.SE3.Identity().homogeneous)


def test_proposal_already_within_limit_is_not_resized(setup):
    robot, config, _ = setup
    tracker = tracker_at(setup)
    start, requested = q_at(robot), q_at(robot, slide=.001)
    planner = GeometryPlanner(robot, config)
    result = tracker.step(requested, start, {}, planner, ())
    assert len(planner.measures) == 2
    np.testing.assert_array_equal(result, requested)
    np.testing.assert_array_equal(tracker._consumed_reference_q, requested)


def test_metric_proposals_do_not_bypass_nonmonotonic_guard_or_add_attempts(setup):
    robot, _, _ = setup
    tracker = tracker_at(setup)
    start = q_at(robot)
    planner = fixtures.RecordingPlanner(robot, error=.004)
    checked = []

    def guard(candidate):
        checked.append(candidate.copy())
        return None if np.array_equal(candidate, start) else "nonmonotonic_geometry_rejected"

    with pytest.raises(_FeedbackAdmissionBudgetExhausted) as failed:
        tracker.step(q_at(robot, slide=.02), start, {}, planner, (), command_guard=guard)
    assert len(checked) == failed.value.admission_attempts == 10
    for value in (tracker.command_q, tracker.reference_q, tracker._consumed_reference_q):
        np.testing.assert_array_equal(value, start)


@pytest.mark.parametrize("metric", [float("nan"), float("inf"), -1.])
def test_invalid_proposal_metric_is_fatal_before_guard_and_preserves_history(setup, metric):
    robot, _, _ = setup
    start, actual = q_at(robot), q_at(robot, slide=.001)
    tracker = tracker_at(setup)
    checked = []
    robot.update(actual)
    measured_pose = robot.pose("wrist").homogeneous.copy()
    with pytest.raises(RuntimeError, match="invalid geometry proposal deviation"):
        tracker.step(q_at(robot, slide=.02), actual, {}, fixtures.RecordingPlanner(robot, error=metric), (),
                     command_guard=lambda candidate: checked.append(candidate.copy()))
    assert checked == []
    for value in (tracker.command_q, tracker.reference_q, tracker._consumed_reference_q):
        np.testing.assert_array_equal(value, start)
    np.testing.assert_array_equal(robot.pose("wrist").homogeneous, measured_pose)


def test_initial_aliased_tangent_cannot_be_repaired_by_geometry_sizing(setup):
    robot, config, limits = setup
    config.max_tracking_error_si = 10.
    limits["yaw"] = 100.
    start, actual = q_at(robot), q_at(robot, yaw=-3.)
    tracker = FeedbackJointTracker(robot, config, limits, start, start)
    tracker._enable_reference_remainder()
    tracker._enable_geometry_proposal(config.alignment_tolerance_m)
    planner = GeometryPlanner(robot, config)
    with pytest.raises(RuntimeError, match="common increment changed direction on its manifold"):
        tracker.step(q_at(robot, yaw=3.), actual, {}, planner, ())
    assert planner.measures == [] and planner.segments == []
    np.testing.assert_array_equal(tracker._consumed_reference_q, start)


def test_position_projection_proposals_and_admitted_half_share_consumption_and_restore(setup):
    robot, config, _ = setup
    previous, consumed = q_at(robot, slide=.999), q_at(robot, slide=.99)
    requested = q_at(robot, slide=1., yaw=.02)
    tracker = tracker_at(setup, previous=previous, consumed=consumed)
    planner = GeometryPlanner(robot, config)
    token = tracker._command_checkpoint()
    checked = []

    def guard(candidate):
        checked.append(candidate.copy())
        full = pin.difference(robot.model, previous, checked[0])
        delta = pin.difference(robot.model, previous, candidate)
        return None if np.max(np.abs(delta)) <= .75*np.max(np.abs(full)) else "positive_rejected"

    result = tracker.step(requested, consumed, {}, planner, (), command_guard=guard)
    assert len(checked) == 3
    assert planner.bounds.geometry_deviation(previous, checked[0]) <= config.alignment_tolerance_m
    np.testing.assert_allclose(pin.difference(robot.model, consumed, tracker._consumed_reference_q),
                               pin.difference(robot.model, previous, result), atol=2e-16)
    np.testing.assert_array_equal(tracker.reference_q, requested)
    measured_pose = robot.pose("wrist").homogeneous.copy()
    tracker._restore_unapplied_command(token)
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, consumed)
    np.testing.assert_array_equal(tracker._consumed_reference_q, consumed)
    np.testing.assert_array_equal(robot.pose("wrist").homogeneous, measured_pose)
    assert tracker._geometry_proposal_limit == config.alignment_tolerance_m


@pytest.mark.parametrize("remainder", [False, True])
def test_no_private_proposal_optin_keeps_only_original_tracking_metric(setup, remainder):
    robot, config, limits = setup
    start, requested = q_at(robot), q_at(robot, slide=.004)
    tracker = FeedbackJointTracker(robot, config, limits, start, start)
    if remainder:
        tracker._enable_reference_remainder()
    planner = GeometryPlanner(robot, config)
    result = tracker.step(requested, start, {}, planner, ())
    assert len(planner.measures) == 1
    np.testing.assert_array_equal(result, requested)


def test_enable_requires_idle_remainder_and_fixed_positive_finite_limit(setup):
    robot, config, limits = setup
    start = q_at(robot)
    tracker = FeedbackJointTracker(robot, config, limits, start, start)
    with pytest.raises(RuntimeError, match="enabled, idle"):
        tracker._enable_geometry_proposal(.002)
    tracker._enable_reference_remainder()
    with pytest.raises(ValueError, match="positive finite"):
        tracker._enable_geometry_proposal(float("nan"))
    token = tracker._command_checkpoint()
    with pytest.raises(RuntimeError, match="enabled, idle"):
        tracker._enable_geometry_proposal(.002)
    tracker._restore_unapplied_command(token)
    tracker._enable_geometry_proposal(.002)
    tracker._enable_geometry_proposal(.002)
    with pytest.raises(RuntimeError, match="already fixed"):
        tracker._enable_geometry_proposal(.003)


@pytest.mark.parametrize("phase", ["enter", "withdraw"])
def test_host_enables_proposals_only_for_new_certified_entry_tracker(entering, monkeypatch, phase):
    execution, policy, state, _ = entering
    policy.phase = phase
    enabled = []
    enable = FeedbackJointTracker._enable_geometry_proposal

    def recorded(tracker, maximum):
        enabled.append((tracker, maximum))
        return enable(tracker, maximum)

    monkeypatch.setattr(FeedbackJointTracker, "_enable_geometry_proposal", recorded)
    execution.step(state)
    tracker = execution._transfer_tracker
    expected = [(tracker, execution.config.alignment_tolerance_m)] if phase == "enter" else []
    assert enabled == expected
    execution.step(replace(state, timestamp=state.timestamp+execution.config.dt))
    assert execution._transfer_tracker is tracker and enabled == expected
