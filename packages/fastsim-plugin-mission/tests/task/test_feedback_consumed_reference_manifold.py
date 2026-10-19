"""A consumed reference preserves the admitted joint-manifold direction.

RobotModel FK and Pinocchio integration are real. The recording planner below
isolates reference bookkeeping; these tests do not represent a physical servo
or replace the production scene and task guards.
"""

import pytest
from tests.task import test_feedback_joint_tracker as fixtures

from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker

np = fixtures.np
pin = fixtures.pin
setup = fixtures.setup
q_at = fixtures.q_at
RecordingPlanner = fixtures.RecordingPlanner


def difference(robot, first, second, name):
    joint = robot.model.joints[robot.model.getJointId(name)]
    return float(pin.difference(robot.model, first, second)[joint.idx_v])


@pytest.mark.parametrize("sign", [-1., 1.])
def test_shortened_consumption_keeps_the_short_arc_across_pi(setup, sign):
    robot, config, limits = setup
    limits["yaw"] = 10.
    previous = q_at(robot, yaw=sign*(np.pi-.02))
    requested = q_at(robot, yaw=sign*(-np.pi+.02))
    tracker = FeedbackJointTracker(robot, config, limits, previous, previous)
    tracker._enable_reference_remainder()
    planner = RecordingPlanner(robot)
    checked = []

    def guard(candidate):
        checked.append(candidate.copy())
        np.testing.assert_array_equal(tracker.command_q, previous)
        np.testing.assert_array_equal(tracker._consumed_reference_q, previous)
        return "shorten_yaw" if abs(difference(robot, previous, candidate, "yaw")) > .021 else None

    accepted = tracker.step(requested, previous, {}, planner, (), command_guard=guard)
    assert len(checked) == 3
    assert difference(robot, previous, checked[0], "yaw") == pytest.approx(sign*.04)
    assert difference(robot, previous, accepted, "yaw") == pytest.approx(sign*.02)
    assert difference(robot, previous, tracker._consumed_reference_q, "yaw") == pytest.approx(sign*.02)
    assert difference(robot, tracker._consumed_reference_q, requested, "yaw") == pytest.approx(sign*.02)
    assert pin.isNormalized(robot.model, accepted, 1e-12)
    assert pin.isNormalized(robot.model, tracker._consumed_reference_q, 1e-12)
    assert not tracker._consumed_reference_q.flags.writeable
    np.testing.assert_array_equal(tracker.reference_q, requested)
    assert [row[-1] for row in planner.segments] == [False, True]*3
    robot.update(previous)
    np.testing.assert_allclose(robot.pose("wrist").rotation, pin.rpy.rpyToMatrix(0., 0., sign*(np.pi-.02)))


@pytest.mark.parametrize("sign", [-1., 1.])
def test_large_bound_cannot_alias_a_common_increment_to_the_opposite_arc(setup, sign):
    robot, config, limits = setup
    config.max_tracking_error_si = 10.
    limits["yaw"] = 100.
    previous = q_at(robot)
    actual = q_at(robot, yaw=-sign*3.)
    requested = q_at(robot, yaw=sign*3.)
    tracker = FeedbackJointTracker(robot, config, limits, previous, previous)
    tracker._enable_reference_remainder()
    robot.update(actual)
    raw_pose = robot.pose("wrist").copy()
    planner = RecordingPlanner(robot)
    checked = []

    # The request is a legal 3 radian short arc. Existing 4/s feedback adds
    # another .6 radians at dt=.05, making the command tangent 3.6 > pi.
    # A wrapped endpoint must not be recorded as positive FF consumption.
    with pytest.raises(RuntimeError, match="common increment changed direction on its manifold"):
        tracker.step(requested, actual, {}, planner, (),
                     command_guard=lambda candidate: checked.append(candidate.copy()))
    assert checked == [] and planner.segments == []
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, previous)
    np.testing.assert_array_equal(tracker._consumed_reference_q, previous)
    np.testing.assert_allclose(robot.pose("wrist").homogeneous, raw_pose.homogeneous)


@pytest.mark.parametrize("sign", [-1., 1.])
def test_scalar_position_boundary_only_projects_its_axis_and_its_consumption(setup, sign):
    robot, config, limits = setup
    limits.update(slide=10., yaw=10.)
    previous = q_at(robot, slide=sign*.999)
    consumed = q_at(robot, slide=sign*.99)
    actual = q_at(robot, slide=sign*.97)
    requested = q_at(robot, slide=sign, yaw=.04)
    tracker = FeedbackJointTracker(robot, config, limits, previous, consumed)
    tracker._enable_reference_remainder()
    robot.update(actual)
    raw_pose = robot.pose("wrist").copy()
    planner = RecordingPlanner(robot)
    command = tracker.step(requested, actual, {}, planner, ())
    values = robot.positions(command)
    assert .999 < sign*values["slide"] < 1.
    assert values["yaw"] == pytest.approx(.04)
    # The projected scalar increment reveals its admitted fraction; the
    # independent yaw remains free to consume its complete reference.
    fraction = difference(robot, previous, command, "slide")/(sign*.014)
    assert 0. < fraction < .1
    assert difference(robot, consumed, tracker._consumed_reference_q, "slide") == pytest.approx(
        sign*.01*fraction, abs=2e-15,
    )
    assert difference(robot, consumed, tracker._consumed_reference_q, "yaw") == pytest.approx(values["yaw"])
    np.testing.assert_array_equal(tracker.reference_q, requested)
    assert not tracker.command_q.flags.writeable and not tracker._consumed_reference_q.flags.writeable
    assert [row[-1] for row in planner.segments] == [False, True]
    np.testing.assert_allclose(robot.pose("wrist").homogeneous, raw_pose.homogeneous)
