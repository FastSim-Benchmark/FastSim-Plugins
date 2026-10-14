"""A prepared drive increment remains bounded from both observed endpoints."""

import math
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
native = pytest.importorskip("fastsim_wholebody_qp")
RobotModel = pytest.importorskip("fastsim_wholebody_qp.model").RobotModel


@pytest.fixture
def setup(tmp_path):
    path = tmp_path / "previous-increment.urdf"
    path.write_text('''<robot name="previous_increment"><link name="base"/><link name="carrier"/>
      <joint name="slide" type="prismatic"><parent link="base"/><child link="carrier"/>
        <axis xyz="1 0 0"/><limit lower="-1" upper="1" velocity="10" effort="10"/></joint>
      <link name="right_axis"/>
      <joint name="idx64_arm_r_joint4" type="revolute"><parent link="carrier"/><child link="right_axis"/>
        <axis xyz="0 0 1"/><limit lower="-2" upper="2" velocity="10" effort="10"/></joint>
      <link name="wrist"><collision><origin xyz=".4 0 0"/>
        <geometry><box size=".02 .02 .02"/></geometry></collision></link>
      <joint name="yaw" type="continuous"><parent link="right_axis"/><child link="wrist"/>
        <axis xyz="0 0 1"/><limit velocity="10" effort="10"/></joint>
      <link name="finger"><collision><geometry><sphere radius=".01"/></geometry></collision></link>
      <joint name="jaw" type="prismatic"><parent link="wrist"/><child link="finger"/>
        <origin xyz="0 .7 0"/><axis xyz="1 0 0"/>
        <limit lower="-.1" upper=".1" velocity="1" effort="10"/></joint></robot>''')
    robot = RobotModel(path, "wrist")
    config = SimpleNamespace(dt=.1, max_tracking_error_si=.05, alignment_tolerance_m=.002,
                             alignment_tolerance_rad=.01, safe_distance=.001,
                             excluded_frame_pairs=(), activation_distance=.1)
    limits = {name: 10. for name in robot.independent}
    return robot, config, limits


def q_at(robot, **positions):
    values = dict.fromkeys(robot.independent, 0.)
    values.update(positions)
    return robot.configuration(values)


def difference(robot, first, second, name):
    index = robot.model.joints[robot.model.getJointId(name)].idx_v
    return float(pin.difference(robot.model, first, second)[index])


@pytest.mark.parametrize("sign", [1., -1.])
def test_native_right_elbow_reverse_convergence_keeps_both_endpoint_budgets(setup, sign):
    robot, config, limits = setup
    # Recorded step557 scalar values; reversing all signs covers the other
    # limit direction without pretending this toy model is the native scene.
    previous_value = sign * -1.0339326004852134
    c0_value = sign * -1.0310615301132202
    c1_value = sign * -1.031964898109436
    old_reference_value = sign * -1.031675670504796
    reference_value = sign * -.9682435060311452
    previous = q_at(robot, idx64_arm_r_joint4=previous_value, slide=.02)
    old_reference = q_at(robot, idx64_arm_r_joint4=old_reference_value, slide=.02)
    actual = q_at(robot, idx64_arm_r_joint4=c0_value)
    reference = q_at(robot, idx64_arm_r_joint4=reference_value, slide=.03)
    tracker = FeedbackJointTracker(robot, config, limits, previous, old_reference)
    planner = BoundedFramePlanner(robot, None, config)
    command = tracker.step(reference, actual, {}, planner, ())
    fresh = q_at(robot, idx64_arm_r_joint4=c1_value)
    assert abs(difference(robot, fresh, command, "idx64_arm_r_joint4")) <= config.max_tracking_error_si
    assert abs(difference(robot, previous, command, "idx64_arm_r_joint4")) <= config.max_tracking_error_si
    assert tracker.last_tracking_scale == pytest.approx(.7913081658055575)
    assert tracker.last_velocity_scale == 1.
    assert robot.positions(command)["idx64_arm_r_joint4"] == pytest.approx(sign * -.9839326004852142)
    np.testing.assert_array_equal(tracker.reference_q, reference)
    raw_delta = (pin.difference(robot.model, old_reference, reference)
                 + .4 * pin.difference(robot.model, actual, old_reference))
    np.testing.assert_allclose(pin.difference(robot.model, previous, command),
                               raw_delta * tracker.last_tracking_scale, atol=1e-15)
    # Endpoint admission proves only this scalar/short-arc interval. The actual
    # native sample lies inside it; other states still need the fresh bound check.
    for fraction in (0., .25, .5, .75, 1.):
        inside = pin.integrate(robot.model, actual, pin.difference(robot.model, actual, previous) * fraction)
        assert abs(difference(robot, inside, command, "idx64_arm_r_joint4")) <= config.max_tracking_error_si


@pytest.mark.parametrize("sign", [1., -1.])
def test_same_increment_budget_uses_short_continuous_arc_across_pi(setup, sign):
    robot, config, limits = setup
    actual = q_at(robot, yaw=sign * (math.pi - .01))
    previous = q_at(robot, yaw=sign * (math.pi - .012))
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    reference = q_at(robot, yaw=sign * (-math.pi + .06))
    command = tracker.step(reference, actual, {}, BoundedFramePlanner(robot, None, config), ())
    assert pin.isNormalized(robot.model, command, 1e-12)
    assert difference(robot, previous, command, "yaw") == pytest.approx(sign * .05)
    assert abs(difference(robot, actual, command, "yaw")) <= .05
    assert robot.positions(command)["yaw"] == pytest.approx(sign * (-math.pi + .038))
    np.testing.assert_array_equal(tracker.reference_q, reference)


@pytest.mark.parametrize("sign", [1., -1.])
def test_exact_increment_boundary_rounds_inward_and_scales_other_axes(setup, sign):
    robot, config, limits = setup
    actual = q_at(robot, slide=sign * .002)
    previous = q_at(robot)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    reference = q_at(robot, slide=sign * .052, idx64_arm_r_joint4=sign * .02)
    command = tracker.step(reference, actual, {}, BoundedFramePlanner(robot, None, config), ())
    assert abs(difference(robot, previous, command, "slide")) < .05
    assert tracker.last_tracking_scale < 1.
    assert difference(robot, previous, command, "idx64_arm_r_joint4") == pytest.approx(
        sign * .02 * tracker.last_tracking_scale)


def test_small_step_is_unchanged_and_held_geometry_stays_measured(setup):
    robot, config, limits = setup
    previous = q_at(robot, jaw=-.01)
    actual = q_at(robot, jaw=.02)
    reference = q_at(robot, slide=.003, idx64_arm_r_joint4=.004, jaw=-.08)
    tracker = FeedbackJointTracker(robot, config, limits, previous, q_at(robot))
    command = tracker.step(reference, actual, {"jaw": -.01}, BoundedFramePlanner(robot, None, config), ())
    positions = robot.positions(command)
    assert positions["slide"] == pytest.approx(.003)
    assert positions["idx64_arm_r_joint4"] == pytest.approx(.004)
    assert positions["jaw"] == pytest.approx(.02)
    assert tracker.last_tracking_scale == tracker.last_velocity_scale == 1.
    assert robot.positions(tracker.reference_q)["jaw"] == pytest.approx(.02)


def test_new_increment_bound_does_not_admit_previous_tracking_violation(setup):
    robot, config, limits = setup
    previous, actual = q_at(robot, slide=.051), q_at(robot)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    with pytest.raises(RuntimeError, match="previous command tracking error"):
        tracker.step(q_at(robot, slide=-.01), actual, {}, BoundedFramePlanner(robot, None, config), ())
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, actual)


def test_collision_rejection_keeps_history_and_actual_fk_after_bounded_increment(setup):
    robot, config, limits = setup
    previous, actual = q_at(robot), q_at(robot, slide=.003)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    robot.update(actual)
    observed = robot.pose("finger").copy()
    obstacle = native.Obstacle("actual-finger", coal.Sphere(.01), observed.copy())
    with pytest.raises(RuntimeError, match="segment rejected"):
        tracker.step(q_at(robot, slide=.07), actual, {}, BoundedFramePlanner(robot, None, config), (obstacle,))
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, actual)
    np.testing.assert_allclose(robot.pose("finger").homogeneous, observed.homogeneous, atol=1e-15)
