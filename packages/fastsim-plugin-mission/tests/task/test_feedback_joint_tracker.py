"""Position-reference feedback must retain preload and remain fully checked."""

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
    path = tmp_path / "feedback.urdf"
    path.write_text('''<robot name="feedback"><link name="base"/>
      <link name="carrier"/>
      <joint name="slide" type="prismatic"><parent link="base"/><child link="carrier"/>
        <axis xyz="1 0 0"/><limit lower="-1" upper="1" velocity="1" effort="10"/></joint>
      <link name="wrist"><collision><origin xyz=".4 0 0"/>
        <geometry><box size=".02 .02 .02"/></geometry></collision></link>
      <joint name="yaw" type="continuous"><parent link="carrier"/><child link="wrist"/>
        <axis xyz="0 0 1"/><limit velocity="1" effort="10"/></joint>
      <link name="finger"><collision><geometry><sphere radius=".01"/></geometry></collision></link>
      <joint name="jaw" type="prismatic"><parent link="wrist"/><child link="finger"/>
        <origin xyz="0 .7 0"/><axis xyz="1 0 0"/>
        <limit lower="-.1" upper=".1" velocity="1" effort="10"/></joint></robot>''')
    robot = RobotModel(path, "wrist")
    config = SimpleNamespace(dt=.05, max_tracking_error_si=.2, alignment_tolerance_m=.002,
                             alignment_tolerance_rad=.01, safe_distance=.001,
                             excluded_frame_pairs=(), activation_distance=.1)
    limits = {"slide": .5, "yaw": .6, "jaw": .1}
    return robot, config, limits


def q_at(robot, **positions):
    values = dict.fromkeys(robot.independent, 0.)
    values.update(positions)
    return robot.configuration(values)


class RecordingPlanner:
    def __init__(self, robot, statuses=(), error=.001):
        self.robot, self.statuses, self.error = robot, iter(statuses), error
        self.segments = []

    def geometry_deviation(self, actual, reference):
        self.robot.update(reference)
        return self.error

    def validate_segment(self, start, end, obstacles, held, *, measured_start=False):
        self.segments.append((start.copy(), end.copy(), obstacles, dict(held), measured_start))
        self.robot.update(start)
        return next(self.statuses, None)


def test_constant_load_offset_converges_instead_of_remaining_at_direct_reference_error(setup):
    robot, config, limits = setup
    reference = q_at(robot)
    tracker = FeedbackJointTracker(robot, config, limits, reference, reference)
    planner = BoundedFramePlanner(robot, None, config)
    load = np.zeros(robot.model.nv)
    load[robot.model.joints[robot.model.getJointId("slide")].idx_v] = .012
    actual = pin.integrate(robot.model, reference, -load)
    errors = []
    # This deterministic plant has a constant position offset under load; it
    # models the tracking defect, not robot dynamics or force feasibility.
    for _ in range(60):
        command = tracker.step(reference, actual, {}, planner, ())
        actual = pin.integrate(robot.model, command, -load)
        errors.append(float(np.max(np.abs(pin.difference(robot.model, actual, reference)))))
    direct_actual = pin.integrate(robot.model, reference, -load)
    assert abs(robot.positions(direct_actual)["slide"]) == pytest.approx(.012)
    assert errors[-1] < 2e-8 and errors[-1] < errors[0]/100000
    assert robot.positions(tracker.command_q)["slide"] == pytest.approx(.012, abs=2e-8)
    assert tracker.last_tracking_error_m < 3e-8


def test_initial_drive_preload_survives_stationary_and_moving_references(setup):
    robot, config, limits = setup
    reference, command = q_at(robot, slide=.2), q_at(robot, slide=.21)
    robot.update(q_at(robot, yaw=.1))
    initial_pose = robot.pose("wrist").copy()
    tracker = FeedbackJointTracker(robot, config, limits, command, reference)
    np.testing.assert_allclose(robot.pose("wrist").homogeneous, initial_pose.homogeneous)
    planner = BoundedFramePlanner(robot, None, config)
    np.testing.assert_allclose(tracker.step(reference, reference, {}, planner, ()), command)
    moved = tracker.step(q_at(robot, slide=.21), reference, {}, planner, ())
    assert robot.positions(moved)["slide"] == pytest.approx(.22)
    assert robot.positions(tracker.reference_q)["slide"] == pytest.approx(.21)
    assert not tracker.command_q.flags.writeable and not tracker.reference_q.flags.writeable


def test_velocity_limiting_scales_the_whole_increment_uniformly(setup):
    robot, config, limits = setup
    start = q_at(robot)
    tracker = FeedbackJointTracker(robot, config, limits, start, start)
    requested = q_at(robot, slide=.4, yaw=.4)
    command = tracker.step(requested, start, {}, RecordingPlanner(robot), ())
    delta = pin.difference(robot.model, start, command)
    assert tracker.last_velocity_scale == pytest.approx(.025/.4)
    assert robot.positions(command)["slide"] == pytest.approx(.025)
    assert robot.positions(command)["yaw"] == pytest.approx(.025)
    for name, velocity in limits.items():
        joint = robot.model.joints[robot.model.getJointId(name)]
        assert abs(delta[joint.idx_v]) <= velocity*config.dt+1e-12


@pytest.mark.parametrize("sign", [-1., 1.])
def test_tracking_bound_scales_all_joints_and_hold_finishes_the_requested_reference(setup, sign):
    robot, config, limits = setup
    config.max_tracking_error_si = .05
    limits.update(slide=10., yaw=10.)
    actual = q_at(robot, slide=.17)
    previous = q_at(robot, slide=.17, yaw=-sign*.01)
    reference = q_at(robot, slide=.17+sign*.12, yaw=-sign*.24)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    planner = BoundedFramePlanner(robot, None, config)
    command = tracker.step(reference, actual, {}, planner, ())
    delta = pin.difference(robot.model, previous, command)
    slide = robot.model.joints[robot.model.getJointId("slide")]
    yaw = robot.model.joints[robot.model.getJointId("yaw")]
    assert delta[slide.idx_v] == pytest.approx(sign*.02)
    assert delta[yaw.idx_v] == pytest.approx(-sign*.04)
    assert tracker.last_tracking_scale == pytest.approx(.04/.24)
    assert tracker.last_velocity_scale == 1.
    assert tracker.last_command_error_si <= .05
    np.testing.assert_array_equal(tracker.reference_q, reference)
    # A deterministic ideal plant follows the shortened command. The nominal
    # reference stays unchanged until feedback closes the unexecuted remainder.
    for _ in range(85):
        actual = command
        command = tracker.step(reference, actual, {}, planner, ())
        assert tracker.last_command_error_si <= .05
    assert np.max(np.abs(pin.difference(robot.model, actual, reference))) < 1e-8


def test_tracking_scale_and_velocity_scale_both_constrain_the_same_increment(setup):
    robot, config, limits = setup
    config.max_tracking_error_si = .01
    start = q_at(robot)
    tracker = FeedbackJointTracker(robot, config, limits, start, start)
    command = tracker.step(q_at(robot, slide=.4, yaw=.2), start, {}, RecordingPlanner(robot), ())
    assert tracker.last_velocity_scale == pytest.approx(.025/.4)
    assert tracker.last_tracking_scale == pytest.approx(.01/.4)
    assert robot.positions(command)["slide"] == pytest.approx(.01)
    assert robot.positions(command)["yaw"] == pytest.approx(.005)
    assert tracker.last_command_error_si <= .01


def test_tracking_bound_preserves_continuous_joint_manifold_across_pi(setup):
    robot, config, limits = setup
    config.max_tracking_error_si = .04
    limits["yaw"] = 10.
    actual = q_at(robot, yaw=np.pi-.03)
    previous = q_at(robot, yaw=np.pi-.02)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    command = tracker.step(q_at(robot, yaw=-np.pi+.17), actual, {}, RecordingPlanner(robot), ())
    assert pin.isNormalized(robot.model, command, 1e-12)
    assert robot.positions(command)["yaw"] == pytest.approx(-np.pi+.01)
    assert tracker.last_tracking_scale == pytest.approx(.03/.2)
    assert tracker.last_command_error_si <= .04


def test_existing_command_outside_tracking_bound_cannot_be_readmitted_by_a_returning_step(setup):
    robot, config, limits = setup
    config.max_tracking_error_si = .05
    previous, actual = q_at(robot, slide=.06), q_at(robot)
    tracker = FeedbackJointTracker(robot, config, limits, previous, actual)
    with pytest.raises(RuntimeError, match=r"previous command tracking error.*joint='slide'.*error_si=.*bound_si="):
        tracker.step(q_at(robot, slide=-.02), actual, {}, RecordingPlanner(robot), ())
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, actual)


@pytest.mark.parametrize("sign", [-1., 1.])
def test_command_projection_prevents_windup_at_both_limits(setup, sign):
    robot, config, limits = setup
    tracker = FeedbackJointTracker(robot, config, limits, q_at(robot, slide=sign*.999),
                                   q_at(robot, slide=sign*.99))
    actual, reference = q_at(robot, slide=sign*.97), q_at(robot, slide=sign)
    planner = BoundedFramePlanner(robot, None, config)
    for _ in range(40):
        command = tracker.step(reference, actual, {}, planner, ())
        assert robot.positions(command)["slide"] == pytest.approx(sign)
        assert planner.joint_limit_status(command) is None
    command = tracker.step(q_at(robot, slide=sign*.98), actual, {}, planner, ())
    assert robot.positions(command)["slide"] == pytest.approx(sign*.986)


def test_continuous_joint_crosses_pi_without_clipping_cosine_or_losing_preload(setup):
    robot, config, limits = setup
    limits["yaw"] = 2.
    actual = q_at(robot, yaw=np.pi-.02)
    command = q_at(robot, yaw=np.pi-.01)
    tracker = FeedbackJointTracker(robot, config, limits, command, actual)
    result = tracker.step(q_at(robot, yaw=-np.pi+.02), actual, {}, RecordingPlanner(robot), ())
    assert pin.isNormalized(robot.model, result, 1e-12)
    assert robot.positions(result)["yaw"] == pytest.approx(-np.pi+.03)
    yaw = robot.model.joints[robot.model.getJointId("yaw")]
    assert pin.difference(robot.model, command, result)[yaw.idx_v] == pytest.approx(.04)


def test_held_coordinates_are_measured_in_both_segments_without_feedback_or_feedforward(setup):
    robot, config, limits = setup
    tracker = FeedbackJointTracker(robot, config, limits, q_at(robot, jaw=.005), q_at(robot))
    actual = q_at(robot, jaw=.025)
    planner = RecordingPlanner(robot)
    result = tracker.step(q_at(robot, slide=.01, jaw=-.08), actual, {"jaw": 0.}, planner, ("all_scene",))
    assert robot.positions(result)["jaw"] == pytest.approx(.025)
    assert robot.positions(result)["slide"] == pytest.approx(.01)
    assert [row[-1] for row in planner.segments] == [False, True]
    for start, end, obstacles, held, _ in planner.segments:
        assert held == {"jaw": .025} and obstacles == ("all_scene",)
        assert robot.positions(start)["jaw"] == pytest.approx(.025)
        assert robot.positions(end)["jaw"] == pytest.approx(.025)
    np.testing.assert_array_equal(planner.segments[-1][0], actual)
    np.testing.assert_allclose(robot.pose("finger").translation, [.025, .7, 0.])


@pytest.mark.parametrize("statuses", [("reference_collision",), (None, "measured_collision")])
def test_failed_collision_check_does_not_commit_command_or_reference_and_restores_fk(setup, statuses):
    robot, config, limits = setup
    initial_command, initial_reference = q_at(robot, slide=.01), q_at(robot)
    tracker = FeedbackJointTracker(robot, config, limits, initial_command, initial_reference)
    actual = q_at(robot, slide=.001)
    robot.update(actual)
    measured_pose = robot.pose("wrist").copy()
    with pytest.raises(RuntimeError, match="segment rejected"):
        tracker.step(q_at(robot, slide=.02), actual, {}, RecordingPlanner(robot, statuses), ())
    np.testing.assert_array_equal(tracker.command_q, initial_command)
    np.testing.assert_array_equal(tracker.reference_q, initial_reference)
    np.testing.assert_allclose(robot.pose("wrist").homogeneous, measured_pose.homogeneous)


def test_command_actual_tracking_bound_rejects_without_integrator_state_change(setup):
    robot, config, limits = setup
    config.max_tracking_error_si = .05
    initial_command, initial_reference = q_at(robot, slide=.09), q_at(robot)
    tracker = FeedbackJointTracker(robot, config, limits, initial_command, initial_reference)
    actual = q_at(robot, slide=-.09)
    with pytest.raises(RuntimeError, match="tracking error exceeds"):
        tracker.step(initial_reference, actual, {}, RecordingPlanner(robot), ())
    np.testing.assert_array_equal(tracker.command_q, initial_command)
    np.testing.assert_array_equal(tracker.reference_q, initial_reference)
    assert tracker.last_command_error_si > config.max_tracking_error_si
    np.testing.assert_allclose(robot.pose("wrist").translation, [-.09, 0., 0.])


def test_feedback_gain_is_capped_for_long_control_intervals(setup):
    robot, config, limits = setup
    config.dt = .5
    reference = q_at(robot)
    tracker = FeedbackJointTracker(robot, config, limits, reference, reference)
    command = tracker.step(reference, q_at(robot, slide=-.02), {}, RecordingPlanner(robot), ())
    assert robot.positions(command)["slide"] == pytest.approx(.02)


def test_native_planner_rejects_intermediate_command_collision(setup):
    robot, config, limits = setup
    start = q_at(robot)
    tracker = FeedbackJointTracker(robot, config, limits, start, start)
    obstacle = native.Obstacle("partition", coal.Box(.002, .1, .1),
                               pin.SE3(np.eye(3), np.array([.425, 0., 0.])))
    planner = BoundedFramePlanner(robot, None, config)
    with pytest.raises(RuntimeError, match="scene_collision"):
        tracker.step(q_at(robot, slide=.1), start, {}, planner, (obstacle,))
    np.testing.assert_array_equal(tracker.command_q, start)
    np.testing.assert_array_equal(tracker.reference_q, start)


def test_native_planner_keeps_raw_micro_limit_excursion_for_recovery_check(setup):
    robot, config, limits = setup
    reference = q_at(robot, slide=1.-.00006)
    tracker = FeedbackJointTracker(robot, config, limits, reference, reference)
    actual = q_at(robot, slide=1.+.000006)
    planner = BoundedFramePlanner(robot, None, config)
    command = tracker.step(reference, actual, {}, planner, ())
    assert planner.joint_limit_status(command) is None
    assert planner.joint_limit_status(actual) is not None
    np.testing.assert_allclose(robot.pose("wrist").translation, [1.+.000006, 0., 0.])


def test_illegal_held_geometry_cannot_be_clipped_into_an_accepted_target(setup):
    robot, config, limits = setup
    reference = q_at(robot, jaw=.1-.000006)
    tracker = FeedbackJointTracker(robot, config, limits, reference, reference)
    actual = q_at(robot, jaw=.1+.000006)
    with pytest.raises(RuntimeError, match="joint_limit"):
        tracker.step(reference, actual, {"jaw": .1}, BoundedFramePlanner(robot, None, config), ())
    np.testing.assert_array_equal(tracker.command_q, reference)
    np.testing.assert_array_equal(tracker.reference_q, reference)


@pytest.mark.parametrize("which", ["command", "reference"])
def test_initial_illegal_state_is_rejected_without_projection(setup, which):
    robot, config, limits = setup
    command, reference = q_at(robot), q_at(robot)
    if which == "command":
        command = q_at(robot, slide=1.001)
    else:
        reference = q_at(robot, slide=-1.001)
    with pytest.raises(ValueError, match="model limits"):
        FeedbackJointTracker(robot, config, limits, command, reference)


@pytest.mark.parametrize("value", [0., -1., float("nan"), float("inf")])
def test_invalid_velocity_limits_are_rejected(setup, value):
    robot, config, limits = setup
    limits["slide"] = value
    with pytest.raises(ValueError, match="finite and positive"):
        FeedbackJointTracker(robot, config, limits, q_at(robot), q_at(robot))


def test_missing_velocity_axis_and_invalid_reference_do_not_silently_fall_back(setup):
    robot, config, limits = setup
    incomplete = {name: value for name, value in limits.items() if name != "jaw"}
    with pytest.raises(ValueError, match="every independent"):
        FeedbackJointTracker(robot, config, incomplete, q_at(robot), q_at(robot))
    tracker = FeedbackJointTracker(robot, config, limits, q_at(robot), q_at(robot))
    with pytest.raises(ValueError, match="model limits"):
        tracker.step(q_at(robot, slide=2.), q_at(robot), {}, RecordingPlanner(robot), ())
    np.testing.assert_array_equal(tracker.command_q, q_at(robot))


@pytest.mark.parametrize("error", [float("nan"), float("inf"), -.001])
def test_nonfinite_geometry_feedback_is_rejected(setup, error):
    robot, config, limits = setup
    reference = q_at(robot)
    tracker = FeedbackJointTracker(robot, config, limits, reference, reference)
    with pytest.raises(RuntimeError, match="invalid geometry"):
        tracker.step(reference, q_at(robot, slide=.001), {}, RecordingPlanner(robot, error=error), ())
    np.testing.assert_array_equal(tracker.command_q, reference)
