"""Certified joint polylines need scalar timing and measured-state playback."""

from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner, FramePlanResult
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath
from fastsim_plugin_mission.trajectory import TrajectoryError

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
native = pytest.importorskip("fastsim_wholebody_qp")
RobotModel = pytest.importorskip("fastsim_wholebody_qp.model").RobotModel


@pytest.fixture
def setup(tmp_path):
    path = tmp_path / "timed.urdf"
    path.write_text('''<robot name="timed"><link name="base"/>
      <link name="carrier"><collision><origin xyz="0 0 -.3"/>
        <geometry><sphere radius=".01"/></geometry></collision></link>
      <joint name="slide" type="prismatic"><parent link="base"/><child link="carrier"/>
        <axis xyz="1 0 0"/><limit lower="-2" upper="2" velocity="1" effort="10"/></joint>
      <link name="wrist"><collision><origin xyz=".5 0 0"/>
        <geometry><box size=".1 .02 .02"/></geometry></collision></link>
      <joint name="yaw" type="continuous"><parent link="carrier"/><child link="wrist"/>
        <axis xyz="0 0 1"/><limit velocity="1" effort="10"/></joint>
      <link name="finger"><collision><geometry><sphere radius=".01"/></geometry></collision></link>
      <joint name="jaw" type="prismatic"><parent link="wrist"/><child link="finger"/>
        <origin xyz="0 1 0"/><axis xyz="1 0 0"/>
        <limit lower="-.1" upper=".1" velocity="1" effort="10"/></joint></robot>''')
    robot = RobotModel(path, "wrist")
    config = SimpleNamespace(dt=.05, alignment_tolerance_m=.002, alignment_tolerance_rad=.01, safe_distance=.001,
                             excluded_frame_pairs=(), activation_distance=.1)
    limits = {"velocity": {"slide": .4, "yaw": .5, "jaw": .1},
              "acceleration": dict.fromkeys(robot.independent, 1.),
              "jerk": dict.fromkeys(robot.independent, 10.)}
    return robot, config, limits


def q_at(robot, **values):
    positions = dict.fromkeys(robot.independent, 0.)
    positions.update(values)
    return robot.configuration(positions)


def plan(*configurations):
    return FramePlanResult(True, "succeeded", configurations, len(configurations) - 1, 0., 0., 1, 0., 0)


class RecordingPlanner:
    def __init__(self, robot, *, error=None, statuses=()):
        self.robot, self.error, self.statuses = robot, error, iter(statuses)
        self.segments = []
        self.segment_modes = []

    def joint_limit_status(self, q):
        return None

    def geometry_deviation(self, actual, reference):
        self.robot.update(reference)
        return (float(np.max(np.abs(pin.difference(self.robot.model, actual, reference))))
                if self.error is None else self.error)

    def validate_segment(self, start, end, obstacles, held, *, measured_start=False):
        self.segments.append((start.copy(), end.copy(), obstacles, dict(held)))
        self.segment_modes.append(measured_start)
        self.robot.update(start)
        return next(self.statuses, None)


def test_scalar_timing_unwraps_continuous_angles_and_preserves_limits(setup, monkeypatch):
    robot, config, limits = setup
    from fastsim_plugin_mission.task.motions import timed_joint_path as module

    requests = []
    parameterize = module.parameterize_polyline

    def capture(request):
        requests.append(request)
        return parameterize(request)

    monkeypatch.setattr(module, "parameterize_polyline", capture)
    start, goal = q_at(robot, yaw=3.12), q_at(robot, slide=.1, yaw=-3.12)
    old_pose = robot.pose("wrist").copy()
    result = TimedJointPath(robot, plan(start, goal), limits, config)
    request = requests[0]
    assert tuple(axis.position_unit for axis in request.limits) == ("m", "rad", "m")
    assert request.limits[1].min_position is None and request.limits[1].max_position is None
    assert request.waypoints[-1][1] - request.waypoints[0][1] == pytest.approx(2. * np.pi - 6.24)
    assert result.sample_count == len(result.configurations) - 1
    assert result.index == 0 and not result.complete and result.last_tracking_error_m is None
    samples = np.array([[robot.positions(q)[name] for name in robot.independent] for q in result.configurations])
    samples[:, 1] = np.unwrap(samples[:, 1])
    velocity = np.diff(samples, axis=0) / config.dt
    assert np.all(np.max(np.abs(velocity), axis=0) <= np.array(list(limits["velocity"].values())) + 1e-12)
    assert samples[-1, 1] - samples[0, 1] < .05
    for q in result.configurations:
        assert pin.isNormalized(robot.model, q, 1e-12) and not q.flags.writeable
    np.testing.assert_allclose(result.configurations[0], start)
    np.testing.assert_allclose(result.configurations[-1], goal)
    np.testing.assert_allclose(robot.pose("wrist").homogeneous, old_pose.homogeneous)


def test_polyline_corner_and_reversal_are_not_shortcut(setup):
    robot, config, limits = setup
    points = (q_at(robot), q_at(robot, slide=.1), q_at(robot, slide=.1, yaw=.1), q_at(robot, slide=-.1, yaw=.1))
    result = TimedJointPath(robot, plan(*points), limits, config)
    indices = [next(i for i, q in enumerate(result.configurations) if np.allclose(q, point, atol=1e-13))
               for point in points]
    assert indices == sorted(set(indices))
    scalars = np.array([[robot.positions(q)[name] for name in robot.independent] for q in result.configurations])
    padded = np.vstack((np.repeat(scalars[:1], 3, axis=0), scalars, np.repeat(scalars[-1:], 3, axis=0)))
    for order, key in ((1, "velocity"), (2, "acceleration"), (3, "jerk")):
        sampled = np.diff(padded, n=order, axis=0) / config.dt ** order
        assert np.all(np.max(np.abs(sampled), axis=0) <= np.array(list(limits[key].values())) + 1e-9)


@pytest.mark.parametrize("changes", [
    {"success": False}, {"status": "no_progress"}, {"steps": 20}, {"configurations": ()},
])
def test_failure_prefix_and_incomplete_results_are_rejected(setup, changes):
    robot, config, limits = setup
    with pytest.raises(ValueError, match="successful complete"):
        TimedJointPath(robot, replace(plan(q_at(robot), q_at(robot, slide=.1)), **changes), limits, config)


@pytest.mark.parametrize("key", ["velocity", "acceleration", "jerk"])
def test_missing_or_nonpositive_joint_limits_are_rejected(setup, key):
    robot, config, limits = setup
    limits[key].pop("jaw")
    with pytest.raises(ValueError, match="every independent"):
        TimedJointPath(robot, plan(q_at(robot)), limits, config)
    limits[key]["jaw"] = 0.
    with pytest.raises(TrajectoryError, match="positive"):
        TimedJointPath(robot, plan(q_at(robot)), limits, config)


def test_unsupported_parameterization_is_rejected(setup):
    robot, config, limits = setup
    model = robot.model
    joints = list(model.joints)
    joints[model.getJointId("yaw")] = SimpleNamespace(nq=4, nv=3)
    robot.model = SimpleNamespace(joints=joints, getJointId=model.getJointId)
    with pytest.raises(ValueError, match="scalar and continuous"):
        TimedJointPath(robot, plan(np.zeros(model.nq)), limits, config)


@pytest.mark.parametrize("dt,duration", [(.05, .05), (.00001, 300.)])
def test_timing_duration_and_sample_budgets_fail_without_shortcuts(setup, dt, duration):
    robot, config, limits = setup
    config.dt = dt
    with pytest.raises(TrajectoryError, match="BUDGET_EXCEEDED"):
        TimedJointPath(robot, plan(q_at(robot), q_at(robot, slide=.3)), limits, config,
                       max_duration_s=duration)


def test_same_or_early_capture_and_long_delay_cannot_skip_samples(setup):
    robot, config, limits = setup
    path = TimedJointPath(robot, plan(q_at(robot), q_at(robot, slide=.1)), limits, config)
    planner = RecordingPlanner(robot)
    first = path.advance(path.current_q, (), {}, planner, 0.)
    assert path.index == 1 and not path.complete
    np.testing.assert_array_equal(path.advance(first, (), {}, planner, 0.), first)
    assert path.index == 1
    path.advance(first, (), {}, planner, config.dt / 2.)
    assert path.index == 1
    path.advance(first, (), {}, planner, 1000.)
    assert path.index == 2
    with pytest.raises(ValueError, match="backwards"):
        path.advance(path.current_q, (), {}, planner, 999.)


def test_completion_requires_measured_final_sample_on_later_capture(setup):
    robot, config, limits = setup
    path = TimedJointPath(robot, plan(q_at(robot), q_at(robot, slide=.1)), limits, config)
    planner = RecordingPlanner(robot)
    for index in range(path.sample_count):
        actual = path.current_q
        result = path.advance(actual, (), {}, planner, index * config.dt)
        assert path.index == index + 1 and not path.complete
        np.testing.assert_allclose(result, path.configurations[index + 1])
    # Reusing the last pre-command observation cannot acknowledge completion,
    # even if this final small interval already fits the tracking tolerance.
    path.advance(actual, (), {}, planner, (path.sample_count - 1) * config.dt)
    assert not path.complete
    path.advance(path.current_q, (), {}, planner, path.sample_count * config.dt)
    assert path.complete and path.last_tracking_error_m == pytest.approx(0.)


def test_tracking_wait_holds_reference_and_times_out_with_diagnostic(setup):
    robot, config, limits = setup
    path = TimedJointPath(robot, plan(q_at(robot), q_at(robot, slide=.1)), limits, config)
    planner = RecordingPlanner(robot, error=.005)
    actual = q_at(robot, slide=-.01)
    for timestamp in (0., 1., 4.99):
        np.testing.assert_allclose(path.advance(actual, (), {}, planner, timestamp), path.configurations[0])
        assert path.index == 0 and not path.complete
        assert path.last_tracking_error_m == pytest.approx(.005)
    with pytest.raises(RuntimeError, match="tracking timeout"):
        path.advance(actual, (), {}, planner, 5.)
    assert path.index == 0
    np.testing.assert_allclose(robot.pose("wrist").translation, [-.01, 0., 0.])


def test_two_alignment_tolerances_allow_progress_and_reset_wait(setup):
    robot, config, limits = setup
    path = TimedJointPath(robot, plan(q_at(robot), q_at(robot, slide=.1)), limits, config)
    planner = RecordingPlanner(robot, error=.005)
    path.advance(path.current_q, (), {}, planner, 0.)
    planner.error = .004
    path.advance(path.current_q, (), {}, planner, 4.)
    assert path.index == 1
    planner.error = .005
    path.advance(path.current_q, (), {}, planner, 8.)
    assert path.index == 1


def test_current_capture_held_positions_are_projected_and_still_validated(setup):
    robot, config, limits = setup
    path = TimedJointPath(robot, plan(q_at(robot), q_at(robot, slide=.1)), limits, config)
    planner = RecordingPlanner(robot)
    actual = q_at(robot, jaw=.06)
    result = path.advance(actual, ("whole_scene",), {"jaw": 0.}, planner, 0.)
    assert path.index == 1 and robot.positions(result)["jaw"] == pytest.approx(.06)
    assert len(planner.segments) == 2
    assert planner.segment_modes == [False, True]
    for start, end, obstacles, held in planner.segments:
        assert obstacles == ("whole_scene",) and held == {"jaw": .06}
        assert robot.positions(start)["jaw"] == pytest.approx(.06)
        assert robot.positions(end)["jaw"] == pytest.approx(.06)
    assert robot.positions(path.configurations[1])["jaw"] == pytest.approx(0.)
    np.testing.assert_allclose(planner.segments[-1][0], actual)
    np.testing.assert_allclose(robot.pose("finger").translation, [.06, 1., 0.])


@pytest.mark.parametrize("statuses", [("reference_blocked",), (None, "actual_blocked")])
def test_rejected_reference_or_actual_segment_cannot_advance_and_restores_actual(setup, statuses):
    robot, config, limits = setup
    path = TimedJointPath(robot, plan(q_at(robot), q_at(robot, slide=.1)), limits, config)
    planner = RecordingPlanner(robot, statuses=statuses)
    actual = q_at(robot, slide=.001)
    with pytest.raises(RuntimeError, match="segment rejected"):
        path.advance(actual, (), {}, planner, 0.)
    assert path.index == 0 and not path.complete
    np.testing.assert_allclose(robot.pose("wrist").translation, [.001, 0., 0.])


@pytest.mark.parametrize("error", [float("nan"), float("inf"), -.001])
def test_invalid_geometry_error_is_rejected(setup, error):
    robot, config, limits = setup
    path = TimedJointPath(robot, plan(q_at(robot)), limits, config)
    with pytest.raises(RuntimeError, match="invalid whole-robot"):
        path.advance(q_at(robot), (), {}, RecordingPlanner(robot, error=error), 0.)


def test_native_geometry_gate_catches_rotating_body_away_from_tool_origin(setup):
    robot, config, limits = setup
    path = TimedJointPath(robot, plan(q_at(robot), q_at(robot, slide=.1)), limits, config)
    planner = BoundedFramePlanner(robot, None, config)
    actual = q_at(robot, yaw=.02)
    path.advance(actual, (), {}, planner, 0.)
    assert path.index == 0 and path.last_tracking_error_m > .004
    np.testing.assert_allclose(robot.pose("wrist").translation, np.zeros(3))
    np.testing.assert_allclose(robot.pose("wrist").rotation, pin.rpy.rpyToMatrix(0., 0., .02))


def test_native_collision_checks_held_geometry_and_large_mesh_extent(setup):
    robot, config, limits = setup
    path = TimedJointPath(robot, plan(q_at(robot), q_at(robot, slide=.1)), limits, config)
    planner = BoundedFramePlanner(robot, None, config)
    blocker = native.Obstacle("large_panel", coal.Box(10., .02, .02),
                              pin.SE3(np.eye(3), np.array([5.06, 1., 0.])))
    with pytest.raises(RuntimeError, match="scene_collision"):
        path.advance(q_at(robot, jaw=.06), (blocker,), {"jaw": 0.}, planner, 0.)
    assert path.index == 0


def bounded_robot(setup, joint):
    robot, config, limits = setup
    if joint == "yaw":
        bounded = robot.urdf.with_name("bounded-yaw.urdf")
        bounded.write_text(robot.urdf.read_text().replace(
            'name="yaw" type="continuous"', 'name="yaw" type="revolute"',
        ).replace('<limit velocity="1" effort="10"/>',
                  '<limit lower="-1" upper="1" velocity="1" effort="10"/>'))
        robot = RobotModel(bounded, "wrist")
    return robot, config, limits


@pytest.mark.parametrize("joint,bound", [("slide", -2.), ("slide", 2.), ("yaw", -1.), ("yaw", 1.)])
def test_measured_micro_limit_excursion_holds_legal_reference_until_recovery(setup, joint, bound):
    robot, config, limits = bounded_robot(setup, joint)
    sign = np.sign(bound)
    start = q_at(robot, **{joint: bound-sign*.00006})
    goal = q_at(robot, **{joint: bound-sign*.01})
    path = TimedJointPath(robot, plan(start, goal), limits, config)
    planner = BoundedFramePlanner(robot, None, config)
    actual = q_at(robot, **{joint: bound+sign*.000006})
    measured = actual.copy()
    robot.update(actual)
    wrist = robot.pose("wrist").copy()
    held = path.advance(actual, (), {}, planner, 0.)
    assert path.index == 0 and not path.complete
    assert 0 < path.last_tracking_error_m < 2*config.alignment_tolerance_m
    assert planner.joint_limit_status(actual) is not None
    assert planner.joint_limit_status(held) is None
    np.testing.assert_array_equal(held, start)
    np.testing.assert_array_equal(actual, measured)
    np.testing.assert_allclose(robot.pose("wrist").homogeneous, wrist.homogeneous)
    resumed = path.advance(start, (), {}, planner, config.dt)
    assert path.index == 1 and planner.joint_limit_status(resumed) is None


@pytest.mark.parametrize("joint,bound", [("slide", 2.), ("yaw", 1.)])
def test_measured_limit_excursion_outside_alignment_tolerance_is_rejected(setup, joint, bound):
    robot, config, limits = bounded_robot(setup, joint)
    tolerance = config.alignment_tolerance_m if joint == "slide" else config.alignment_tolerance_rad
    start = q_at(robot, **{joint: bound-.00006})
    path = TimedJointPath(robot, plan(start, q_at(robot)), limits, config)
    actual = q_at(robot, **{joint: bound+1.01*tolerance})
    planner = BoundedFramePlanner(robot, None, config)
    robot.update(actual)
    wrist = robot.pose("wrist").copy()
    with pytest.raises(RuntimeError, match="measured_start_tolerance:joint_limit"):
        path.advance(actual, (), {}, planner, 0.)
    assert path.index == 0 and not path.complete
    np.testing.assert_allclose(robot.pose("wrist").homogeneous, wrist.homogeneous)


def test_persistent_measured_limit_excursion_times_out_without_advancing(setup):
    robot, config, limits = setup
    start = q_at(robot, slide=2.-.00006)
    path = TimedJointPath(robot, plan(start, q_at(robot, slide=1.9)), limits, config)
    actual = q_at(robot, slide=2.+.000006)
    planner = BoundedFramePlanner(robot, None, config)
    for timestamp in (0., 1., 4.99):
        np.testing.assert_array_equal(path.advance(actual, (), {}, planner, timestamp), start)
        assert path.index == 0 and not path.complete
    with pytest.raises(RuntimeError, match="tracking timeout"):
        path.advance(actual, (), {}, planner, 5.)
    assert path.index == 0 and planner.joint_limit_status(path.current_q) is None


def test_measured_limit_excursion_cannot_acknowledge_the_final_sample(setup):
    robot, config, limits = setup
    start = q_at(robot, slide=2.-.00006)
    path = TimedJointPath(robot, plan(start), limits, config)
    planner = BoundedFramePlanner(robot, None, config)
    path.advance(start, (), {}, planner, 0.)
    assert path.index == path.sample_count and not path.complete
    actual = q_at(robot, slide=2.+.000006)
    np.testing.assert_array_equal(path.advance(actual, (), {}, planner, config.dt), start)
    assert not path.complete
    path.advance(start, (), {}, planner, 2*config.dt)
    assert path.complete


def test_micro_limit_excursion_does_not_exempt_raw_measured_body_collision(setup):
    robot, config, limits = setup
    start = q_at(robot, slide=2.-.00006)
    path = TimedJointPath(robot, plan(start, q_at(robot, slide=1.9)), limits, config)
    actual = q_at(robot, slide=2.+.000006)
    # The legal reference is clear; only the unmodified measured carrier body
    # touches this thin obstacle outside the joint bound.
    obstacle = native.Obstacle("outside_stop", coal.Box(.000002, .03, .03),
                               pin.SE3(np.eye(3), np.array([2.+.01+.000006, 0., -.3])))
    planner = BoundedFramePlanner(robot, None, config)
    with pytest.raises(RuntimeError, match="scene_collision"):
        path.advance(actual, (obstacle,), {}, planner, 0.)
    assert path.index == 0


def test_illegal_measured_held_coordinate_cannot_become_an_illegal_reference(setup):
    robot, config, limits = setup
    start = q_at(robot, jaw=.1-.000006)
    path = TimedJointPath(robot, plan(start, q_at(robot, slide=.1, jaw=.1-.000006)), limits, config)
    actual = q_at(robot, jaw=.1+.000006)
    planner = BoundedFramePlanner(robot, None, config)
    with pytest.raises(RuntimeError, match="segment rejected: joint_limit"):
        path.advance(actual, (), {"jaw": .1-.000006}, planner, 0.)
    assert path.index == 0 and planner.joint_limit_status(path.current_q) is None
