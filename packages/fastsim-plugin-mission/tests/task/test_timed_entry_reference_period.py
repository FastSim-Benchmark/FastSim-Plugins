"""A new entry reference clock is independent of the feedback controller dt."""

import pytest
from tests.task import test_timed_joint_path as fixtures

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath

np = fixtures.np
setup = fixtures.setup


def entry_path(setup, *, goal=.1):
    robot, config, limits = setup
    start, finish = fixtures.q_at(robot), fixtures.q_at(robot, slide=goal)
    path = TimedJointPath._with_reference_period(
        robot, fixtures.plan(start, finish), limits, config, reference_period_s=2*config.dt,
    )
    return robot, config, path, BoundedFramePlanner(robot, None, config), start, finish


def test_real_timing_preserves_polyline_limits_and_the_old_grid_horizon(setup):
    robot, config, limits = setup
    points = (fixtures.q_at(robot), fixtures.q_at(robot, slide=.1),
              fixtures.q_at(robot, slide=.1, yaw=.1), fixtures.q_at(robot, slide=-.1, yaw=.1))
    original = TimedJointPath(robot, fixtures.plan(*points), limits, config)
    entry = TimedJointPath._with_reference_period(
        robot, fixtures.plan(*points), limits, config, reference_period_s=2*config.dt,
    )
    assert entry._reference_period_s == 2*config.dt and config.dt == .05
    assert entry._tracking_timeout == original._tracking_timeout == 5.
    assert entry.sample_count < original.sample_count
    assert entry._reference_duration_s == pytest.approx(entry.sample_count*2*config.dt)
    assert entry._certificate_motion_steps >= original.sample_count
    assert entry._certificate_motion_steps >= entry._reference_duration_s/config.dt-1e-12
    indices = [next(i for i, q in enumerate(entry.configurations) if np.allclose(q, point, atol=1e-13, rtol=0.))
               for point in points]
    assert indices == sorted(set(indices))
    samples = np.array([[robot.positions(q)[name] for name in robot.independent] for q in entry.configurations])
    samples[:, 1] = np.unwrap(samples[:, 1])
    padded = np.vstack((np.repeat(samples[:1], 3, axis=0), samples, np.repeat(samples[-1:], 3, axis=0)))
    for order, name in ((1, "velocity"), (2, "acceleration"), (3, "jerk")):
        values = np.diff(padded, n=order, axis=0)/(2*config.dt)**order
        assert np.all(np.max(np.abs(values), axis=0) <= np.array(list(limits[name].values()))+1e-9)


def test_activation_gates_the_first_reference_and_all_later_subreferences(setup):
    robot, config, path, planner, start, _finish = entry_path(setup)
    path._enable_geometry_reference_steps()
    with pytest.raises(ValueError, match="activation"):
        path.advance(start, (), {}, planner, 2.)
    path._activate(2.)
    for stamp in (2., 2.+config.dt, np.nextafter(2.+2*config.dt, 0.)):
        np.testing.assert_array_equal(path.advance(start, (), {}, planner, stamp), start)
        assert path.index == 0 and path._last_advance is None
    current = path.advance(start, (), {}, planner, 2.+2*config.dt).copy()
    assert not np.array_equal(current, start) and path.index == 1
    partial_seen = False
    for step in range(2, 40):
        stamp = 2.+step*2*config.dt
        before, old_index = current.copy(), path.index
        current = path.advance(current, (), {}, planner, stamp).copy()
        assert planner.geometry_deviation(before, current) <= path._tracking_tolerance+1e-12
        if path.index == old_index and not np.array_equal(before, current):
            partial_seen = True
            np.testing.assert_array_equal(path.advance(current, (), {}, planner, stamp+config.dt), current)
            break
    assert partial_seen
    assert path._activation_time_s == 2.
    np.testing.assert_allclose(robot.pose("wrist").translation, [robot.positions(current)["slide"], 0., 0.])


def test_unapplied_restore_keeps_origin_and_actual_observation_time(setup):
    _robot, config, path, planner, start, _finish = entry_path(setup)
    path._activate(3.)
    path.advance(start, (), {}, planner, 3.)
    token = path._command_checkpoint()
    path.advance(start, (), {}, planner, 3.+2*config.dt)
    assert path.index == 1
    path._restore_unapplied_command(token)
    assert path.index == 0 and path._last_advance is None
    assert path._activation_time_s == 3. and path._last_timestamp == 3.+2*config.dt
    with pytest.raises(ValueError, match="backwards"):
        path.advance(start, (), {}, planner, 3.+config.dt)
    with pytest.raises(RuntimeError, match="cannot be reset"):
        path._activate(4.)
    path.advance(start, (), {}, planner, 3.+3*config.dt)
    assert path.index == 1 and path._activation_time_s == 3.


def test_new_period_does_not_double_the_original_tracking_timeout(setup):
    robot, config, limits = setup
    config.dt = .1
    start, finish = fixtures.q_at(robot), fixtures.q_at(robot, slide=.1)
    path = TimedJointPath._with_reference_period(
        robot, fixtures.plan(start, finish), limits, config, reference_period_s=.2,
    )
    path._activate(0.)
    assert path._tracking_timeout == 10.
    planner = fixtures.RecordingPlanner(robot, error=.02)
    path.advance(start, (), {}, planner, 0.)
    with pytest.raises(RuntimeError, match=r"tracking.*timeout|tracking stalled"):
        path.advance(start, (), {}, planner, 10.01)
    assert path.index == 0


@pytest.mark.parametrize("period", [True, 0., -.1, .049, .101, float("nan"), float("inf")])
def test_invalid_entry_period_rejected_without_a_path(setup, period):
    robot, config, limits = setup
    start = fixtures.q_at(robot)
    with pytest.raises(ValueError, match="reference period"):
        TimedJointPath._with_reference_period(
            robot, fixtures.plan(start, fixtures.q_at(robot, slide=.1)), limits, config,
            reference_period_s=period,
        )


def test_default_path_keeps_first_capture_and_controller_dt_behavior(setup):
    robot, config, limits = setup
    start = fixtures.q_at(robot)
    path = TimedJointPath(robot, fixtures.plan(start, fixtures.q_at(robot, slide=.1)), limits, config)
    path.advance(start, (), {}, fixtures.RecordingPlanner(robot), 0.)
    assert path.index == 1 and path._dt == config.dt
    with pytest.raises(RuntimeError, match="only a task-timed"):
        path._activate(0.)


@pytest.mark.parametrize("timestamp", [True, "1", float("nan"), float("inf")])
def test_invalid_private_activation_does_not_create_an_origin(setup, timestamp):
    _robot, _config, path, _planner, _start, _finish = entry_path(setup)
    with pytest.raises(ValueError, match="activation timestamp"):
        path._activate(timestamp)
    assert path._activation_time_s is None and path._last_timestamp is None
