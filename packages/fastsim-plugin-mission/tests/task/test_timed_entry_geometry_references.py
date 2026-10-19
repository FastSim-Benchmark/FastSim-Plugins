"""Entry subreferences retain the complete certified next timed target."""

from types import SimpleNamespace

import pytest
from tests.task import test_timed_joint_path as fixtures

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath

np, pin = fixtures.np, fixtures.pin
setup = fixtures.setup


@pytest.fixture
def references(setup, monkeypatch):
    robot, config, limits = setup
    from fastsim_plugin_mission.task.motions import timed_joint_path as module

    # Isolate playback from parameterization: these two original, certified
    # knots deliberately exercise the recorded 16 mm reference jump.
    monkeypatch.setattr(module, "parameterize_polyline", lambda request: SimpleNamespace(positions=request.waypoints))
    start, goal = fixtures.q_at(robot), fixtures.q_at(robot, slide=.016)
    path = TimedJointPath(robot, fixtures.plan(start, goal), limits, config)
    path._enable_geometry_reference_steps()
    return robot, config, path, BoundedFramePlanner(robot, None, config), start, goal


def test_partial_reference_bounds_geometry_without_changing_original_target_or_index(references):
    robot, config, path, planner, start, goal = references
    original = tuple(q.copy() for q in path.configurations)
    result = path.advance(start, (), {}, planner, 0.)
    np.testing.assert_array_equal(robot.pose("wrist").translation, np.zeros(3))
    assert path._geometry_step_m == path._tracking_tolerance == 2*config.alignment_tolerance_m
    assert 0. < planner.geometry_deviation(start, result) <= path._tracking_tolerance
    assert path.index == 0 and path.sample_count == 1 and not path.complete
    np.testing.assert_array_equal(path.full_reference_q, goal)
    assert not path.full_reference_q.flags.writeable and not result.flags.writeable
    with pytest.raises(ValueError, match="read-only"):
        path.full_reference_q[0] = .1
    for actual, expected in zip(path.configurations, original, strict=True):
        np.testing.assert_array_equal(actual, expected)
    robot.update(start)


def test_complete_requires_reaching_and_then_following_the_original_final_sample(references):
    robot, config, path, planner, start, goal = references
    actual = start
    for step in range(32):
        old = path.current_q.copy()
        actual = path.advance(actual, (), {}, planner, step*config.dt)
        assert planner.geometry_deviation(old, actual) <= path._tracking_tolerance
        np.testing.assert_array_equal(path.full_reference_q, goal)
        if path.index == 1:
            break
        assert not path.complete
    else:
        pytest.fail("bounded 16 mm playback never reached its original next sample")
    assert not path.complete
    np.testing.assert_array_equal(actual, goal)
    path.advance(actual, (), {}, planner, (step+1)*config.dt)
    assert path.complete
    np.testing.assert_array_equal(robot.pose("wrist").translation, [.016, 0., 0.])


def test_unsafe_original_full_target_cannot_hide_behind_a_clear_partial(references):
    robot, _config, path, planner, start, _goal = references
    blocker = fixtures.native.Obstacle(
        "full_target_stop", fixtures.coal.Box(.002, .03, .03),
        pin.SE3(np.eye(3), np.array([.016, 0., -.3])),
    )
    assert planner.validate_segment(start, fixtures.q_at(robot, slide=.002), (blocker,), {}) is None
    with pytest.raises(RuntimeError, match="full reference rejected: scene_collision"):
        path.advance(start, (blocker,), {}, planner, 0.)
    assert path.index == 0 and path.full_reference_q is None
    np.testing.assert_array_equal(path.current_q, start)
    np.testing.assert_array_equal(robot.pose("wrist").translation, np.zeros(3))


def test_duplicate_early_and_disallowed_capture_do_not_subadvance(references):
    _robot, config, path, planner, start, goal = references
    partial = path.advance(start, (), {}, planner, 0.).copy()
    for timestamp, allowed in ((0., True), (config.dt/2., True), (config.dt, False)):
        result = path.advance(partial, (), {}, planner, timestamp, allow_advance=allowed)
        np.testing.assert_array_equal(result, partial)
        np.testing.assert_array_equal(path.full_reference_q, goal)
        assert path.index == 0 and path._last_advance == 0.
    following = path.advance(partial, (), {}, planner, 2*config.dt)
    assert not np.array_equal(following, partial) and path.index == 0


def test_fresh_held_geometry_does_not_count_as_an_active_subadvance(references):
    robot, config, path, planner, start, _goal = references
    path.advance(start, (), {"jaw": 0.}, planner, 0.)
    current = path.current_q.copy()
    actual = robot.configuration({**robot.positions(current), "jaw": .006})
    result = path.advance(actual, (), {"jaw": 0.}, planner, config.dt, allow_advance=False)
    assert robot.positions(result)["jaw"] == pytest.approx(.006)
    assert robot.positions(path.full_reference_q)["jaw"] == pytest.approx(.006)
    assert path._last_advance == 0. and path.index == 0
    np.testing.assert_array_equal(robot.pose("finger").translation,
                                  np.array([robot.positions(actual)["slide"]+.006, 1., 0.]))


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), -.001])
def test_invalid_full_reference_geometry_does_not_commit_a_partial(references, bad):
    robot, _config, path, _planner, start, _goal = references
    planner = fixtures.RecordingPlanner(robot)

    def deviation(actual, reference):
        return 0. if np.array_equal(actual, reference) else bad

    planner.geometry_deviation = deviation
    with pytest.raises(RuntimeError, match="invalid geometry reference step"):
        path.advance(start, (), {}, planner, 0.)
    assert path.index == 0 and path._last_advance is None and path.full_reference_q is None
    np.testing.assert_array_equal(path.current_q, start)


def test_eight_halving_budget_is_bounded_and_has_no_committed_prefix(references):
    robot, _config, path, _planner, start, _goal = references
    planner = fixtures.RecordingPlanner(robot)
    calls = []

    def deviation(actual, reference):
        calls.append(reference.copy())
        return 0. if np.array_equal(actual, reference) else 1.

    planner.geometry_deviation = deviation
    with pytest.raises(RuntimeError, match="subdivision budget exhausted"):
        path.advance(start, (), {}, planner, 0.)
    assert len(calls) == 10  # current tracking, full target and eight halves
    assert path.index == 0 and path._last_advance is None and path.full_reference_q is None
    np.testing.assert_array_equal(path.current_q, start)


def test_subdivision_rejects_an_active_increment_below_precision_instead_of_committing_zero(references):
    robot, _config, _path, planner, start, _goal = references
    goal = fixtures.q_at(robot, slide=1e-11)
    path = TimedJointPath(
        robot, fixtures.plan(start, goal),
        {kind: dict.fromkeys(robot.independent, value)
         for kind, value in (("velocity", 1.), ("acceleration", 10.), ("jerk", 100.))},
        SimpleNamespace(dt=.05, alignment_tolerance_m=1e-15),
    )
    path._enable_geometry_reference_steps()
    with pytest.raises(RuntimeError, match="below active precision"):
        path.advance(start, (), {}, planner, 0.)
    assert path.index == 0 and path._last_advance is None and path.full_reference_q is None
    np.testing.assert_array_equal(path.current_q, start)
    np.testing.assert_array_equal(robot.pose("wrist").translation, np.zeros(3))


def test_checkpoint_restores_partial_full_target_and_control_clock_but_not_observation(references):
    _robot, config, path, planner, start, goal = references
    first = path.advance(start, (), {}, planner, 0.).copy()
    checkpoint = path._command_checkpoint()
    path.advance(first, (), {}, planner, config.dt)
    assert not np.array_equal(path.current_q, first) and path._last_advance == config.dt
    path._restore_unapplied_command(checkpoint)
    np.testing.assert_array_equal(path.current_q, first)
    np.testing.assert_array_equal(path.full_reference_q, goal)
    assert path.index == 0 and path._last_advance == 0.
    assert path._last_timestamp == config.dt and path._waiting_since is None
    with pytest.raises(ValueError, match="current path transaction"):
        path._restore_unapplied_command(checkpoint)


def test_default_playback_keeps_its_original_full_sample_behavior(references):
    _robot, _config, enabled, planner, start, goal = references
    path = TimedJointPath(enabled.robot, fixtures.plan(start, goal),
                         {kind: dict.fromkeys(enabled.robot.independent, value)
                          for kind, value in (("velocity", 1.), ("acceleration", 10.), ("jerk", 100.))},
                         SimpleNamespace(dt=.05, alignment_tolerance_m=.002))
    np.testing.assert_array_equal(path.advance(start, (), {}, planner, 0.), goal)
    assert path.index == 1 and path.full_reference_q is None


def test_reference_can_exceed_the_unchanged_actuator_step_budget(references):
    from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker

    robot, config, path, planner, start, _goal = references
    goal = fixtures.q_at(robot, slide=.003)
    path.configurations = (start, goal)
    reference = path.advance(start, (), {}, planner, 0.)
    reference_step = planner.geometry_deviation(start, reference)
    assert config.alignment_tolerance_m < reference_step <= path._tracking_tolerance
    np.testing.assert_array_equal(reference, goal)
    tracker = FeedbackJointTracker(
        robot, SimpleNamespace(dt=config.dt, max_tracking_error_si=.05),
        dict.fromkeys(robot.independent, 1.), start, start,
    )

    def unchanged_drive_guard(candidate):
        return "entry_drive_geometry_step" if planner.geometry_deviation(start, candidate) > .002 else None

    command = tracker.step(reference, start, {}, planner, (), command_guard=unchanged_drive_guard)
    assert 0. < planner.geometry_deviation(start, command) <= config.alignment_tolerance_m
    np.testing.assert_array_equal(tracker.reference_q, reference)
    assert not np.array_equal(command, reference)


def test_same_call_full_reference_success_is_reused_only_for_the_exact_candidate(references):
    robot, _config, path, _planner, start, _goal = references
    goal = fixtures.q_at(robot, slide=.003)
    path.configurations = (start, goal)
    planner = fixtures.RecordingPlanner(robot, statuses=(None, None, "would_not_be_rechecked"))
    np.testing.assert_array_equal(path.advance(start, (), {}, planner, 0.), goal)
    assert len(planner.segments) == 2 and planner.segment_modes == [False, True]
    assert all(np.array_equal(row[1], goal) for row in planner.segments)
    assert next(planner.statuses) == "would_not_be_rechecked"
    assert path.index == 1 and not path.complete
    np.testing.assert_array_equal(robot.pose("wrist").translation, np.zeros(3))


def test_different_partial_still_validates_both_original_and_partial_segments(references):
    robot, _config, path, _planner, start, goal = references
    planner = fixtures.RecordingPlanner(robot)
    result = path.advance(start, (), {}, planner, 0.)
    assert not np.array_equal(result, goal)
    assert len(planner.segments) == 4 and planner.segment_modes == [False, True, False, True]
    assert all(np.array_equal(row[1], goal) for row in planner.segments[:2])
    assert all(np.array_equal(row[1], result) for row in planner.segments[2:])
    np.testing.assert_array_equal(path.full_reference_q, goal)


def test_full_reference_reuse_does_not_cross_capture_or_scene_changes(references):
    robot, config, path, _planner, start, _goal = references
    goal = fixtures.q_at(robot, slide=.003)
    path.configurations = (start, goal)
    planner = fixtures.RecordingPlanner(robot, statuses=(None, None, "new_capture_blocked"))
    path.advance(start, (), {}, planner, 0.)
    obstacle = object()
    with pytest.raises(RuntimeError, match="full reference rejected: new_capture_blocked"):
        path.advance(goal, (obstacle,), {}, planner, config.dt)
    assert len(planner.segments) == 3 and planner.segments[-1][2] == (obstacle,)
    assert path.index == 1 and not path.complete
    np.testing.assert_array_equal(robot.pose("wrist").translation, [.003, 0., 0.])
