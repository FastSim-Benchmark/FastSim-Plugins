"""Measured hold recovery preserves raw geometry and closes its error budget."""

import pytest
from tests.task.test_bounded_frame_plan import factory as _factory
from tests.task.test_bounded_frame_plan import pose

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner

coal = pytest.importorskip("coal")
np = pytest.importorskip("numpy")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
factory = _factory


@pytest.mark.parametrize("kind", ["prismatic", "revolute", "continuous"])
def test_bounded_measured_hold_recovery_checks_raw_samples_and_restores_start(factory, monkeypatch, kind):
    backend, execution = factory(rotating_second=kind == "revolute", continuous_second=kind == "continuous")
    robot = backend._robot
    error = .0015 if kind == "prismatic" else .0075
    start = robot.configuration({"slide_a": 0., "slide_b": error})
    end = robot.configuration({"slide_a": .2, "slide_b": 0.})
    original = start.copy()
    planner = BoundedFramePlanner(robot, execution, backend.config)
    original_collision = planner._collision_status
    samples = []

    def check_collision(obstacles, bounds):
        samples.append(robot.pose("tool_b").copy())
        return original_collision(obstacles, bounds)

    # Record the actual geometry visited by the normal collision checker.
    monkeypatch.setattr(planner, "_collision_status", check_collision)

    def forbidden(*_args, **_kwargs):
        pytest.fail("segment validation must not mutate numerical solver history")

    monkeypatch.setattr(execution, "step", forbidden)
    monkeypatch.setattr(execution, "reset", forbidden)
    assert planner.validate_segment(start, end, (), {"slide_b": 0.}, measured_start=True) is None
    assert len(samples) >= 3
    assert planner.planning_runs == 0
    np.testing.assert_array_equal(start, original)
    np.testing.assert_allclose(robot.positions(start)["slide_b"], error)
    np.testing.assert_allclose(robot.pose("tool_a").translation, [0., 0., 0.])
    if kind == "prismatic":
        assert samples[0].translation[0] == pytest.approx(error)
        assert samples[-1].translation[0] == pytest.approx(0.)
        assert any(0. < sample.translation[0] < error for sample in samples[1:-1])
    else:
        assert not np.allclose(samples[0].rotation, samples[-1].rotation)
        np.testing.assert_allclose(samples[-1].rotation, np.eye(3))


@pytest.mark.parametrize("kind", ["prismatic", "revolute", "continuous"])
def test_hold_recovery_rejects_error_beyond_the_corresponding_unit_budget(factory, kind):
    backend, execution = factory(rotating_second=kind == "revolute", continuous_second=kind == "continuous")
    robot = backend._robot
    tolerance = backend.config.alignment_tolerance_m if kind == "prismatic" else backend.config.alignment_tolerance_rad
    start = robot.configuration({"slide_a": 0., "slide_b": tolerance + 1e-5})
    end = robot.configuration({"slide_a": .2, "slide_b": 0.})
    planner = BoundedFramePlanner(robot, execution, backend.config)
    assert planner.validate_segment(start, end, (), {"slide_b": 0.}, measured_start=True) == "held_position_mismatch"
    assert robot.positions(start)["slide_b"] == pytest.approx(tolerance + 1e-5)


@pytest.mark.parametrize("endpoint_error", [-2e-6, 2e-6])
def test_measured_hold_recovery_still_requires_a_strict_endpoint(factory, endpoint_error):
    backend, execution = factory()
    robot = backend._robot
    start = robot.configuration({"slide_a": 0., "slide_b": .0015})
    end = robot.configuration({"slide_a": .2, "slide_b": endpoint_error})
    planner = BoundedFramePlanner(robot, execution, backend.config)
    assert planner.validate_segment(start, end, (), {"slide_b": 0.}, measured_start=True) == "held_position_mismatch"


def test_recovery_hold_band_does_not_hide_an_intermediate_collision(factory):
    backend, execution = factory()
    robot = backend._robot
    planner = BoundedFramePlanner(robot, execution, backend.config)
    start = robot.configuration({"slide_a": 0., "slide_b": .0015})
    end = robot.configuration({"slide_a": .4, "slide_b": 0.})
    blocker = Obstacle("middle_of_recovery", coal.Box(.003, .1, .1), pose(.203))
    held = {"slide_b": 0.}
    assert planner.validate_segment(start, end, (), held, measured_start=True) is None
    assert planner.validate_segment(start, start, (blocker,), {"slide_b": .0015}) is None
    assert planner.validate_segment(end, end, (blocker,), held) is None
    assert planner.validate_segment(start, end, (blocker,), held, measured_start=True) == "scene_collision"
    np.testing.assert_allclose(robot.pose("tool_b").translation, [.0015, .4, 0.])


def test_unmeasured_segment_and_planning_keep_the_original_strict_hold_contract(factory):
    backend, execution = factory()
    robot = backend._robot
    planner = BoundedFramePlanner(robot, execution, backend.config)
    start = robot.configuration({"slide_a": 0., "slide_b": .0015})
    end = robot.configuration({"slide_a": .2, "slide_b": 0.})
    assert planner.validate_segment(start, end, (), {"slide_b": 0.}) == "held_position_mismatch"
    result = planner.plan(start, ({"tool_a": pose(.2)},), (), {"slide_b": 0.})
    assert not result.success and result.status == "held_position_mismatch"
