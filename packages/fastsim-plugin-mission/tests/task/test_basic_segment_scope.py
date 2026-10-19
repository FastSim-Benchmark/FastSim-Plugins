"""Worker-local basic receipts preserve real sampled collision admission."""

from types import SimpleNamespace

import pytest
from tests.task import test_bounded_frame_plan as fixtures
from tests.task.test_bounded_frame_plan import coal, np, pin, pose

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner, _BasicSegmentScope

factory = fixtures.factory


@pytest.fixture
def checked(factory):
    backend, execution = factory()
    robot = backend._robot
    planner = BoundedFramePlanner(robot, execution, backend.config)
    start = robot.q0.copy()
    end = robot.configuration({"slide_a": .03, "slide_b": .01})
    state = SimpleNamespace(timestamp=1., world_from_model=pin.SE3.Identity())
    scope = _BasicSegmentScope(planner, state, enabled=True)
    yield planner, scope, state, start, end
    scope.close()


def test_real_native_success_is_reused_and_restores_start_fk(checked):
    planner, scope, _, start, end = checked
    assert scope.check(start, end, (), {}, measured_start=True) is None
    assert scope.trusted and scope.checks == 1 and scope.reuses == 0
    planner.robot.update(end)
    assert scope.check(start.copy(), end.copy(), (), {}, measured_start=True) is None
    assert scope.checks == 1 and scope.reuses == 1
    np.testing.assert_array_equal(planner.robot.pose("tool_a").translation, np.zeros(3))


def test_previous_strict_flag_is_distinct_from_measured_start_recovery(checked):
    planner, scope, _, start, end = checked
    start[0] = -1.001
    end[0] = -.99
    assert scope.check(start, end, (), {}, measured_start=True) is None
    assert scope.check(start, end, (), {}, measured_start=False).startswith("joint_limit:")
    assert scope.reuses == 0
    assert scope.checks == 2
    assert not scope._passes
    assert planner.planning_runs == 0


def test_partial_target_does_not_consume_full_target_basic_proof(checked):
    _, scope, _, start, end = checked
    assert scope.check(start, end, (), {}) is None
    partial = pin.integrate(scope.planner.robot.model, start, .5*pin.difference(scope.planner.robot.model, start, end))
    assert scope.check(start, partial, (), {}) is None
    assert scope.checks == 2 and scope.reuses == 0


def test_actual_collision_failure_never_creates_a_pass(checked):
    from fastsim_wholebody_qp import Obstacle

    planner, scope, _, start, end = checked
    obstacle = Obstacle("blocker", coal.Box(.002, .1, .1), pose(.02))
    assert scope.check(start, end, (obstacle,), {}, measured_start=True) == "scene_collision"
    assert not scope._passes
    assert scope.check(start, end, (obstacle,), {}, measured_start=True) == "scene_collision"
    assert scope.checks == 2 and scope.reuses == 0
    np.testing.assert_array_equal(planner.robot.pose("tool_a").translation, np.zeros(3))


def test_disabled_native_scope_preserves_the_original_validation(checked):
    planner, scope, _, start, end = checked
    scope.enabled = False
    for _ in range(2):
        assert scope.check(start, end, (), {}) is None
    assert not scope.trusted and scope.checks == 2 and scope.reuses == 0
    assert planner.planning_runs == 0


def test_unknown_owner_is_disabled_even_with_an_existing_pass(checked):
    _, scope, _, start, end = checked
    assert scope.check(start, end, (), {}) is None
    scope.owner_check = lambda: False
    assert scope.check(start, end, (), {}) is None
    assert not scope.trusted and scope.checks == 2 and scope.reuses == 0
    assert not scope._passes
