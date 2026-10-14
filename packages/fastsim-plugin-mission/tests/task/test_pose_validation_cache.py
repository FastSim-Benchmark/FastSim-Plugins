"""Exact public pose-validation memo keeps mutable geometry checks intact."""

from types import SimpleNamespace

import pytest
from tests.task.test_bounded_frame_plan import factory as _factory
from tests.task.test_cartesian_frame_plan import setup
from tests.task.test_robot_obstacle_window import pose, robot, sphere

from fastsim_plugin_mission.task.motions.cartesian_frame_plan import _checked_path, _world_aabb
from fastsim_plugin_mission.task.motions.robot_obstacle_window import (
    _POSE_VALIDATION_CACHE_LIMIT,
    RobotObstacleWindow,
)

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
model = pytest.importorskip("fastsim_wholebody_qp.model")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
factory = _factory


def counted_validator(monkeypatch):
    calls = []
    original = model.valid_pose

    def validate(value):
        calls.append(value)
        return original(value)

    monkeypatch.setattr(model, "valid_pose", validate)
    return calls


def test_exact_complete_pose_values_reuse_success_across_distinct_objects(monkeypatch):
    window = RobotObstacleWindow()
    calls = counted_validator(monkeypatch)
    first = pose(1., 2., 3., pin.rpy.rpyToMatrix(.2, -.3, .4))
    before = first.homogeneous.copy()
    assert window._valid_pose(first)
    assert window._valid_pose(first.copy())
    assert window._valid_pose(first)
    assert len(calls) == len(window._valid_poses) == 1
    np.testing.assert_array_equal(first.homogeneous, before)


@pytest.mark.parametrize("part", ["translation", "rotation"])
def test_current_inplace_pose_mutation_gets_a_new_exact_key(monkeypatch, part):
    window = RobotObstacleWindow()
    calls = counted_validator(monkeypatch)
    transform = pose(1.)
    assert window._valid_pose(transform)
    if part == "translation":
        transform.translation[0] = np.nextafter(1., 2.)
    else:
        transform.rotation = pin.rpy.rpyToMatrix(.001, 0., 0.)
    assert window._valid_pose(transform)
    assert window._valid_pose(transform.copy())
    assert len(calls) == len(window._valid_poses) == 2


@pytest.mark.parametrize("part", ["translation", "rotation"])
def test_invalid_mutated_pose_never_hits_or_populates_cache(monkeypatch, part):
    window = RobotObstacleWindow()
    calls = counted_validator(monkeypatch)
    transform = pose()
    assert window._valid_pose(transform)
    if part == "translation":
        transform.translation[0] = float("nan")
    else:
        transform.rotation[0, 0] = 2.
    assert not window._valid_pose(transform)
    assert not window._valid_pose(transform)
    assert len(calls) == 3 and len(window._valid_poses) == 1
    with pytest.raises(ValueError, match="finite rigid"):
        window._world_bounds(coal.Sphere(.01), transform)
    assert len(calls) == 4


def test_non_se3_and_malformed_values_always_use_public_validator(monkeypatch):
    window = RobotObstacleWindow()
    calls = counted_validator(monkeypatch)

    class Malformed:
        @property
        def homogeneous(self):
            pytest.fail("Non-SE3 values must not be inspected to make a cache key")

    malformed = Malformed()
    for value in (None, np.eye(4), malformed, malformed):
        assert not window._valid_pose(value)
    assert len(calls) == 4 and not window._valid_poses


def test_validator_function_identity_prevents_stale_success_reuse(monkeypatch):
    window = RobotObstacleWindow()
    transform = pose()
    first_calls = counted_validator(monkeypatch)
    assert window._valid_pose(transform)
    replacement_calls = []

    def replacement(value):
        replacement_calls.append(value)
        return False

    monkeypatch.setattr(model, "valid_pose", replacement)
    assert not window._valid_pose(transform)
    assert not window._valid_pose(transform)
    assert len(first_calls) == 1 and len(replacement_calls) == 2
    assert len(window._valid_poses) == 1
    assert next(iter(window._valid_poses.values())) is not replacement


def test_lru_is_bounded_and_keeps_recent_values_until_close(monkeypatch):
    window = RobotObstacleWindow()
    calls = counted_validator(monkeypatch)
    assert _POSE_VALIDATION_CACHE_LIMIT == 512
    for index in range(_POSE_VALIDATION_CACHE_LIMIT + 1):
        assert window._valid_pose(pose(float(index)))
    assert len(window._valid_poses) == _POSE_VALIDATION_CACHE_LIMIT
    assert window._valid_pose(pose(float(_POSE_VALIDATION_CACHE_LIMIT)))
    assert len(calls) == _POSE_VALIDATION_CACHE_LIMIT + 1
    assert window._valid_pose(pose())
    assert len(calls) == _POSE_VALIDATION_CACHE_LIMIT + 2
    window._world_bounds(coal.Sphere(.01), pose())
    assert window._bounds
    window.close()
    assert not window._valid_poses and not window._bounds
    assert window._valid_pose(pose())
    assert len(calls) == _POSE_VALIDATION_CACHE_LIMIT + 3
    assert window.select(robot(), (), .01) == ()
    assert not window._valid_poses


def test_world_aabb_reuses_window_validation_but_default_remains_public(monkeypatch):
    window = RobotObstacleWindow()
    calls = counted_validator(monkeypatch)
    shape, transform = coal.Box(.02, .04, .06), pose(.2)
    first = window._world_bounds(shape, transform)
    second = _world_aabb(shape, transform.copy(), {}, -1, pose_validator=window._valid_pose)
    assert len(calls) == 1
    np.testing.assert_array_equal(first[0], second[0])
    np.testing.assert_array_equal(first[1], second[1])
    _world_aabb(shape, transform, {}, -1)
    _world_aabb(shape, transform, {}, -1)
    assert len(calls) == 3
    transform.translation[0] = float("inf")
    for _ in range(2):
        with pytest.raises(ValueError, match="finite rigid"):
            _world_aabb(shape, transform, {}, -1, pose_validator=window._valid_pose)
    assert len(calls) == 5


def test_cache_does_not_waive_complete_obstacle_validation_or_mutate_fk(monkeypatch):
    body = robot((coal.Box(.1, .1, .1), pose()))
    obstacle = sphere("near", .1)
    window = RobotObstacleWindow()
    validate = Obstacle.validate
    obstacle_calls = []

    def inspect(item):
        obstacle_calls.append(item)
        return validate(item)

    monkeypatch.setattr(Obstacle, "validate", inspect)
    before = body.data.oMi[0].homogeneous.copy()
    for _ in range(2):
        assert window.select(body, (obstacle,), .01) == (obstacle,)
    assert obstacle_calls == [obstacle, obstacle]
    np.testing.assert_array_equal(body.data.oMi[0].homogeneous, before)
    obstacle.linear_velocity[0] = float("nan")
    with pytest.raises(ValueError, match="velocities"):
        window.select(body, (obstacle,), .01)
    assert obstacle_calls == [obstacle, obstacle, obstacle]
    np.testing.assert_array_equal(body.data.oMi[0].homogeneous, before)


def test_pose_cache_does_not_reuse_shape_bounds_for_replacement_or_move_geometry():
    body = robot((coal.Sphere(.05), pose()))
    obstacle = sphere("far", .3, radius=.01)
    window = RobotObstacleWindow()
    assert window.select(body, (obstacle,), .01) == ()
    original_pose = obstacle.pose.homogeneous.copy()
    obstacle.shape = coal.Sphere(.3)
    assert window.select(body, (obstacle,), .01) == (obstacle,)
    np.testing.assert_array_equal(obstacle.pose.homogeneous, original_pose)
    bad_shape = SimpleNamespace(aabb_local=SimpleNamespace(min_=np.zeros(3), max_=np.full(3, float("nan"))),
                                computeLocalAABB=lambda: None)
    obstacle.shape = bad_shape
    with pytest.raises(ValueError, match="finite ordered"):
        window.select(body, (obstacle,), .01)


def test_cartesian_uses_shared_pose_validator_without_changing_path_guards(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    obstacle = Obstacle("far", coal.Sphere(.01), pose(2.))
    robot_model = planner.robot
    path = (robot_model.q0, robot_model.configuration({"slide_a": .02, "slide_b": 0.}))
    cached = planner.obstacle_window._valid_pose
    visited = []

    def inspect(value):
        visited.append(value.homogeneous.tobytes())
        return cached(value)

    monkeypatch.setattr(planner.obstacle_window, "_valid_pose", inspect)
    before = robot_model.pose("tool_a").homogeneous.copy()
    result = _checked_path(planner, path, (obstacle,), {}, {}, ("tool_a",), None)
    # Both the complete robot window and the strict Cartesian boxes call the
    # same private validator. Repeated bytes are not cached world placements.
    assert result == (None, 3) and len(visited) > len(set(visited))
    assert planner.planning_runs == 0
    np.testing.assert_array_equal(robot_model.pose("tool_a").homogeneous, before)
    obstacle.pose.translation[0] = float("nan")
    with pytest.raises(ValueError, match="finite rigid"):
        _checked_path(planner, path, (obstacle,), {}, {}, ("tool_a",), None)
    np.testing.assert_array_equal(robot_model.pose("tool_a").homogeneous, before)
