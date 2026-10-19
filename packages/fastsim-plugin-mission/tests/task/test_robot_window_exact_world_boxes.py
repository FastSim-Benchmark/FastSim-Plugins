"""Exact box arithmetic memo never certifies collision or scene validity."""

from types import SimpleNamespace

import pytest
from tests.task.test_robot_obstacle_window import coal, np, pin, pose, robot, sphere

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.motions.robot_obstacle_window import (
    _WORLD_BOUNDS_CACHE_LIMIT,
    RobotObstacleWindow,
)


@pytest.fixture
def transforms(monkeypatch):
    calls = []
    original = pin.SE3.act

    def counted(transform, point):
        calls.append(transform.homogeneous.copy())
        return original(transform, point)

    monkeypatch.setattr(pin.SE3, "act", counted)
    return calls


def test_exact_box_values_reuse_arithmetic_and_return_readonly_results(transforms):
    window = RobotObstacleWindow()
    shape, transform = coal.Box(.02, .04, .06), pose(1., 2., 3.)
    before = transform.homogeneous.copy()
    first = window._world_bounds(shape, transform)
    second = window._world_bounds(shape, transform.copy())
    assert len(transforms) == len(window._world_boxes) == 1
    assert first[0] is second[0] and first[1] is second[1]
    np.testing.assert_array_equal(first[0], [0.99, 1.98, 2.97])
    np.testing.assert_array_equal(first[1], [1.01, 2.02, 3.03])
    for values in first:
        assert not values.flags.writeable
        with pytest.raises(ValueError):
            values[0] = 0.
    np.testing.assert_array_equal(transform.homogeneous, before)


@pytest.mark.parametrize("part", ["translation", "rotation"])
def test_current_complete_pose_bytes_miss_on_even_a_small_change(transforms, part):
    window = RobotObstacleWindow()
    shape, transform = coal.Box(.02, .04, .06), pose(1.)
    first = window._world_bounds(shape, transform)
    if part == "translation":
        transform.translation[0] = np.nextafter(1., 2.)
    else:
        transform.rotation = pin.rpy.rpyToMatrix(.001, .002, .003)
    changed = window._world_bounds(shape, transform)
    assert len(transforms) == len(window._world_boxes) == 2
    assert changed[0] is not first[0]
    expected = RobotObstacleWindow()._world_bounds(shape, transform)
    np.testing.assert_array_equal(changed[0], expected[0])
    np.testing.assert_array_equal(changed[1], expected[1])


def test_current_saved_local_values_are_math_inputs_and_new_wrappers_still_compute_bounds(transforms):
    computes = []

    def shape(lower, upper):
        return SimpleNamespace(aabb_local=SimpleNamespace(min_=np.array(lower), max_=np.array(upper)),
                               computeLocalAABB=lambda: computes.append(True))

    window = RobotObstacleWindow()
    first = shape((2., 3., 4.), (4., 6., 8.))
    same = shape((2., 3., 4.), (4., 6., 8.))
    placement = pose(rotation=pin.rpy.rpyToMatrix(0., 0., np.pi/2))
    initial = window._world_bounds(first, placement)
    repeated = window._world_bounds(same, placement)
    assert computes == [True, True] and len(transforms) == 1
    assert repeated[0] is initial[0]
    # This controls the already saved values used by the original local cache;
    # it does not claim automatic detection of in-place native topology edits.
    window._bounds[id(same)][1][0] = 1.
    changed = window._world_bounds(same, placement)
    assert len(transforms) == len(window._world_boxes) == 2
    assert changed[0] is not initial[0]


def test_equal_shape_boxes_do_not_reuse_narrow_phase_geometry(transforms, monkeypatch):
    import fastsim_wholebody_qp.model as model

    window = RobotObstacleWindow()
    body = robot((coal.Sphere(.05), pose()))
    planner = object.__new__(BoundedFramePlanner)
    planner.robot, planner.obstacle_window = body, window
    planner.config = SimpleNamespace(safe_distance=.002, alignment_tolerance_m=0.)
    planner.frames, planner.self_pairs = ("tool",), ()
    rounded = sphere("rounded", .095, .049, .049, radius=.05)
    squared = sphere("squared", .095, .049, .049, radius=.05)
    squared.shape = coal.Box(.1, .1, .1)
    original = model.distance
    checked = []

    def distance(first, first_pose, second, second_pose):
        checked.append(second)
        return original(first, first_pose, second, second_pose)

    monkeypatch.setattr(model, "distance", distance)
    assert planner._collision_status((rounded,), {}) is None
    assert planner._collision_status((squared,), {}) == "scene_collision"
    assert len(checked) == 2 and checked[0] is rounded.shape and checked[1] is squared.shape
    assert len(transforms) == len(window._world_boxes) == 2
    np.testing.assert_array_equal(body.data.oMi[0].homogeneous, pin.SE3.Identity().homogeneous)


def test_replaced_act_callable_cannot_use_an_old_mathematical_box(monkeypatch):
    window = RobotObstacleWindow()
    shape, transform = coal.Box(.1, .1, .1), pose()
    first = window._world_bounds(shape, transform)
    original = pin.SE3.act

    def shifted(active, point):
        return original(active, point)+np.array([.1, 0., 0.])

    monkeypatch.setattr(pin.SE3, "act", shifted)
    changed = window._world_bounds(shape, transform)
    assert len(window._world_boxes) == 2
    np.testing.assert_allclose(changed[0]-first[0], [.1, 0., 0.])
    assert any(value[0] is shifted for value in window._world_boxes.values())


@pytest.mark.parametrize("invalid", ["pose", "bounds", "overflow"])
def test_invalid_inputs_and_overflow_never_cache_a_world_box(invalid):
    window = RobotObstacleWindow()
    shape, transform = coal.Box(.1, .1, .1), pose()
    if invalid == "pose":
        transform.translation[0] = float("nan")
        reason = "finite rigid"
    else:
        magnitude = float("nan") if invalid == "bounds" else 1e308
        shape = SimpleNamespace(aabb_local=SimpleNamespace(min_=np.full(3, -magnitude),
                                                          max_=np.full(3, magnitude)),
                                computeLocalAABB=lambda: None)
        reason = "finite ordered" if invalid == "bounds" else "finite transformed"
        if invalid == "overflow":
            transform = pose(1e308, rotation=pin.rpy.rpyToMatrix(0., 0., np.pi/4))
    for _ in range(2):
        with pytest.raises(ValueError, match=reason):
            window._world_bounds(shape, transform)
    assert not window._world_boxes


def test_lru_is_bounded_and_close_and_empty_scene_clear_both_memos(transforms):
    window = RobotObstacleWindow()
    shape = coal.Box(.1, .1, .1)
    assert _WORLD_BOUNDS_CACHE_LIMIT == 512
    for index in range(_WORLD_BOUNDS_CACHE_LIMIT+1):
        window._world_bounds(shape, pose(float(index)))
    assert len(window._world_boxes) == _WORLD_BOUNDS_CACHE_LIMIT
    window._world_bounds(shape, pose(float(_WORLD_BOUNDS_CACHE_LIMIT)))
    assert len(transforms) == _WORLD_BOUNDS_CACHE_LIMIT+1
    window._world_bounds(shape, pose())
    assert len(transforms) == _WORLD_BOUNDS_CACHE_LIMIT+2
    window.close()
    assert not window._world_boxes and not window._bounds and not window._valid_poses
    window._world_bounds(shape, pose())
    assert window.select(robot(), (), .002) == ()
    assert not window._world_boxes and not window._bounds and not window._valid_poses


def test_hits_keep_obstacle_validation_expansion_and_halfspace_checks(monkeypatch):
    import fastsim_wholebody_qp as native

    body, obstacle = robot((coal.Box(.1, .1, .1), pose())), sphere("near", .1)
    window = RobotObstacleWindow()
    validate = native.Obstacle.validate
    calls = []

    def checked(item):
        calls.append(item)
        return validate(item)

    monkeypatch.setattr(native.Obstacle, "validate", checked)
    assert window.select(body, (obstacle,), .002) == (obstacle,)
    assert window.select(body, (obstacle,), .002) == (obstacle,)
    obstacle.linear_velocity[0] = float("nan")
    with pytest.raises(ValueError, match="velocities"):
        window.select(body, (obstacle,), .002)
    assert calls == [obstacle]*3
    halfspace = coal.Halfspace(np.array([0., 0., 1.]), 0.)
    with pytest.raises(ValueError, match="finite bounds"):
        window._world_bounds(halfspace, pose())


def test_existing_shape_identity_local_cache_semantics_are_not_redefined(transforms):
    shape = SimpleNamespace(aabb_local=SimpleNamespace(min_=np.full(3, -.05), max_=np.full(3, .05)),
                            computeLocalAABB=lambda: None)
    window = RobotObstacleWindow()
    original = window._world_bounds(shape, pose())
    shape.aabb_local.min_[:] = -.2
    shape.aabb_local.max_[:] = .2
    unchanged = window._world_bounds(shape, pose())
    assert unchanged[0] is original[0] and len(transforms) == 1


def test_supported_pose_subclass_keeps_its_original_act_behavior_without_memo():
    class OffsetPose(pin.SE3):
        offset = 0.

        def act(self, point):
            return pin.SE3.act(self, point)+np.array([self.offset, 0., 0.])

    window = RobotObstacleWindow()
    transform = OffsetPose(pin.SE3.Identity())
    assert window._valid_pose(transform)
    first = window._world_bounds(coal.Box(.1, .1, .1), transform)
    transform.offset = .1
    second = window._world_bounds(coal.Box(.1, .1, .1), transform)
    np.testing.assert_allclose(second[0]-first[0], [.1, 0., 0.])
    assert not window._world_boxes
