"""Batched conservative pair filtering preserves full sampled admission."""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task.test_bounded_frame_plan import factory as _factory
from tests.task.test_robot_obstacle_window import pose, triangle_mesh

from fastsim_plugin_mission.task.motions import bounded_frame_plan as bounded

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
model = pytest.importorskip("fastsim_wholebody_qp.model")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
factory = _factory


def setup(factory, monkeypatch, **kwargs):
    backend, execution = factory(**kwargs)
    planner = bounded.BoundedFramePlanner(backend._robot, execution, backend.config)
    monkeypatch.setattr(planner.obstacle_window, "select", lambda robot, obstacles, threshold: obstacles)
    return planner


def compare_exact(planner, start, end, obstacles, monkeypatch, held=None):
    calls = []
    distance = model.distance

    def record(*args):
        calls.append(args)
        return distance(*args)

    monkeypatch.setattr(model, "distance", record)
    with monkeypatch.context() as exact:
        exact.setattr(bounded, "_aabb_separated", lambda first, second, threshold: np.zeros(len(first), dtype=bool))
        before = planner.validate_segment(start, end, obstacles, held or {})
    old_calls = len(calls)
    calls.clear()
    after = planner.validate_segment(start, end, obstacles, held or {})
    assert after == before
    assert planner.planning_runs == 0
    return after, old_calls, calls


def test_far_scene_and_self_pairs_skip_distance_without_changing_path_or_fk(factory, monkeypatch):
    planner = setup(factory, monkeypatch)
    robot = planner.robot
    start, end = robot.q0.copy(), robot.configuration({"slide_a": .02, "slide_b": 0.})
    obstacle = Obstacle("far", coal.Box(.01, .01, .01), pose(2., 3., 4.))
    status, old_calls, calls = compare_exact(planner, start, end, (obstacle,), monkeypatch)
    assert status is None and old_calls == 9 and calls == []
    np.testing.assert_array_equal(robot.pose("tool_a").translation, np.zeros(3))
    np.testing.assert_array_equal(robot.pose("tool_b").translation, [0., .4, 0.])


@pytest.mark.parametrize("kind", ["scene", "self"])
def test_collision_in_the_middle_is_not_elided(factory, monkeypatch, kind):
    planner = setup(factory, monkeypatch, separation=0. if kind == "self" else .4)
    robot = planner.robot
    start = robot.configuration({"slide_a": 0., "slide_b": .2})
    end = robot.configuration({"slide_a": .4, "slide_b": .2})
    obstacles = ((Obstacle("middle", coal.Box(.003, .1, .1), pose(.203)),)
                 if kind == "scene" else ())
    status, old_calls, calls = compare_exact(planner, start, end, obstacles, monkeypatch,
                                           held={"slide_b": .2})
    assert status == f"{kind}_collision" and 0 < len(calls) < old_calls
    np.testing.assert_array_equal(robot.pose("tool_a").translation, np.zeros(3))


@pytest.mark.parametrize("gap", [.003-1e-6, .003, .003+1e-15])
@pytest.mark.parametrize("kind", ["scene", "self"])
def test_threshold_and_roundoff_band_keep_exact_distance(factory, monkeypatch, gap, kind):
    planner = setup(factory, monkeypatch, separation=.02+gap if kind == "self" else .4)
    robot = planner.robot
    obstacles = (Obstacle("near", coal.Sphere(.01), pose(.02+gap)),) if kind == "scene" else ()
    status, _, calls = compare_exact(planner, robot.q0, robot.q0, obstacles, monkeypatch)
    assert len(calls) == (2 if status is None else 1)
    if gap < .003:
        assert status == f"{kind}_collision"


def test_allowed_scene_frames_and_explicit_self_exclusions_are_preserved(factory, monkeypatch):
    planner = setup(factory, monkeypatch, separation=.01, exclusions=(("tool_a", "tool_b"),))
    obstacle = Obstacle("allowed", coal.Sphere(.03), pose(),
                        allowed_frames=frozenset({"tool_a", "tool_b"}))
    status, old_calls, calls = compare_exact(planner, planner.robot.q0, planner.robot.q0,
                                           (obstacle,), monkeypatch)
    assert status is None and old_calls == 0 and calls == []


def test_scene_failure_precedes_self_failure_and_scene_order_is_unchanged(factory, monkeypatch):
    planner = setup(factory, monkeypatch, separation=.01)
    obstacles = (Obstacle("first", coal.Sphere(.02), pose()),
                 Obstacle("second", coal.Box(.02, .02, .02), pose()))
    calls = []
    distance = model.distance

    def record(*args):
        calls.append(args)
        return distance(*args)

    monkeypatch.setattr(model, "distance", record)
    assert planner.validate_segment(planner.robot.q0, planner.robot.q0, obstacles, {}) == "scene_collision"
    assert len(calls) == 1 and calls[0][2] is obstacles[0].shape


@pytest.mark.parametrize("kind", ["scene", "self"])
def test_nonfinite_near_distance_is_rejected(factory, monkeypatch, kind):
    planner = setup(factory, monkeypatch, separation=.021 if kind == "self" else .4)
    obstacles = (Obstacle("near", coal.Sphere(.01), pose(.021)),) if kind == "scene" else ()
    monkeypatch.setattr(model, "distance", lambda *args: (float("nan"), None, None))
    assert planner.validate_segment(planner.robot.q0, planner.robot.q0, obstacles, {}) == f"{kind}_collision"


@pytest.mark.parametrize("shape_type", [coal.Halfspace, coal.Plane])
def test_unbounded_scene_geometry_is_always_checked(factory, monkeypatch, shape_type):
    planner = setup(factory, monkeypatch)
    obstacle = Obstacle("surface", shape_type(np.array([0., 0., 1.]), 0.), pose(z=-.012))
    status, _, calls = compare_exact(planner, planner.robot.q0, planner.robot.q0, (obstacle,), monkeypatch)
    assert status == "scene_collision" and len(calls) == 1


def test_world_bounds_refresh_for_replaced_obstacle_pose(factory, monkeypatch):
    planner = setup(factory, monkeypatch)
    robot = planner.robot
    obstacle = Obstacle("moving", coal.Sphere(.01), pose(3.))
    assert planner.validate_segment(robot.q0, robot.q0, (obstacle,), {}) is None
    assert planner.validate_segment(robot.q0, robot.q0, (replace(obstacle, pose=pose()),), {}) == "scene_collision"


@pytest.mark.parametrize("offset,yaw", [((0., 0., 0.), 0.), ((2., -3., .8), 1.2)])
def test_rotated_offset_mesh_near_self_pair_is_not_excluded(factory, monkeypatch, offset, yaw):
    planner = setup(factory, monkeypatch, offset=offset, yaw=yaw)
    geometry = planner.robot.geometry.geometryObjects[0]
    geometry.geometry = triangle_mesh()
    geometry.placement = pose(0., -8., .011, rotation=pin.rpy.rpyToMatrix(0., 0., np.pi/2))
    status, _, calls = compare_exact(planner, planner.robot.q0, planner.robot.q0, (), monkeypatch)
    assert status == "self_collision" and len(calls) == 1


@pytest.mark.parametrize("mode", ["none", "nan", "infinite", "overflow", "boundary"])
def test_batched_lower_bound_cannot_skip_unbounded_or_nonfinite_pairs(mode):
    first = (np.zeros(3), np.zeros(3), 1.)
    second = (np.full(3, 1.), np.full(3, 1.), 1.)
    if mode == "none":
        first = None
    elif mode == "nan":
        second = (np.full(3, np.nan), np.full(3, np.nan), 1.)
    elif mode == "infinite":
        second = (np.full(3, np.inf), np.full(3, np.inf), float("inf"))
    elif mode == "overflow":
        first = (np.full(3, -1e308), np.full(3, -1e308), 1e308)
        second = (np.full(3, 1e308), np.full(3, 1e308), 1e308)
    else:
        second = (np.array([.003, 0., 0.]), np.array([.003, 0., 0.]), 1.)
    assert not bounded._aabb_separated((first,), (second,), .003)[0]


@pytest.mark.parametrize("world_scale", [1., 20., 1e8])
def test_world_scale_roundoff_band_is_retained(world_scale):
    point = np.array([world_scale, 0., 0.])
    tolerance = 64*np.finfo(float).eps*world_scale
    first = (point, point, world_scale)
    nearby = point+np.array([.003+tolerance*.5, 0., 0.])
    second = (nearby, nearby, max(world_scale, float(np.max(np.abs(nearby)))))
    assert not bounded._aabb_separated((first,), (second,), .003)[0]


@pytest.mark.parametrize("mode", ["nan", "overflow"])
def test_nonfinite_robot_bounds_or_pair_subtraction_keeps_narrow_phase(factory, monkeypatch, mode):
    planner = setup(factory, monkeypatch)
    geometry = planner.robot.geometry.geometryObjects
    if mode == "nan":
        # Invalid world placement must not establish pair separation.
        geometry[0].placement = pose(float("nan"))
    else:
        # Both finite world boxes are valid, but subtracting them overflows.
        geometry[0].placement = pose(-1e308)
        geometry[1].placement = pose(1e308)
    calls = []
    monkeypatch.setattr(model, "distance", lambda *args: calls.append(args) or (float("nan"), None, None))
    assert planner.validate_segment(planner.robot.q0, planner.robot.q0, (), {}) == "self_collision"
    assert len(calls) == 1


def test_distance_exception_restores_fk_and_does_not_touch_solver(factory, monkeypatch):
    planner = setup(factory, monkeypatch)
    robot = planner.robot
    start = robot.configuration({"slide_a": .1, "slide_b": 0.})
    end = robot.configuration({"slide_a": .12, "slide_b": 0.})
    monkeypatch.setattr(planner.execution, "step", lambda *args: pytest.fail("validation must not solve"))
    monkeypatch.setattr(planner.execution, "reset", lambda **kwargs: pytest.fail("validation must not reset"))

    def failure(*args):
        raise RuntimeError("exact distance failed")

    monkeypatch.setattr(model, "distance", failure)
    with pytest.raises(RuntimeError, match="exact distance failed"):
        planner.validate_segment(start, end, (Obstacle("near", coal.Sphere(.01), pose(.122)),), {})
    np.testing.assert_array_equal(robot.pose("tool_a").translation, [.1, 0., 0.])


def test_sampling_budget_and_limit_rejection_keep_priority(factory, monkeypatch):
    planner = setup(factory, monkeypatch)
    robot = planner.robot
    calls = []
    monkeypatch.setattr(model, "distance", lambda *args: calls.append(args) or (0., None, None))
    planner.max_collision_samples = 1
    end = robot.configuration({"slide_a": .02, "slide_b": 0.})
    assert planner.validate_segment(robot.q0, end, (), {}) == "collision_sample_budget"
    assert calls == []
    illegal = robot.configuration({"slide_a": 1.1, "slide_b": 0.})
    assert planner.validate_segment(illegal, illegal, (), {}).startswith("joint_limit:slide_a:")
    assert calls == []


def test_local_nonfinite_shape_bounds_keep_narrow_phase(factory, monkeypatch):
    planner = setup(factory, monkeypatch)
    shape = SimpleNamespace(aabb_local=SimpleNamespace(min_=np.full(3, np.nan), max_=np.ones(3)),
                            computeLocalAABB=lambda: None)
    obstacle = SimpleNamespace(name="invalid", shape=shape, pose=pose(), allowed_frames=frozenset())
    calls = []
    monkeypatch.setattr(model, "distance", lambda *args: calls.append(args) or (float("nan"), None, None))
    assert planner.validate_segment(planner.robot.q0, planner.robot.q0, (obstacle,), {}) == "scene_collision"
    assert len(calls) == 1
