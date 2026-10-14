"""Strict per-pair broad phase preserves exact rejection and sampling policy."""

from dataclasses import replace
from itertools import product
from types import SimpleNamespace

import pytest
from tests.task.test_bounded_frame_plan import factory as _factory
from tests.task.test_cartesian_frame_plan import setup
from tests.task.test_robot_obstacle_window import pose, triangle_mesh

from fastsim_plugin_mission.task.motions import cartesian_frame_plan as cartesian

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
model = pytest.importorskip("fastsim_wholebody_qp.model")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
factory = _factory


def planner_for(factory, monkeypatch, **kwargs):
    _, planner = setup(factory, monkeypatch, **kwargs)
    planner.config = replace(planner.config, safe_distance=.002, alignment_tolerance_m=.002)
    return planner


def check(planner, path, obstacles=(), guard=None):
    return cartesian._checked_path(planner, path, obstacles, {}, {}, ("tool_a",), guard)


def compare_exact(planner, path, obstacles, monkeypatch):
    calls = []
    distance = model.distance

    def record(*args):
        calls.append(args)
        return distance(*args)

    monkeypatch.setattr(model, "distance", record)
    with monkeypatch.context() as exact:
        exact.setattr(cartesian, "_aabb_separated", lambda *args: False)
        before = check(planner, path, obstacles)
    old_count = len(calls)
    calls.clear()
    after = check(planner, path, obstacles)
    assert after == before
    assert planner.planning_runs == 0
    return after, old_count, calls


def test_far_self_and_scene_near_only_another_body_skip_exact_work_without_changing_samples(
    factory, monkeypatch,
):
    planner = planner_for(factory, monkeypatch)
    robot = planner.robot
    path = (robot.q0, robot.configuration({"slide_a": .02, "slide_b": 0.}))
    # The full-robot scene window admits this body, but it is far from tool_a.
    obstacle = Obstacle("near_nonstrict_tool", coal.Sphere(.001), pose(0., .4115))
    result, old_count, calls = compare_exact(planner, path, (obstacle,), monkeypatch)
    assert result == (None, 3) and old_count == 6 and not calls
    visited = []
    assert check(planner, path, (obstacle,), guard=lambda q: visited.append(robot.positions(q)["slide_a"])) == result
    assert visited == pytest.approx([0., .01, .02])
    np.testing.assert_array_equal(robot.pose("tool_a").translation, np.zeros(3))


@pytest.mark.parametrize("gap", [.001, .002, .002+1e-15])
def test_near_self_pair_and_roundoff_boundary_retain_exact_distance(factory, monkeypatch, gap):
    planner = planner_for(factory, monkeypatch, separation=.02+gap)
    result, old_count, calls = compare_exact(planner, (planner.robot.q0,), (), monkeypatch)
    assert old_count == len(calls) == 1 and result[1] == 1
    if gap == .001:
        assert result[0] == "strict_tool_self_clearance:tool_a:tool_b"


def test_excluded_self_pair_is_not_reintroduced(factory, monkeypatch):
    planner = planner_for(factory, monkeypatch, separation=.021, exclusions=(("tool_a", "tool_b"),))
    result, old_count, calls = compare_exact(planner, (planner.robot.q0,), (), monkeypatch)
    assert result == (None, 1) and old_count == 0 and not calls


def test_ordinary_later_collision_keeps_priority_over_strict_start_gap(factory, monkeypatch):
    planner = planner_for(factory, monkeypatch, separation=.021)
    robot = planner.robot
    obstacle = Obstacle("later_ordinary_collision", coal.Box(.001, .1, .1), pose(.03))
    path = (robot.q0, robot.configuration({"slide_a": .04, "slide_b": 0.}))
    result, _, _ = compare_exact(planner, path, (obstacle,), monkeypatch)
    assert result == ("scene_collision", 0)


def test_rotated_offcenter_robot_mesh_keeps_near_self_pair(factory, monkeypatch):
    planner = planner_for(factory, monkeypatch)
    geometry = planner.robot.geometry.geometryObjects[0]
    geometry.geometry = triangle_mesh()
    geometry.placement = pose(0., -8., .011, rotation=pin.rpy.rpyToMatrix(0., 0., np.pi/2))
    result, old_count, calls = compare_exact(planner, (planner.robot.q0,), (), monkeypatch)
    assert result == ("strict_tool_self_clearance:tool_a:tool_b", 1)
    assert old_count == len(calls) == 1


@pytest.mark.parametrize("kind", ["self", "scene"])
def test_nonfinite_near_pair_distance_keeps_its_original_rejection(factory, monkeypatch, kind):
    planner = planner_for(factory, monkeypatch, separation=.021 if kind == "self" else .4)
    obstacles = (Obstacle("near", coal.Sphere(.01), pose(.021)),) if kind == "scene" else ()
    monkeypatch.setattr(model, "distance", lambda *args: (float("nan"), None, None))
    assert check(planner, (planner.robot.q0,), obstacles) == (
        "strict_tool_self_clearance:tool_a:tool_b" if kind == "self" else "strict_tool_scene_clearance:tool_a:near", 1,
    )


@pytest.mark.parametrize("shape_type", ["halfspace", "plane"])
def test_unbounded_scene_shapes_retain_exact_checks(factory, monkeypatch, shape_type):
    planner = planner_for(factory, monkeypatch)
    shape = (coal.Halfspace if shape_type == "halfspace" else coal.Plane)(np.array([0., 0., 1.]), 0.)
    obstacle = Obstacle(shape_type, shape, pose(z=-.011))
    result, _, calls = compare_exact(planner, (planner.robot.q0,), (obstacle,), monkeypatch)
    assert result == (f"strict_tool_scene_clearance:tool_a:{shape_type}", 1) and calls


def convex_tetrahedron():
    vertices, triangles = coal.StdVec_Vec3s(), coal.StdVec_Triangle()
    vertices.extend(np.array(value) for value in [(0., 0., 0.), (.02, 0., 0.), (0., .02, 0.), (0., 0., .02)])
    triangles.extend(coal.Triangle(*face) for face in [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)])
    return coal.Convex(vertices, triangles)


@pytest.mark.parametrize("shape", [
    pytest.param(lambda: coal.Sphere(.01), id="sphere"),
    pytest.param(lambda: coal.Box(.02, .03, .04), id="box"),
    pytest.param(lambda: coal.Capsule(.01, .02), id="capsule"),
    pytest.param(lambda: coal.Cylinder(.01, .02), id="cylinder"),
    pytest.param(lambda: coal.Cone(.01, .02), id="cone"),
    pytest.param(lambda: coal.Ellipsoid(.01, .02, .03), id="ellipsoid"),
    pytest.param(lambda: coal.TriangleP(np.zeros(3), np.array([.01, 0., 0.]), np.array([0., .02, 0.])), id="triangle"),
    pytest.param(convex_tetrahedron, id="convex"),
    pytest.param(triangle_mesh, id="mesh"),
])
def test_complete_rotated_aabb_contains_every_local_box_corner(shape):
    shape = shape()
    shape.computeLocalAABB()
    lower, upper = np.array(shape.aabb_local.min_), np.array(shape.aabb_local.max_)
    transform = pose(2., -3., .5, rotation=pin.rpy.rpyToMatrix(.3, -.4, 1.2))
    box = cartesian._world_aabb(shape, transform, {}, -1)
    corners = np.asarray([transform.act(np.array(point)) for point in product(*zip(lower, upper, strict=True))])
    np.testing.assert_allclose(box[0], corners.min(axis=0), atol=1e-14)
    np.testing.assert_allclose(box[1], corners.max(axis=0), atol=1e-14)


@pytest.mark.parametrize("lower,upper", [(float("nan"), 1.), (-1., float("inf")), (2., 1.)])
def test_invalid_local_bounds_never_establish_separation(lower, upper):
    shape = SimpleNamespace(aabb_local=SimpleNamespace(min_=np.full(3, lower), max_=np.full(3, upper)),
                            computeLocalAABB=lambda: None)
    with pytest.raises(ValueError, match="finite ordered local shape bounds"):
        cartesian._world_aabb(shape, pose(100.), {}, -1)


def test_only_local_bounds_are_cached_and_world_placements_refresh():
    calls = []
    shape = SimpleNamespace(aabb_local=SimpleNamespace(min_=np.array([8., 0., 0.]), max_=np.array([10., .1, .02])),
                            computeLocalAABB=lambda: calls.append(1))
    cache = {}
    first = cartesian._world_aabb(shape, pose(), cache, -1)
    later = cartesian._world_aabb(shape, pose(-8.), cache, -1)
    assert calls == [1]
    np.testing.assert_allclose(first[0], [8., 0., 0.])
    np.testing.assert_allclose(later[0], [0., 0., 0.])
    cartesian._world_aabb(shape, pose(), {}, -1)
    assert calls == [1, 1]
    with pytest.raises(ValueError, match="finite rigid geometry poses"):
        cartesian._world_aabb(shape, pose(float("nan")), cache, -1)


def test_new_checked_path_observes_replaced_shape_at_the_same_robot_index(factory, monkeypatch):
    planner = planner_for(factory, monkeypatch)
    robot = planner.robot
    obstacle = Obstacle("near_replacement", coal.Sphere(.01), pose(.023))
    assert check(planner, (robot.q0,), (obstacle,)) == (None, 1)
    robot.geometry.geometryObjects[0].geometry = coal.Sphere(.012)
    assert check(planner, (robot.q0,), (obstacle,)) == (
        "strict_tool_scene_clearance:tool_a:near_replacement", 1,
    )


@pytest.mark.parametrize("world_scale", [1., 20., 1e8])
def test_batched_pair_mask_matches_scalar_roundoff_and_unbounded_policy(world_scale):
    threshold = .002
    tolerance = 64*np.finfo(float).eps*world_scale
    point = np.array([world_scale, 0., 0.])
    first = [(point, point, world_scale)]*8
    gaps = [0., .001, threshold, threshold+tolerance*.5, threshold+tolerance,
            threshold+tolerance*2, .1, 1.]
    second = [(point+np.array([gap, 0., 0.]), point+np.array([gap, 0., 0.]),
               max(world_scale, float(np.max(np.abs(point+np.array([gap, 0., 0.]))))))
              for gap in gaps]
    first += [None, (np.full(3, -1e308), np.full(3, -1e308), 1e308)]
    second += [second[0], (np.full(3, 1e308), np.full(3, 1e308), 1e308)]
    expected = []
    for a, b in zip(first, second, strict=True):
        if a is None or b is None:
            expected.append(False)
            continue
        with np.errstate(over="ignore", invalid="ignore"):
            separation = np.maximum(0., np.maximum(a[0]-b[1], b[0]-a[1]))
            lower = float(np.linalg.norm(separation))
        margin = 64*np.finfo(float).eps*max(a[2], b[2], threshold)
        expected.append(bool(np.isfinite(lower) and lower > threshold+margin))
    np.testing.assert_array_equal(cartesian._aabb_separated(first, second, threshold), expected)
