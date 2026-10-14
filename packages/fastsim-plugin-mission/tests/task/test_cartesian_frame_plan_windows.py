"""Strict Cartesian scene checks reuse fresh conservative obstacle windows."""

from dataclasses import replace

import pytest
from tests.task.test_bounded_frame_plan import factory as _factory
from tests.task.test_cartesian_frame_plan import setup
from tests.task.test_robot_obstacle_window import pose, triangle_mesh

from fastsim_plugin_mission.task.motions import cartesian_frame_plan
from fastsim_plugin_mission.task.motions.cartesian_frame_plan import _checked_path

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
model = pytest.importorskip("fastsim_wholebody_qp.model")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
factory = _factory


def planner_for(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    planner.config = replace(planner.config, safe_distance=.002, alignment_tolerance_m=.002)
    return planner


def check(planner, path, obstacles, *, strict=("tool_a",), guard=None):
    return _checked_path(planner, path, obstacles, {}, {}, strict, guard)


def scene_distance_calls(monkeypatch, obstacles):
    shapes = tuple(item.shape for item in obstacles)
    calls = []
    original = model.distance

    def distance(a, pa, b, pb):
        if any(b is shape for shape in shapes):
            calls.append(b)
        return original(a, pa, b, pb)

    monkeypatch.setattr(model, "distance", distance)
    return calls


def test_far_scene_skips_narrowphase_without_changing_samples_fk_or_history(factory, monkeypatch):
    planner = planner_for(factory, monkeypatch)
    robot = planner.robot
    path = (robot.q0, robot.configuration({"slide_a": .02, "slide_b": 0.}))
    obstacles = tuple(Obstacle(f"far_{index}", coal.Sphere(.01), pose(2.+index)) for index in range(12))
    calls = scene_distance_calls(monkeypatch, obstacles)
    original = planner.obstacle_window.select

    def unfiltered_strict(robot, obstacles, margin):
        # Reproduce the previous strict layer, retaining ordinary broad phase.
        return tuple(obstacles) if margin == planner.config.safe_distance else original(robot, obstacles, margin)

    monkeypatch.setattr(planner.obstacle_window, "select", unfiltered_strict)
    with monkeypatch.context() as exact:
        exact.setattr(cartesian_frame_plan, "_aabb_separated", lambda *args: False)
        before = check(planner, path, obstacles, strict=("tool_a", "tool_b"))
    assert len(calls) == 72
    calls.clear()
    monkeypatch.setattr(planner.obstacle_window, "select", original)
    visited = []
    after = check(planner, path, obstacles, strict=("tool_a", "tool_b"),
                  guard=lambda q: visited.append(robot.positions(q)["slide_a"]))
    assert before == after == (None, 3) and calls == []
    assert visited == pytest.approx([0., .01, .02])
    assert planner.planning_runs == 0
    np.testing.assert_array_equal(robot.pose("tool_a").translation, np.zeros(3))


def test_ordinary_zero_margin_does_not_cache_away_strict_one_mm_gap(factory, monkeypatch):
    planner = planner_for(factory, monkeypatch)
    obstacle = Obstacle("one_mm", coal.Sphere(.01), pose(.021))
    q = planner.robot.q0
    assert planner.validate_segment(q, q, (obstacle,), {}) is None
    calls = scene_distance_calls(monkeypatch, (obstacle,))
    assert check(planner, (q,), (obstacle,)) == ("strict_tool_scene_clearance:tool_a:one_mm", 1)
    assert calls == [obstacle.shape]


def test_closed_two_mm_boundary_is_not_skipped_by_broadphase(factory, monkeypatch):
    planner = planner_for(factory, monkeypatch)
    obstacle = Obstacle("boundary", coal.Sphere(.01), pose(.022))
    calls = scene_distance_calls(monkeypatch, (obstacle,))
    status, samples = check(planner, (planner.robot.q0,), (obstacle,))
    gap = float(model.distance(planner.robot.geometry.geometryObjects[0].geometry,
                               pin.SE3.Identity(), obstacle.shape, obstacle.pose)[0])
    expected = "strict_tool_scene_clearance:tool_a:boundary" if gap < .002 else None
    assert (status, samples) == (expected, 1)
    assert len(calls) == 2  # One strict narrow-phase call, plus the explicit reference distance.


def test_current_robot_pose_is_selected_at_each_raw_fk_sample(factory, monkeypatch):
    planner = planner_for(factory, monkeypatch)
    obstacle = Obstacle("later_near", coal.Sphere(.01), pose(.031))
    robot = planner.robot
    path = (robot.q0, robot.configuration({"slide_a": .01, "slide_b": 0.}))
    assert planner.validate_segment(*path, (obstacle,), {}) is None
    calls = scene_distance_calls(monkeypatch, (obstacle,))
    assert check(planner, path, (obstacle,)) == ("strict_tool_scene_clearance:tool_a:later_near", 2)
    assert calls == [obstacle.shape]
    np.testing.assert_array_equal(robot.pose("tool_a").translation, np.zeros(3))


def test_obstacle_pose_is_not_cached_between_samples(factory, monkeypatch):
    planner = planner_for(factory, monkeypatch)
    obstacle = Obstacle("moving", coal.Sphere(.01), pose(2.))
    robot = planner.robot
    path = (robot.q0, robot.configuration({"slide_a": .02, "slide_b": 0.}))
    visits = []

    def move_obstacle(q):
        visits.append(robot.positions(q)["slide_a"])
        obstacle.pose = pose(.031)

    assert check(planner, path, (obstacle,), guard=move_obstacle) == (
        "strict_tool_scene_clearance:tool_a:moving", 2,
    )
    assert visits == [0.]


def test_rotated_offset_mesh_is_kept_even_with_distant_authored_origin(factory, monkeypatch):
    planner = planner_for(factory, monkeypatch)
    obstacle = Obstacle("offset", triangle_mesh(),
                        pose(0., -8., .011, rotation=pin.rpy.rpyToMatrix(0., 0., np.pi/2)))
    q = planner.robot.q0
    assert planner.validate_segment(q, q, (obstacle,), {}) is None
    assert check(planner, (q,), (obstacle,)) == ("strict_tool_scene_clearance:tool_a:offset", 1)


@pytest.mark.parametrize("rotation,translation", [
    (np.eye(3), (0., 0., -.011)),
    (pin.rpy.rpyToMatrix(0., np.pi/2, 0.), (-.011, 0., 0.)),
])
def test_halfspace_occupied_side_remains_strict(rotation, translation, factory, monkeypatch):
    planner = planner_for(factory, monkeypatch)
    obstacle = Obstacle("halfspace", coal.Halfspace(np.array([0., 0., 1.]), 0.),
                        pose(*translation, rotation=rotation))
    q = planner.robot.q0
    assert planner.validate_segment(q, q, (obstacle,), {}) is None
    assert check(planner, (q,), (obstacle,)) == ("strict_tool_scene_clearance:tool_a:halfspace", 1)


def test_allowed_frames_and_original_first_failure_order_are_preserved(factory, monkeypatch):
    planner = planner_for(factory, monkeypatch)
    obstacles = (Obstacle("far", coal.Sphere(.01), pose(2.)),
                 Obstacle("allowed", coal.Sphere(.01), pose(.021), allowed_frames=frozenset({"tool_a"})),
                 Obstacle("first", coal.Sphere(.01), pose(.021)),
                 Obstacle("second", coal.Sphere(.01), pose(.021)))
    calls = scene_distance_calls(monkeypatch, obstacles)
    assert check(planner, (planner.robot.q0,), obstacles) == ("strict_tool_scene_clearance:tool_a:first", 1)
    assert calls == [obstacles[2].shape]


def test_sample_budget_rejects_before_filter_or_narrowphase(factory, monkeypatch):
    planner = planner_for(factory, monkeypatch)
    robot = planner.robot
    planner.max_collision_samples = 2
    path = (robot.q0, robot.configuration({"slide_a": .02, "slide_b": 0.}))
    obstacle = Obstacle("near", coal.Sphere(.01), pose(.021))

    def forbidden(*_args):
        pytest.fail("A rejected sampling budget must not inspect geometry")

    monkeypatch.setattr(planner.obstacle_window, "select", forbidden)
    monkeypatch.setattr(model, "distance", forbidden)
    assert check(planner, path, (obstacle,)) == ("collision_sample_budget", 0)
    np.testing.assert_array_equal(robot.pose("tool_a").translation, np.zeros(3))
