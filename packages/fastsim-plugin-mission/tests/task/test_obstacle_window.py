"""Physical-base one-metre admission before numerical QP dispatch."""

from dataclasses import replace

import coal
import numpy as np
import pinocchio as pin
import pytest
from fastsim_wholebody_qp import Obstacle
from tests.task.test_revolute_door_motion import document, start_door, state
from tests.task.test_revolute_door_motion import native_backend as _native_backend_fixture

from fastsim_plugin_mission.task.motions import decode_motion
from fastsim_plugin_mission.task.motions.obstacle_window import BaseObstacleWindow

native_backend = _native_backend_fixture


def sphere(name, x, y=0.0, z=0.0, radius=0.1):
    return Obstacle(
        name, coal.Sphere(radius), pin.SE3(np.eye(3), np.array([x, y, z])), allowed_frames=frozenset({"right"})
    )


def test_closed_radius_large_shapes_and_current_base_motion():
    window = BaseObstacleWindow()
    near, edge, far, high = (
        sphere("near", 10.5),
        sphere("edge", 11.1),
        sphere("far", 11.101),
        sphere("high", 10, z=1.101),
    )
    old_root = sphere("usd_root", 0)
    large = sphere("large", 12.5, radius=2.0)
    obstacles = (near, edge, far, high, old_root, large)
    selected = window.select(obstacles, [10.0, 0.0, 0.0])
    assert [o.name for o in selected] == ["near", "edge", "large"]
    assert selected[0] is near  # Identity, mesh, twist and pair exemptions survive.
    assert [o.name for o in window.select(obstacles, [0.0, 0.0, 0.0])] == ["usd_root"]
    assert window.select((), [0.0, 0.0, 0.0]) == ()
    assert not window._bounds


def test_obstacle_motion_and_geometry_replacement_recompute_admission():
    window = BaseObstacleWindow()
    obstacle = sphere("moving", 4)
    assert not window.select((obstacle,), [0.0, 0.0, 0.0])
    obstacle.pose = pin.SE3(np.eye(3), np.array([0.5, 0.0, 0.0]))
    assert window.select((obstacle,), [0.0, 0.0, 0.0]) == (obstacle,)
    replacement = sphere("moving", 4, radius=3.5)
    assert window.select((replacement,), [0.0, 0.0, 0.0]) == (replacement,)
    assert len(window._bounds) == 1
    window.close()
    assert not window._bounds


def test_partial_triangle_mesh_overlap_admits_whole_mesh_without_identity_rules():
    mesh = coal.BVHModelOBBRSS()
    points, triangles = coal.StdVec_Vec3s(), coal.StdVec_Triangle()
    points.extend([np.array([-1.1, 0., 0.]), np.array([1., 0., 0.]), np.array([-1.1, .1, 0.])])
    triangles.append(coal.Triangle(0, 1, 2))
    mesh.beginModel(1, 3)
    mesh.addSubModel(points, triangles)
    mesh.endModel()
    obstacle = Obstacle("unrelated-mesh", mesh, pin.SE3(np.eye(3), np.array([2., 0., 0.])))
    window = BaseObstacleWindow()
    # Its origin and centroid are outside, but an edge lies within the ball.
    assert window.select((obstacle,), np.zeros(3)) == (obstacle,)
    assert obstacle.shape is mesh
    obstacle.pose.translation[0] = 5.
    assert not window.select((obstacle,), np.zeros(3))


@pytest.mark.parametrize("center", [None, [0, 0], [float("nan"), 0, 0]])
def test_missing_physical_center_is_not_replaced_by_root(center):
    with pytest.raises(ValueError, match="physical base"):
        BaseObstacleWindow().select((sphere("panel", 0.1),), center)


def test_panel_push_dispatches_only_base_window_obstacles(native_backend, monkeypatch):
    motion = decode_motion(document(), "$")
    motion = replace(motion, contact=replace(motion.contact, mode="push"))
    execution = start_door(native_backend, motion)
    # This fixture has no finger mesh; isolate dispatch from panel-contact sensing.
    monkeypatch.setattr(execution.push_contact, "observe", lambda *_: (np.zeros(3), np.zeros(3)))
    observed = replace(
        state(),
        world_filter_center=np.array([10.0, 0.0, 0.0]),
        obstacles=(sphere("near_base", 10.5), sphere("near_usd_root", 0)),
    )
    # Capture the standard numerical problem, without changing Motion policy.
    session = execution._prepared_solver
    original = session.step
    seen = []

    def step(problem):
        seen.append(tuple(o.name for o in problem.obstacles))
        return original(problem)

    session.step = step
    try:
        execution.step(observed)
        assert seen == [("near_base",)]
    finally:
        execution.close()


def test_halfspace_uses_surface_distance_not_authored_origin():
    floor = Obstacle("floor", coal.Halfspace(np.array([0.0, 0.0, 1.0]), 0.0), pin.SE3.Identity())
    far_floor = Obstacle("lower_floor", floor.shape, pin.SE3(np.eye(3), np.array([0.0, 0.0, -2.0])))
    assert BaseObstacleWindow().select((floor, far_floor), [10.0, 10.0, 0.0]) == (floor,)
