"""Robot-wide broad phase preserves partial, rotated and moving geometry."""

from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.motions.robot_obstacle_window import RobotObstacleWindow

coal = pytest.importorskip("coal")
np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle


def pose(x=0., y=0., z=0., rotation=None):
    return pin.SE3(np.eye(3) if rotation is None else rotation, np.array([x, y, z]))


def robot(*bodies):
    geometry = tuple(SimpleNamespace(geometry=shape, parentJoint=index, placement=pin.SE3.Identity())
                     for index, (shape, _) in enumerate(bodies))
    return SimpleNamespace(geometry=SimpleNamespace(geometryObjects=geometry),
                           data=SimpleNamespace(oMi=[transform for _, transform in bodies]))


def sphere(name, x=0., y=0., z=0., radius=.05):
    return Obstacle(name, coal.Sphere(radius), pose(x, y, z),
                    allowed_frames=frozenset(("a_contact_frame",)), linear_velocity=np.array([.1, 0., 0.]))


def triangle_mesh():
    mesh = coal.BVHModelOBBRSS()
    vertices, triangles = coal.StdVec_Vec3s(), coal.StdVec_Triangle()
    vertices.extend(np.array(point) for point in [(8., 0., 0.), (10., 0., 0.), (8., .1, 0.)])
    triangles.append(coal.Triangle(0, 1, 2))
    mesh.beginModel(1, 3)
    mesh.addSubModel(vertices, triangles)
    mesh.endModel()
    return mesh


def test_extended_hand_admits_obstacle_outside_base_neighborhood_and_keeps_identity():
    body = robot((coal.Box(.2, .2, .2), pose()), (coal.Sphere(.04), pose(x=2.)))
    window = RobotObstacleWindow()
    near_base, near_hand, far = sphere("base", .15), sphere("hand", 2.15), sphere("far", 3.)
    inputs = (far, near_hand, near_base)
    selected = window.select(body, inputs, .1)
    assert selected == (near_hand, near_base)
    assert selected[0] is near_hand and selected[0].shape is near_hand.shape
    assert selected[0].allowed_frames == frozenset(("a_contact_frame",))
    np.testing.assert_array_equal(selected[0].linear_velocity, [.1, 0., 0.])


def test_closed_expanded_aabb_boundary_and_zero_margin():
    body = robot((coal.Box(.2, .2, .2), pose()))
    touch, outside = sphere("touch", .35), sphere("outside", .35001)
    assert RobotObstacleWindow().select(body, (touch, outside), .2) == (touch,)
    touch.pose = pose(x=.15)
    assert RobotObstacleWindow().select(body, (touch,), 0.) == (touch,)


def test_rotated_offset_mesh_partial_overlap_admits_entire_obstacle():
    body = robot((coal.Sphere(.1), pose()))
    shape = triangle_mesh()
    obstacle = Obstacle("offset_triangle", shape,
                        pose(y=-8., rotation=pin.rpy.rpyToMatrix(0., 0., np.pi/2)))
    window = RobotObstacleWindow()
    # Its authored origin is eight metres away and its centroid lies outside
    # the robot box, but one complete triangle edge reaches the robot.
    assert np.linalg.norm(obstacle.pose.translation) == 8.
    assert window.select(body, (obstacle,), .01) == (obstacle,)
    assert obstacle.shape is shape
    obstacle.pose = pose(y=-11., rotation=pin.rpy.rpyToMatrix(0., 0., np.pi/2))
    assert not window.select(body, (obstacle,), .01)


def test_robot_collision_placement_and_rotation_expand_its_whole_extent():
    body = robot((coal.Box(2., .02, .02), pose(x=2.)))
    body.geometry.geometryObjects[0].placement = pose(x=1., rotation=pin.rpy.rpyToMatrix(0., 0., np.pi/2))
    obstacle = sphere("at_long_body_end", 3., .99, radius=.02)
    assert RobotObstacleWindow().select(body, (obstacle,), 0.) == (obstacle,)


def test_cached_local_bounds_recheck_robot_and_obstacle_motion():
    body = robot((coal.Sphere(.05), pose(x=2.)))
    obstacle = sphere("moving", 2.15)
    window = RobotObstacleWindow()
    assert window.select(body, (obstacle,), .1) == (obstacle,)
    body.data.oMi[0] = pose(x=4.)
    assert not window.select(body, (obstacle,), .1)
    obstacle.pose = pose(x=4.15)
    assert window.select(body, (obstacle,), .1) == (obstacle,)
    assert not window.select(body, (replace(obstacle, shape=coal.Sphere(.001), pose=pose(x=4.2)),), .1)


def test_halfspace_uses_rotated_occupied_side_and_complete_robot_support():
    body = robot((coal.Box(.2, .2, .2), pose()))
    shape = coal.Halfspace(np.array([0., 0., 1.]), 0.)
    floor = Obstacle("touch_floor", shape, pose(z=-.2))
    lower_floor = Obstacle("lower_floor", shape, pose(z=-.201))
    occupied = Obstacle("inside_halfspace", shape, pose(z=10.))
    rotated = Obstacle("rotated_wall", shape, pose(x=-.2, rotation=pin.rpy.rpyToMatrix(0., np.pi/2, 0.)))
    assert RobotObstacleWindow().select(body, (floor, lower_floor, occupied, rotated), .1) == (
        floor, occupied, rotated,
    )


def test_local_bounds_are_cached_without_caching_or_mutating_poses():
    calls = []
    shape = SimpleNamespace(aabb_local=SimpleNamespace(min_=np.full(3, -.05), max_=np.full(3, .05)),
                            computeLocalAABB=lambda: calls.append(1))
    body = robot((shape, pose(x=2.)))
    obstacle = sphere("near", 2.1)
    window = RobotObstacleWindow()
    before = body.data.oMi[0].homogeneous.copy()
    assert window.select(body, (obstacle,), .05)
    np.testing.assert_array_equal(body.data.oMi[0].homogeneous, before)
    body.data.oMi[0] = pose(x=3.)
    assert not window.select(body, (obstacle,), .05)
    assert calls == [1]
    window.close()
    window.select(body, (obstacle,), .05)
    assert calls == [1, 1]


def test_empty_obstacles_return_empty_without_needing_geometry():
    assert RobotObstacleWindow().select(robot(), (), .1) == ()
    with pytest.raises(ValueError, match="robot collision geometry"):
        RobotObstacleWindow().select(robot(), (sphere("any"),), .1)


@pytest.mark.parametrize("margin", [-.1, float("nan"), float("inf"), True, "0.1", None])
def test_invalid_margin_is_rejected_even_for_empty_scene(margin):
    with pytest.raises(ValueError, match="margin"):
        RobotObstacleWindow().select(robot(), (), margin)


@pytest.mark.parametrize("bad_bounds", [(float("nan"), 1.), (-1., float("inf")), (2., 1.)])
def test_nonfinite_or_inverted_shape_bounds_fail_explicitly(bad_bounds):
    lower, upper = bad_bounds
    bad_shape = SimpleNamespace(aabb_local=SimpleNamespace(min_=np.full(3, lower), max_=np.full(3, upper)),
                                computeLocalAABB=lambda: None)
    body = robot((coal.Sphere(.1), pose()))
    with pytest.raises(ValueError, match="finite ordered shape bounds"):
        RobotObstacleWindow().select(body, (Obstacle("invalid", bad_shape, pose()),), .1)


@pytest.mark.parametrize("invalid_part", ["robot", "obstacle"])
def test_nonfinite_live_pose_is_never_silently_dropped(invalid_part):
    body = robot((coal.Sphere(.1), pose()))
    obstacle = sphere("near")
    if invalid_part == "robot":
        body.data.oMi[0].translation[0] = float("nan")
    else:
        obstacle.pose.translation[0] = float("nan")
    with pytest.raises(ValueError, match="finite rigid"):
        RobotObstacleWindow().select(body, (obstacle,), .1)


def test_nonfinite_halfspace_offset_is_rejected():
    body = robot((coal.Sphere(.1), pose()))
    obstacle = Obstacle("invalid_halfspace", coal.Halfspace(np.array([0., 0., 1.]), float("nan")), pose())
    with pytest.raises(ValueError, match="halfspace normal and offset"):
        RobotObstacleWindow().select(body, (obstacle,), .1)


def test_finite_inputs_that_overflow_expansion_fail_explicitly():
    shape = SimpleNamespace(aabb_local=SimpleNamespace(min_=np.full(3, -1e308), max_=np.full(3, 1e308)),
                            computeLocalAABB=lambda: None)
    body = robot((shape, pose(rotation=pin.rpy.rpyToMatrix(0., 0., np.pi/4))))
    with pytest.raises(ValueError, match="expansion must have finite bounds"):
        RobotObstacleWindow().select(body, (sphere("any"),), 1e308)
