"""Door regions preserve surface extent, side, cavities and moment direction."""

import pytest

from fastsim_plugin_mission.task.motions.push_region import DoorPushRegion

coal = pytest.importorskip("coal")
np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle


@pytest.mark.parametrize("x", [.1, .4])
def test_different_surface_points_are_equally_valid(x):
    region = DoorPushRegion(.002)
    obstacle = Obstacle("panel", coal.Box(1, 1, .1), pin.SE3.Identity())
    point = region.closest(obstacle, np.array([0., 0., 1.]), np.array([x, .2, .07]),
                           pin.SE3.Identity(), np.array([0., 1., 0.]), 1.)
    np.testing.assert_allclose(point, [x, .2, .05], atol=1e-8)
    np.testing.assert_allclose(region.normal, [0, 0, 1])


def test_hinge_dead_zone_and_wrong_moment_side_are_clipped():
    region = DoorPushRegion(.002)
    obstacle = Obstacle("panel", coal.Box(1, 1, .1), pin.SE3.Identity())
    point = region.closest(obstacle, np.array([0., 0., 1.]), np.array([-.3, 0., .07]),
                           pin.SE3.Identity(), np.array([0., 1., 0.]), 1.)
    assert point[0] == pytest.approx(.002)
    assert point[2] == pytest.approx(.05)


def test_region_follows_rigid_motion_without_rebuilding_geometry():
    region = DoorPushRegion(.002)
    obstacle = Obstacle("panel", coal.Box(1, 1, .1), pin.SE3.Identity())
    normal, axis, tip = np.array([0., 0., 1.]), np.array([0., 1., 0.]), np.array([.3, 0., .07])
    point = region.closest(obstacle, normal, tip, pin.SE3.Identity(), axis, 1.)
    surface = region.surface
    movement = pin.SE3(pin.rpy.rpyToMatrix(.2, -.3, .4), np.array([3., -2., 1.]))
    obstacle.pose = movement
    moved = region.closest(obstacle, movement.rotation @ normal, movement.act(tip), movement,
                           movement.rotation @ axis, 1.)
    np.testing.assert_allclose(moved, movement.act(point), atol=1e-8)
    assert region.surface is surface


def test_triangle_gap_is_not_filled_by_convex_bounds():
    points, indices = coal.StdVec_Vec3s(), coal.StdVec_Triangle()
    points.extend([np.array(v, dtype=float) for v in [(.1, -.4, 0), (.4, -.4, 0), (.1, -.2, 0),
                                                     (.1, .2, 0), (.4, .2, 0), (.1, .4, 0)]])
    indices.extend([coal.Triangle(0, 1, 2), coal.Triangle(3, 4, 5)])
    mesh = coal.BVHModelOBBRSS()
    mesh.beginModel(2, 6)
    mesh.addSubModel(points, indices)
    mesh.endModel()
    region = DoorPushRegion(.002)
    point = region.closest(Obstacle("panel", mesh, pin.SE3.Identity()), np.array([0., 0., 1.]),
                           np.array([.1, 0., .01]), pin.SE3.Identity(), np.array([0., 1., 0.]), 1.)
    assert abs(point[1]) == pytest.approx(.2)


def test_no_opening_moment_region_is_rejected():
    with pytest.raises(ValueError, match="no inward-facing surface"):
        DoorPushRegion(.002).closest(Obstacle("panel", coal.Box(1, 1, .1), pin.SE3.Identity()),
                                    np.array([0., 0., 1.]), np.array([.2, 0., .07]),
                                    pin.SE3.Identity(), np.array([0., 0., 1.]), 1.)


def test_hidden_back_face_of_layered_panel_is_not_a_contact_target():
    points, indices = coal.StdVec_Vec3s(), coal.StdVec_Triangle()
    for z in (0., .1):
        start = len(points)
        points.extend([np.array([.1, -.4, z]), np.array([.5, -.4, z]), np.array([.1, .4, z])])
        indices.append(coal.Triangle(start, start + 1, start + 2))
    mesh = coal.BVHModelOBBRSS()
    mesh.beginModel(2, 6)
    mesh.addSubModel(points, indices)
    mesh.endModel()
    point = DoorPushRegion(.002).closest(Obstacle("layered", mesh, pin.SE3.Identity()),
                                        np.array([0., 0., 1.]), np.array([.2, -.1, -.05]),
                                        pin.SE3.Identity(), np.array([0., 1., 0.]), 1.)
    # The geometrically closer z=0 sheet is occluded from the permitted inside.
    np.testing.assert_allclose(point, [.2, -.1, .1], atol=1e-8)


def test_occluded_nearest_projection_does_not_reject_other_visible_faces():
    points, indices = coal.StdVec_Vec3s(), coal.StdVec_Triangle()
    # Two separated pushable patches; an outward-facing cover hides only one.
    for x, z, reverse in ((.1, 0., False), (.4, 0., False), (.4, .1, True)):
        start = len(points)
        points.extend([np.array([x, -.1, z]), np.array([x + .1, -.1, z]), np.array([x, .1, z])])
        indices.append(coal.Triangle(start, start + (2 if reverse else 1), start + (1 if reverse else 2)))
    mesh = coal.BVHModelOBBRSS()
    mesh.beginModel(3, 9)
    mesh.addSubModel(points, indices)
    mesh.endModel()
    point = DoorPushRegion(.002).closest(Obstacle("covered", mesh, pin.SE3.Identity()),
                                        np.array([0., 0., 1.]), np.array([.42, -.05, .02]),
                                        pin.SE3.Identity(), np.array([0., 1., 0.]), 1.)
    assert .1 <= point[0] <= .2
    assert point[2] == pytest.approx(0.)

