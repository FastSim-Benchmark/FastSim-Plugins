"""Entry candidates follow door geometry and the actual terminal hand volume."""

from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.motions.door_entry_routes import entry_routes, route_clear
from fastsim_plugin_mission.task.motions.push_region import DoorPushRegion

coal = pytest.importorskip("coal")
np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
distance = pytest.importorskip("fastsim_wholebody_qp.model").distance


def scene(width=1., thickness=.1, hand_size=(.1, .08, .12), *, direction=1., movement=None, frame="hand"):
    movement = pin.SE3.Identity() if movement is None else movement
    offset = np.array([direction * .025, .01, .04])
    hand = movement * pin.SE3(np.eye(3), np.array([direction * .35, .13, -.4]))
    placement = pin.SE3(np.eye(3), offset)
    geometry = SimpleNamespace(geometry=coal.Box(*hand_size), parentJoint=0, parentFrame=0, placement=placement)
    poses = {frame: hand}
    robot = SimpleNamespace(pose=poses.__getitem__, data=SimpleNamespace(oMi=[hand]),
                            model=SimpleNamespace(frames=[SimpleNamespace(name=frame)]))
    panel = Obstacle("panel", coal.Box(width, 1., thickness),
                     movement * pin.SE3(np.eye(3), np.array([direction * width / 2, 0., 0.])))
    return dict(robot=robot, hand_frame=frame, hand_geometry=(geometry,), panel=panel,
                region=DoorPushRegion(.002), normal=movement.rotation @ np.array([0., 0., 1.]),
                hinge=movement, axis=movement.rotation @ np.array([0., 1., 0.]),
                direction=direction, clearance=.02)


def gap_along_route(case, route):
    previous = case["robot"].pose(case["hand_frame"])
    gaps = []
    for target in route:
        for fraction in np.linspace(0., 1., 31):
            pose = pin.SE3(previous.rotation, previous.translation * (1 - fraction) + target.translation * fraction)
            for geometry in case["hand_geometry"]:
                gap = distance(geometry.geometry, pose * geometry.placement,
                               case["panel"].shape, case["panel"].pose)[0]
                gaps.append(gap)
        previous = target
    return min(gaps)


def test_candidates_are_bounded_distributed_and_direct_routes_come_first():
    routes = entry_routes(**scene())
    assert len(routes) == 10
    assert all(len(route) == 1 for route in routes[:5])
    assert all(len(route) == 4 for route in routes[5:])
    endpoints = np.array([route[-1].translation for route in routes[:5]])
    assert np.ptp(endpoints[:, 0]) >= .5
    assert np.ptp(endpoints[:, 1]) >= .5
    for direct, around in zip(routes[:5], routes[5:], strict=True):
        np.testing.assert_allclose(direct[-1].translation, around[-1].translation)


def test_around_routes_clear_the_panel_while_direct_route_crosses_it():
    case = scene()
    routes = entry_routes(**case)
    assert gap_along_route(case, routes[0]) < 0
    for route in routes[5:]:
        assert gap_along_route(case, route) >= case["clearance"] - 1e-8


@pytest.mark.parametrize("width,thickness,hand_size", [
    (.6, .025, (.045, .03, .035)),
    (1.6, .25, (.24, .12, .18)),
])
def test_route_offsets_follow_panel_and_hand_dimensions(width, thickness, hand_size):
    case = scene(width, thickness, hand_size)
    routes = entry_routes(**case)
    for route in routes:
        # The geometry is offset from the frame origin, including in Z.
        assert route[-1].translation[2] == pytest.approx(thickness / 2 + hand_size[2] / 2 - .04 + .02)
    for route in routes[len(routes) // 2:]:
        assert route[1].translation[0] == pytest.approx(width + hand_size[0] / 2 - .025 + .02)
        assert route[1].translation[2] == pytest.approx(-thickness / 2 - hand_size[2] / 2 - .04 - .02)
        assert gap_along_route(case, route) >= case["clearance"] - 1e-8


def test_routes_are_equivariant_under_arbitrary_rigid_motion_and_frame_names():
    movement = pin.SE3(pin.rpy.rpyToMatrix(.7, -.4, 1.3), np.array([3.2, -1.7, .8]))
    original = entry_routes(**scene(frame="left_tool"))
    transformed = entry_routes(**scene(movement=movement, frame="right_tool"))
    assert len(original) == len(transformed)
    for route, moved in zip(original, transformed, strict=True):
        assert len(route) == len(moved)
        for pose, moved_pose in zip(route, moved, strict=True):
            expected = movement * pose
            np.testing.assert_allclose(moved_pose.translation, expected.translation, atol=1e-9)
            np.testing.assert_allclose(moved_pose.rotation, expected.rotation, atol=1e-9)


def test_mirrored_door_and_opposite_direction_use_the_other_free_edge():
    positive = entry_routes(**scene())
    case = scene(direction=-1., frame="other_hand")
    negative = entry_routes(**case)
    assert len(negative) == len(positive)
    np.testing.assert_allclose(negative[0][-1].translation,
                               positive[0][-1].translation * np.array([-1., 1., 1.]))
    for route in negative[5:]:
        assert route[1].translation[0] < -1.
        assert gap_along_route(case, route) >= case["clearance"] - 1e-8
    first = sorted(tuple(np.round(route[-1].translation * [-1., 1., 1.], 8)) for route in positive[:5])
    second = sorted(tuple(np.round(route[-1].translation, 8)) for route in negative[:5])
    assert first == second


def test_rotated_hand_and_multiple_colliders_all_contribute_to_support():
    case = scene()
    hand = case["robot"].pose("hand")
    hand.rotation = pin.rpy.rpyToMatrix(.2, .5, -.3)
    extra = SimpleNamespace(geometry=coal.Box(.08, .04, .05), parentJoint=0, parentFrame=0,
                            placement=pin.SE3(np.eye(3), np.array([-.15, .03, .09])))
    case["hand_geometry"] += (extra,)
    routes = entry_routes(**case)
    for route in routes[5:]:
        assert gap_along_route(case, route) >= case["clearance"] - 1e-8
        for target in route:
            np.testing.assert_allclose(target.rotation, hand.rotation)


def test_triangle_panel_uses_actual_vertices_for_the_free_edge():
    case = scene()
    points, triangles = coal.StdVec_Vec3s(), coal.StdVec_Triangle()
    points.extend(np.array(p, dtype=float) for p in [(-.4, -.5, 0), (.7, -.5, 0), (-.4, .5, 0), (.7, .5, 0)])
    triangles.extend([coal.Triangle(0, 1, 2), coal.Triangle(1, 3, 2)])
    mesh = coal.BVHModelOBBRSS()
    mesh.beginModel(2, 4)
    mesh.addSubModel(points, triangles)
    mesh.endModel()
    case["panel"] = Obstacle("sheet", mesh, pin.SE3(np.eye(3), np.array([.4, 0., .02])))
    routes = entry_routes(**case)
    for route in routes[len(routes) // 2:]:
        assert route[1].translation[0] == pytest.approx(1.1 + .05 - .025 + .02)
        assert route[-1].translation[2] == pytest.approx(.02 + .06 - .04 + .02)


def test_duplicate_surface_queries_do_not_duplicate_routes():
    case = scene()
    closest = case["region"].closest
    fixed = np.array([.3, 0., .2])
    case["region"] = SimpleNamespace(closest=lambda panel, normal, seed, hinge, axis, direction:
                                     closest(panel, normal, fixed, hinge, axis, direction))
    routes = entry_routes(**case)
    assert len(routes) == 2
    assert len(routes[0]) == 1 and len(routes[1]) == 4


def test_route_generation_does_not_move_robot_or_mutate_input_vectors():
    case = scene()
    before = case["robot"].pose("hand").copy()
    normal, axis = case["normal"].copy(), case["axis"].copy()
    entry_routes(**case)
    np.testing.assert_array_equal(case["robot"].pose("hand").homogeneous, before.homogeneous)
    np.testing.assert_array_equal(case["robot"].data.oMi[0].homogeneous, before.homogeneous)
    np.testing.assert_array_equal(case["normal"], normal)
    np.testing.assert_array_equal(case["axis"], axis)


@pytest.mark.parametrize("change,message", [
    ({"clearance": 0}, "clearance"),
    ({"clearance": float("nan")}, "clearance"),
    ({"direction": 0}, "direction"),
    ({"axis": [0., 0., 0.]}, "axis"),
    ({"normal": [0., 1., 0.]}, "parallel"),
    ({"hand_geometry": ()}, "hand collision geometry"),
])
def test_invalid_route_inputs_fail_explicitly(change, message):
    case = scene()
    case.update(change)
    with pytest.raises(ValueError, match=message):
        entry_routes(**case)


def test_unsupported_panel_geometry_is_rejected():
    case = scene()
    case["panel"] = Obstacle("sphere", coal.Sphere(.5), pin.SE3.Identity())
    with pytest.raises(ValueError, match="triangle-mesh or box"):
        entry_routes(**case)


def check_route(case, route, obstacles=None, clearance=.005):
    return route_clear(case["robot"], case["hand_frame"], case["hand_geometry"], route,
                       (case["panel"],) if obstacles is None else obstacles, clearance)


def test_translation_certificate_accepts_routed_tool_and_rejects_direct_crossing():
    case = scene()
    routes = entry_routes(**case)
    assert not check_route(case, routes[0])
    assert all(check_route(case, route) for route in routes[5:])


def test_translation_certificate_checks_collision_between_safe_endpoints():
    case = scene()
    start = case["robot"].pose("hand")
    goal = pin.SE3(start.rotation, start.translation + np.array([1., 0., 0.]))
    obstacle = Obstacle("middle", coal.Box(.1, .1, .1),
                        pin.SE3(np.eye(3), start.translation + np.array([.525, .01, .04])))
    geometry = case["hand_geometry"][0]
    for pose in (start, goal):
        assert distance(geometry.geometry, pose * geometry.placement, obstacle.shape, obstacle.pose)[0] > .1
    assert not check_route(case, (goal,), (obstacle,))


def test_translation_certificate_checks_later_segments_from_their_actual_starts():
    case = scene()
    start = case["robot"].pose("hand")
    first = pin.SE3(start.rotation, start.translation + np.array([0., .5, 0.]))
    second = pin.SE3(start.rotation, first.translation + np.array([1., 0., 0.]))
    obstacle = Obstacle("second-leg", coal.Box(.1, .1, .1),
                        pin.SE3(np.eye(3), first.translation + np.array([.525, .01, .04])))
    assert check_route(case, (first,), (obstacle,))
    assert not check_route(case, (first, second), (obstacle,))


def test_translation_certificate_does_not_filter_a_large_obstacle_by_its_origin():
    case = scene()
    start = case["robot"].pose("hand")
    goal = pin.SE3(start.rotation, start.translation + np.array([.4, 0., 0.]))
    obstacle = Obstacle("far-origin", coal.Box(1000., .08, .08),
                        pin.SE3(np.eye(3), np.array([500.45, .14, -.36])))
    assert np.linalg.norm(obstacle.pose.translation - start.translation) > 500.
    assert not check_route(case, (goal,), (obstacle,))


def test_translation_certificate_exempts_only_the_named_frame_obstacle_pair():
    case = scene()
    start = case["robot"].pose("hand")
    obstacle = Obstacle("contact", coal.Box(.1, .1, .1),
                        start * case["hand_geometry"][0].placement, allowed_frames=frozenset({"hand"}))
    assert check_route(case, (start,), (obstacle,))
    case["robot"].model.frames.append(SimpleNamespace(name="other-collider"))
    case["hand_geometry"] += (SimpleNamespace(geometry=coal.Box(.1, .08, .12), parentJoint=0, parentFrame=1,
                                              placement=case["hand_geometry"][0].placement),)
    assert not check_route(case, (start,), (obstacle,))


def test_translation_certificate_rejects_rotating_routes():
    case = scene()
    start = case["robot"].pose("hand")
    target = pin.SE3(pin.rpy.rpyToMatrix(0., .1, 0.), start.translation)
    with pytest.raises(ValueError, match="fixed-orientation"):
        check_route(case, (target,))


def test_translation_certificate_is_rigid_motion_invariant_and_preserves_fk():
    movement = pin.SE3(pin.rpy.rpyToMatrix(-.8, .6, .2), np.array([1.3, -2.1, 3.4]))
    case = scene(movement=movement, frame="different-role")
    original = case["robot"].pose("different-role").copy()
    routes = entry_routes(**case)
    assert not check_route(case, routes[0])
    assert all(check_route(case, route) for route in routes[5:])
    np.testing.assert_array_equal(case["robot"].data.oMi[0].homogeneous, original.homogeneous)


def test_translation_certificate_checks_a_zero_length_route_at_its_measured_pose():
    case = scene()
    start = case["robot"].pose("hand")
    assert check_route(case, ())
    obstacle = Obstacle("initial-contact", coal.Box(.1, .1, .1),
                        start * case["hand_geometry"][0].placement)
    assert not check_route(case, (), (obstacle,))


@pytest.mark.parametrize("gap", [.006, float("nan")])
def test_translation_certificate_fails_closed_when_budget_or_distance_is_invalid(monkeypatch, gap):
    import fastsim_wholebody_qp.model

    case = scene()
    start = case["robot"].pose("hand")
    target = pin.SE3(start.rotation, start.translation + np.array([1., 0., 0.]))
    calls = []

    def measured(*args):
        calls.append(args)
        return gap, np.zeros(3), np.zeros(3)

    monkeypatch.setattr(fastsim_wholebody_qp.model, "distance", measured)
    assert not check_route(case, (target,))
    assert len(calls) == (256 if np.isfinite(gap) else 1)


def test_translation_certificate_cannot_certify_tangent_motion_at_exact_clearance(monkeypatch):
    import fastsim_wholebody_qp.model

    case = scene()
    start = case["robot"].pose("hand")
    target = pin.SE3(start.rotation, start.translation + np.array([1., 0., 0.]))
    monkeypatch.setattr(fastsim_wholebody_qp.model, "distance", lambda *args: (.005, np.zeros(3), np.zeros(3)))
    assert not check_route(case, (target,))


def wrist_scene(movement=None):
    case = scene(hand_size=(.06, .06, .06), movement=movement)
    case["robot"].model.frames.append(SimpleNamespace(name="wrist"))
    wrist = SimpleNamespace(geometry=coal.Box(.1, .12, .1), parentJoint=0, parentFrame=1,
                            placement=pin.SE3(np.eye(3), np.array([.3, 0., -.2])))
    case["hand_geometry"] += (wrist,)
    return case


def test_contact_fingers_can_enter_without_forcing_the_wrist_inside():
    case = wrist_scene()
    finger, wrist = case["hand_geometry"]
    whole_tool = entry_routes(**case)
    candidates = entry_routes(**case, contact_geometry=(finger,))
    assert len(candidates) == 2 * len(whole_tool) == 20
    fingers_enter = candidates[:len(whole_tool)]
    for old, new in zip(whole_tool, fingers_enter, strict=True):
        assert old[-1].translation[2] == pytest.approx(.32)
        assert new[-1].translation[2] == pytest.approx(.06)
        # The wrist remains outside; the declared finger is wholly inside.
        assert (new[-1] * wrist.placement).translation[2] + .05 < -.05
        assert (new[-1] * finger.placement).translation[2] - .03 >= .05 + case["clearance"] - 1e-9
        if len(new) > 1:
            # Exterior clearance and the free-edge excursion still use the full tool.
            for before, after in zip(old[:2], new[:2], strict=True):
                np.testing.assert_allclose(before.translation, after.translation)
    inside = Obstacle("interior-obstacle", coal.Box(2., 2., .1),
                      pin.SE3(np.eye(3), np.array([.5, 0., .4])))
    obstacles = (case["panel"], inside)
    assert not any(check_route(case, path, obstacles) for path in whole_tool)
    assert all(check_route(case, path, obstacles) for path in fingers_enter[5:])
    for original, deeper in zip(whole_tool, candidates[len(whole_tool):], strict=True):
        for before, after in zip(original, deeper, strict=True):
            np.testing.assert_array_equal(before.homogeneous, after.homogeneous)


def test_wrist_collision_is_still_checked_with_finger_only_entry_goal():
    case = wrist_scene()
    finger, wrist = case["hand_geometry"]
    path = entry_routes(**case, contact_geometry=(finger,))[5]
    obstacle_pose = path[-1] * wrist.placement
    obstacle_pose.translation += np.array([0., 0., -.045])
    obstacle = Obstacle("wrist-obstacle", coal.Box(.01, .01, .01), obstacle_pose)
    obstacles = (case["panel"], obstacle)
    assert not check_route(case, path, obstacles)
    # Only omitting the wrist incorrectly accepts the same scene and route.
    assert route_clear(case["robot"], "hand", (finger,), path, obstacles, .005)


def test_deeper_candidate_remains_available_when_the_shallow_wrist_position_is_blocked():
    case = wrist_scene()
    finger, wrist = case["hand_geometry"]
    routes = entry_routes(**case, contact_geometry=(finger,))
    shallow, deep = routes[5], routes[15]
    obstacle_pose = shallow[-1] * wrist.placement
    obstacle_pose.translation += np.array([0., 0., -.045])
    obstacle = Obstacle("shallow-wrist-obstacle", coal.Box(.01, .01, .01), obstacle_pose)
    obstacles = (case["panel"], obstacle)
    assert not check_route(case, shallow, obstacles)
    assert check_route(case, deep, obstacles)


def test_contact_subset_routes_preserve_rigid_transform_equivariance():
    movement = pin.SE3(pin.rpy.rpyToMatrix(.4, -.7, .2), np.array([-2., .5, 3.]))
    before, after = wrist_scene(), wrist_scene(movement)
    first = entry_routes(**before, contact_geometry=before["hand_geometry"][:1])
    second = entry_routes(**after, contact_geometry=after["hand_geometry"][:1])
    assert len(first) == len(second)
    for route, transformed in zip(first, second, strict=True):
        for pose, moved in zip(route, transformed, strict=True):
            np.testing.assert_allclose(moved.homogeneous, (movement * pose).homogeneous, atol=1e-9)


@pytest.mark.parametrize("foreign", [False, True])
def test_contact_geometry_requires_a_nonempty_actual_subset(foreign):
    case = wrist_scene()
    contact = (scene()["hand_geometry"][0],) if foreign else ()
    with pytest.raises(ValueError, match="nonempty subset"):
        entry_routes(**case, contact_geometry=contact)


def test_explicit_full_contact_subset_preserves_default_routes():
    case = wrist_scene()
    default = entry_routes(**case)
    explicit = entry_routes(**case, contact_geometry=case["hand_geometry"])
    assert len(default) == len(explicit)
    for route, other in zip(default, explicit, strict=True):
        for pose, same in zip(route, other, strict=True):
            np.testing.assert_array_equal(pose.homogeneous, same.homogeneous)
