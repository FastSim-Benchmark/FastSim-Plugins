"""Exit candidates cover the complete hand and the future rigid door arc."""

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.motions.door_entry_routes import route_clear
from fastsim_plugin_mission.task.motions.door_exit_routes import exit_routes, parked_tool_clear

coal = pytest.importorskip("coal")
np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
distance = pytest.importorskip("fastsim_wholebody_qp.model").distance


def scene(movement=None, *, angle=0., wrist=False):
    movement = pin.SE3.Identity() if movement is None else movement
    hand = movement * pin.SE3(np.eye(3), np.array([.7, 0., -.22]))
    finger = SimpleNamespace(geometry=coal.Box(.04, .04, .06), parentJoint=0, parentFrame=0,
                             placement=pin.SE3(np.eye(3), np.array([.01, 0., .01])))
    geometries = (finger,)
    if wrist:
        geometries += (SimpleNamespace(geometry=coal.Box(.12, .06, .08), parentJoint=0, parentFrame=1,
                                       placement=pin.SE3(np.eye(3), np.array([-.1, .04, -.1]))),)
    robot = SimpleNamespace(pose=lambda frame: hand.copy(), data=SimpleNamespace(oMi=[hand]),
                            model=SimpleNamespace(frames=[SimpleNamespace(name="finger"),
                                                          SimpleNamespace(name="wrist")]))
    handle = Obstacle("handle", coal.Box(.03, .18, .03),
                      movement * pin.SE3(np.eye(3), np.array([.7, 0., -.13])))
    panel = Obstacle("panel", coal.Box(1., .8, .06),
                     movement * pin.SE3(np.eye(3), np.array([.5, 0., 0.])))
    return dict(robot=robot, hand_frame="tool", hand_geometry=geometries, handle=handle, panel=panel,
                hinge=movement, axis=movement.rotation @ np.array([0., 1., 0.]), angle=angle, clearance=.005)


def parked(case, endpoint, moving=None):
    return parked_tool_clear(case["robot"], "tool", case["hand_geometry"], endpoint,
                             (case["panel"], case["handle"]) if moving is None else moving,
                             case["hinge"], case["axis"], case["angle"], case["clearance"])


def test_candidates_are_bounded_shortest_first_and_offer_multiple_directions():
    case = scene(angle=-1.2)
    routes = exit_routes(**case)
    assert 2 <= len(routes) <= 12
    origin = case["robot"].pose("tool")
    vectors = [route[0].translation-origin.translation for route in routes]
    lengths = [float(np.linalg.norm(vector)) for vector in vectors]
    assert lengths == sorted(lengths)
    assert all(len(route) == 1 and parked(case, route[0]) for route in routes)
    assert any(vector[2] < -.005 for vector in vectors)
    assert any(abs(vector[0]) > .005 for vector in vectors)
    units = [vector / np.linalg.norm(vector) for vector in vectors]
    assert all(float(first @ second) < .985 + 1e-12 for i, first in enumerate(units)
               for second in units[i+1:])


def test_complete_hand_and_offset_wrist_define_exit_length():
    case = scene(wrist=True)
    routes = exit_routes(**case)
    start = case["robot"].pose("tool")
    side = next(route[0] for route in routes if route[0].translation[0] > start.translation[0])
    for geometry in case["hand_geometry"]:
        gap = distance(geometry.geometry, side * geometry.placement,
                       case["handle"].shape, case["handle"].pose)[0]
        assert gap >= case["clearance"]-1e-9
    simpler = scene()
    short = next(route[0] for route in exit_routes(**simpler) if route[0].translation[0] > start.translation[0])
    assert side.translation[0] > short.translation[0] + .1


def test_another_direction_remains_when_an_exit_corridor_is_blocked():
    case = scene()
    routes = exit_routes(**case)
    start = case["robot"].pose("tool")
    forward = next(route for route in routes if route[0].translation[2] < start.translation[2])
    obstruction = Obstacle("behind-wrist", coal.Box(.002, .002, .002),
                           pin.SE3(np.eye(3), forward[0].translation + np.array([.01, 0., -.023])))
    obstacles = (case["panel"], case["handle"], obstruction)
    assert not route_clear(case["robot"], "tool", case["hand_geometry"], forward, obstacles, .005)
    assert any(route_clear(case["robot"], "tool", case["hand_geometry"], route, obstacles, .005)
               for route in routes)


def test_future_intermediate_arc_is_checked_even_when_both_endpoints_are_clear():
    hand = pin.SE3(np.eye(3), np.array([0., 0., -1.]))
    finger = SimpleNamespace(geometry=coal.Sphere(.03), parentJoint=0, parentFrame=0,
                             placement=pin.SE3.Identity())
    robot = SimpleNamespace(pose=lambda frame: hand.copy(), data=SimpleNamespace(oMi=[hand]))
    door = Obstacle("moving-part", coal.Sphere(.03), pin.SE3(np.eye(3), np.array([1., 0., 0.])),
                    allowed_frames=frozenset({"finger"}))
    for theta in (0., math.pi):
        moved = pin.SE3(pin.exp3(np.array([0., theta, 0.])), np.zeros(3)) * door.pose
        assert distance(finger.geometry, hand, door.shape, moved)[0] > 1.
    assert not parked_tool_clear(robot, "tool", (finger,), hand, (door,), pin.SE3.Identity(),
                                 np.array([0., 1., 0.]), math.pi, .005)
    # The opposite signed hinge arc does not cross this parked tool.
    assert parked_tool_clear(robot, "tool", (finger,), hand, (door,), pin.SE3.Identity(),
                              np.array([0., 1., 0.]), -math.pi, .005)


def test_fixed_descendant_inside_the_future_arc_is_not_omitted():
    case = scene(angle=-math.pi/2)
    endpoint = case["robot"].pose("tool")
    shelf_pose = pin.SE3(pin.exp3(case["axis"] * math.pi/4), np.zeros(3)) * endpoint
    shelf = Obstacle("shelf", coal.Box(.04, .04, .04), shelf_pose)
    assert parked(case, endpoint)
    assert not parked(case, endpoint, (case["panel"], case["handle"], shelf))


def test_routes_follow_actual_local_axes_under_arbitrary_world_transform():
    movement = pin.SE3(pin.rpy.rpyToMatrix(.5, -.7, 1.1), np.array([3., -2., .4]))
    original, moved = scene(angle=-1.2), scene(movement, angle=-1.2)
    routes, transformed = exit_routes(**original), exit_routes(**moved)
    assert len(routes) == len(transformed)
    for route in routes:
        expected = movement * route[0]
        assert any(np.linalg.norm(target[0].translation - expected.translation) < 1e-8
                   and np.linalg.norm(target[0].rotation - expected.rotation) < 1e-8 for target in transformed)
    np.testing.assert_array_equal(original["robot"].pose("tool").homogeneous,
                                  original["robot"].data.oMi[0].homogeneous)


@pytest.mark.parametrize("change,message", [
    ({"angle": float("nan")}, "finite"),
    ({"clearance": 0.}, "clearance"),
    ({"axis": [0., 0., 0.]}, "axis"),
    ({"hand_geometry": ()}, "collision geometry"),
    ({"moving_geometry": ()}, "collision geometry"),
])
def test_invalid_proposals_fail_explicitly(change, message):
    case = scene()
    case.update(change)
    with pytest.raises(ValueError, match=message):
        exit_routes(**case)


def test_unbounded_shapes_and_rotating_endpoints_are_rejected():
    case = scene()
    case["handle"] = replace(case["handle"], shape=coal.Halfspace(np.array([0., 0., 1.]), 0.))
    with pytest.raises(ValueError, match="finite local bounds"):
        exit_routes(**case)
    case = scene()
    endpoint = case["robot"].pose("tool")
    endpoint.rotation = pin.rpy.rpyToMatrix(0., .1, 0.)
    with pytest.raises(ValueError, match="fixed-orientation"):
        parked(case, endpoint)


@pytest.mark.parametrize("gap,expected_calls", [(float("nan"), 1), (.006, 256)])
def test_uncertified_distance_or_sampling_budget_fails_closed(monkeypatch, gap, expected_calls):
    import fastsim_wholebody_qp.model

    case = scene(angle=2.)
    endpoint = case["robot"].pose("tool")
    calls = []

    def measured(*args):
        calls.append(args)
        return gap, np.zeros(3), np.zeros(3)

    monkeypatch.setattr(fastsim_wholebody_qp.model, "distance", measured)
    assert not parked(case, endpoint)
    assert len(calls) == expected_calls


def test_support_hint_certifies_measured_parking_without_displacing_geometry(monkeypatch):
    import fastsim_wholebody_qp.model

    case = scene(angle=-1.2)
    endpoint = case["robot"].pose("tool")
    endpoint.translation[2] = -2.
    case["robot"].data.oMi[0] = endpoint
    case["robot"].pose = lambda frame: endpoint.copy()
    before = endpoint.homogeneous.copy()
    calls = []
    monkeypatch.setattr(fastsim_wholebody_qp.model, "distance", lambda *args: calls.append(args))
    assert parked_tool_clear(case["robot"], "tool", case["hand_geometry"], endpoint,
                             (case["panel"], case["handle"]), case["hinge"], case["axis"], case["angle"],
                             case["clearance"], support_direction=np.array([0., 0., -1.]))
    assert not calls
    np.testing.assert_array_equal(case["robot"].pose("tool").homogeneous, before)
