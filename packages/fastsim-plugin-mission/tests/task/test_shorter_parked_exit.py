"""Bounded shorter proposals retain the complete original parking proof."""

import math
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.motions import door_exit_routes as exits

coal = pytest.importorskip("coal")
np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
distance = pytest.importorskip("fastsim_wholebody_qp.model").distance


def case(movement=None, *, obstacle_radius=.049):
    movement = pin.SE3.Identity() if movement is None else movement
    hand = movement.copy()
    geometry = SimpleNamespace(geometry=coal.Sphere(.01), parentJoint=0, placement=pin.SE3.Identity())
    robot = SimpleNamespace(pose=lambda _frame: hand.copy(), data=SimpleNamespace(oMi=[hand]))
    return dict(robot=robot, hand_frame="tool", hand_geometry=(geometry,),
                endpoint=movement*pin.SE3(np.eye(3), np.array([.1, 0., 0.])),
                moving_geometry=(Obstacle("handle", coal.Sphere(obstacle_radius), movement.copy()),),
                hinge=movement.copy(), axis=movement.rotation@np.array([0., 0., 1.]),
                angle=0., clearance=.004)


def assert_fk_unchanged(values, before, original):
    np.testing.assert_array_equal(values["robot"].data.oMi[0].homogeneous, before)
    np.testing.assert_array_equal(values["robot"].pose("tool").homogeneous, before)
    np.testing.assert_array_equal(values["endpoint"].homogeneous, original)


def test_first_certified_shorter_pose_is_returned_without_changing_fk(monkeypatch):
    values = case()
    before, original = values["robot"].pose("tool").homogeneous.copy(), values["endpoint"].homogeneous.copy()
    checked = []
    actual = exits.parked_tool_clear

    def inspect(*args):
        checked.append(args[3])
        assert args[-1] == .004
        return actual(*args)

    monkeypatch.setattr(exits, "parked_tool_clear", inspect)
    route, count = exits._shorter_parked_exit(**values)
    assert count == len(checked) == 3
    assert route[0] is checked[-1]
    assert route[0].translation == pytest.approx([.075, 0., 0.])
    assert actual(values["robot"], "tool", values["hand_geometry"], route[0], values["moving_geometry"],
                  values["hinge"], values["axis"], values["angle"], .004)
    assert_fk_unchanged(values, before, original)


def test_unconfirmed_original_does_not_authorize_a_shorter_proposal(monkeypatch):
    values, checked = case(), []

    def inspect(*args):
        checked.append(args[3])
        return args[3] is not values["endpoint"]

    monkeypatch.setattr(exits, "parked_tool_clear", inspect)
    assert exits._shorter_parked_exit(**values) is None
    assert checked == [values["endpoint"]]


def test_all_shorter_rejections_stop_at_eight_checks_and_keep_original(monkeypatch):
    values, checked = case(), []
    original = values["endpoint"].homogeneous.copy()

    def inspect(*args):
        checked.append(args[3])
        return args[3] is values["endpoint"]

    monkeypatch.setattr(exits, "parked_tool_clear", inspect)
    assert exits._shorter_parked_exit(**values) is None
    assert len(checked) == 8
    assert all(.004 < np.linalg.norm(pose.translation) < .1 for pose in checked[1:])
    np.testing.assert_array_equal(values["endpoint"].homogeneous, original)


@pytest.mark.parametrize("original_length,expected", [(.005, .004375), (.004000004, None)])
def test_too_short_trials_are_skipped_without_lowering_positive_minimum(monkeypatch, original_length, expected):
    values, checked = case(), []
    values["endpoint"].translation[0] = original_length

    def inspect(*args):
        checked.append(args[3])
        return True

    monkeypatch.setattr(exits, "parked_tool_clear", inspect)
    result = exits._shorter_parked_exit(**values)
    if expected is None:
        assert result is None and len(checked) == 1
    else:
        route, count = result
        assert route[0].translation[0] == pytest.approx(expected)
        assert count == len(checked) == 2
        assert np.linalg.norm(route[0].translation) >= values["clearance"]+4e-9


def test_shorter_candidate_below_four_mm_gap_is_not_accepted():
    values = case(obstacle_radius=.036001)
    half = values["endpoint"].copy()
    half.translation *= .5
    gap = distance(values["hand_geometry"][0].geometry, half,
                   values["moving_geometry"][0].shape, values["moving_geometry"][0].pose)[0]
    assert gap == pytest.approx(.003999)
    route, count = exits._shorter_parked_exit(**values)
    assert count == 3 and route[0].translation[0] == pytest.approx(.075)


def test_every_supplied_moving_descendant_remains_in_the_shorter_proof():
    values = case()
    descendant = Obstacle("fixed-door-descendant", coal.Sphere(.008),
                          pin.SE3(np.eye(3), np.array([.075, 0., 0.])))
    values["moving_geometry"] += (descendant,)
    route, count = exits._shorter_parked_exit(**values)
    assert count == 7 and route[0].translation[0] == pytest.approx(.0984375)
    assert distance(values["hand_geometry"][0].geometry, route[0], descendant.shape, descendant.pose)[0] >= .004


def test_nonmonotone_future_arc_rejects_half_even_when_arc_endpoints_are_clear():
    values = case()
    values["hand_geometry"][0].geometry = coal.Sphere(.03)
    values["endpoint"].translation = np.array([0., 0., -2.])
    part = Obstacle("sweeping-door-part", coal.Sphere(.03), pin.SE3(np.eye(3), np.array([1., 0., 0.])))
    values.update(moving_geometry=(part,), axis=np.array([0., 1., 0.]), angle=math.pi)
    half = values["endpoint"].copy()
    half.translation *= .5
    for angle in (0., math.pi):
        moved = pin.SE3(pin.exp3(values["axis"]*angle), np.zeros(3))*part.pose
        assert distance(values["hand_geometry"][0].geometry, half, part.shape, moved)[0] > .004
    quarter = values["endpoint"].copy()
    quarter.translation *= .25
    assert exits.parked_tool_clear(values["robot"], "tool", values["hand_geometry"], quarter, (part,),
                                  values["hinge"], values["axis"], math.pi, .004)
    route, count = exits._shorter_parked_exit(**values)
    # Return the first tested pass; an unsafe half does not prove all shorter
    # poses unsafe, nor does the returned 1.5 m endpoint claim a global minimum.
    assert count == 3 and route[0].translation == pytest.approx([0., 0., -1.5])


def test_shorter_proof_is_root_equivariant_and_retains_fixed_orientation():
    original = case()
    movement = pin.SE3(pin.rpy.rpyToMatrix(.5, -.7, 1.1), np.array([17., -12., .4]))
    transformed = case(movement)
    before = transformed["robot"].pose("tool").homogeneous.copy()
    endpoint = transformed["endpoint"].homogeneous.copy()
    route, count = exits._shorter_parked_exit(**original)
    moved, moved_count = exits._shorter_parked_exit(**transformed)
    assert count == moved_count
    np.testing.assert_allclose(moved[0].homogeneous, (movement*route[0]).homogeneous, atol=1e-12, rtol=0.)
    np.testing.assert_array_equal(moved[0].rotation, transformed["endpoint"].rotation)
    assert_fk_unchanged(transformed, before, endpoint)


@pytest.mark.parametrize("change,message", [
    ({"angle": float("nan")}, "finite"),
    ({"clearance": 0.}, "clearance"),
    ({"axis": [0., 0., 0.]}, "axis"),
    ({"hand_geometry": ()}, "collision geometry"),
    ({"moving_geometry": ()}, "collision geometry"),
])
def test_invalid_parking_inputs_retain_explicit_rejection(change, message):
    values = case()
    values.update(change)
    with pytest.raises(ValueError, match=message):
        exits._shorter_parked_exit(**values)


@pytest.mark.parametrize("change,message", [("zero", "positive"), ("nonfinite", "finite"),
                                            ("rotated", "fixed-orientation")])
def test_invalid_exit_pose_is_not_silently_replaced(change, message):
    values = case()
    if change == "zero":
        values["endpoint"].translation[:] = 0.
    elif change == "nonfinite":
        values["endpoint"].translation[0] = float("nan")
    else:
        values["endpoint"].rotation = pin.rpy.rpyToMatrix(0., .1, 0.)
    with pytest.raises(ValueError, match=message):
        exits._shorter_parked_exit(**values)
