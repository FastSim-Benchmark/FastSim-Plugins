"""Only unchanged door mathematics is shared within one parking check."""

from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.motions import door_exit_routes as exits

coal = pytest.importorskip("coal")
np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
model = pytest.importorskip("fastsim_wholebody_qp.model")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle


def pose(x=0., y=0.):
    return pin.SE3(np.eye(3), np.array([x, y, 0.]))


def case(*, hand_x=2., hands=3, support=True):
    hand = pose(hand_x)
    geometries = tuple(SimpleNamespace(geometry=coal.Sphere(.01), parentJoint=0,
                                       placement=pose(0., .03*index)) for index in range(hands))
    robot = SimpleNamespace(pose=lambda _frame: hand.copy(), data=SimpleNamespace(oMi=[hand]))
    values = dict(robot=robot, hand_frame="tool", hand_geometry=geometries, endpoint=hand.copy(),
                  moving_geometry=(Obstacle("door", coal.Sphere(.05), pose()),
                                   Obstacle("handle", coal.Sphere(.07), pose(.3))),
                  hinge=pose(), axis=np.array([0., 0., 1.]), angle=0., clearance=.005)
    if support:
        values["support_direction"] = np.array([1., 0., 0.])
    return values


def counted(monkeypatch):
    calls = {name: [] for name in ("corners", "support", "radius", "distance")}
    for name, owner, attribute in (("corners", exits, "_bounds_corners"),
                                   ("support", exits, "_future_support"),
                                   ("radius", exits, "_future_radius"),
                                   ("distance", model, "distance")):
        original = getattr(owner, attribute)

        def inspect(*args, _name=name, _original=original):
            calls[_name].append(args)
            return _original(*args)

        monkeypatch.setattr(owner, attribute, inspect)
    return calls


def test_support_success_shares_door_math_and_still_visits_every_hand(monkeypatch):
    values = case()
    before = values["robot"].pose("tool").homogeneous.copy()
    endpoint = values["endpoint"].homogeneous.copy()
    calls = counted(monkeypatch)
    assert exits.parked_tool_clear(**values)
    assert len(calls["corners"]) == 3+2
    assert len(calls["support"]) == 2
    assert calls["radius"] == calls["distance"] == []
    np.testing.assert_array_equal(values["robot"].data.oMi[0].homogeneous, before)
    np.testing.assert_array_equal(values["endpoint"].homogeneous, endpoint)
    # A later call has no retained mathematical or successful-proof cache.
    assert exits.parked_tool_clear(**values)
    assert len(calls["corners"]) == 2*(3+2) and len(calls["support"]) == 4


def test_no_support_still_checks_every_pair_and_shares_only_radius(monkeypatch):
    values = case(support=False)
    calls = counted(monkeypatch)
    assert exits.parked_tool_clear(**values)
    assert len(calls["corners"]) == 3+2 and len(calls["radius"]) == 2
    assert calls["support"] == [] and len(calls["distance"]) == 3*2
    assert [args[2] for args in calls["distance"]] == [item.shape for item in values["moving_geometry"]]*3


@pytest.mark.parametrize("variant", ["custom_pose", "subclass_pose", "custom_hinge", "subclass_hinge"])
def test_other_supported_pose_types_keep_original_per_pair_math(monkeypatch, variant):
    class OffsetPose(pin.SE3):
        def act(self, point):
            return pin.SE3.act(self, point)+np.array([.1, 0., 0.])

    values = case()
    if variant.endswith("hinge"):
        original = values["hinge"]
        values["hinge"] = (OffsetPose(original) if variant.startswith("subclass") else
                           SimpleNamespace(rotation=original.rotation.copy(), translation=original.translation.copy()))
    else:
        for obstacle in values["moving_geometry"]:
            original = obstacle.pose
            replacement = (OffsetPose(original) if variant.startswith("subclass") else
                           SimpleNamespace(rotation=original.rotation.copy(), translation=original.translation.copy()))
            object.__setattr__(obstacle, "pose", replacement)
    calls = counted(monkeypatch)
    # Original corners use rotation/translation directly, without pose.act.
    assert exits.parked_tool_clear(**values)
    assert len(calls["corners"]) == 3+3*2 and len(calls["support"]) == 3*2
    assert calls["radius"] == calls["distance"] == []


def test_replaced_native_pose_callable_cannot_reuse_previous_door_math(monkeypatch):
    values = case(hands=2)
    values["moving_geometry"] = (Obstacle("door", coal.Sphere(.05), pose(3.)),)
    calls = counted(monkeypatch)
    distance, act = model.distance, pin.SE3.act

    def replacement(active, point):
        return act(active, point)+np.array([.1, 0., 0.])

    def change(*args):
        result = distance(*args)
        if len(calls["distance"]) == 1:
            monkeypatch.setattr(pin.SE3, "act", replacement)
        return result

    monkeypatch.setattr(model, "distance", change)
    assert exits.parked_tool_clear(**values)
    assert len(calls["corners"]) == 2+2
    assert len(calls["support"]) == len(calls["radius"]) == len(calls["distance"]) == 2


def forbidden_shape(label, visits):
    def forbidden():
        visits.append(label)
        raise AssertionError("A later invalid shape must not be prefetched")

    return SimpleNamespace(computeLocalAABB=forbidden)


def test_first_collision_returns_before_later_hand_or_door_inputs(monkeypatch):
    values = case(hand_x=0.)
    visits = []
    values["hand_geometry"][1].geometry = forbidden_shape("later-hand", visits)
    values["moving_geometry"] = (values["moving_geometry"][0],
                                 SimpleNamespace(shape=forbidden_shape("later-door", visits), pose=pose()))
    calls = counted(monkeypatch)
    assert not exits.parked_tool_clear(**values)
    assert len(calls["corners"]) == 2 and len(calls["distance"]) == 1
    assert visits == []


def test_invalid_first_hand_retains_precedence_over_invalid_door(monkeypatch):
    values = case()
    visits = []
    values["hand_geometry"][0].geometry = SimpleNamespace(
        computeLocalAABB=lambda: visits.append("first-hand"),
        aabb_local=SimpleNamespace(min_=np.full(3, np.nan), max_=np.ones(3)),
    )
    values["moving_geometry"] = (SimpleNamespace(shape=forbidden_shape("first-door", visits), pose=pose()),)
    with pytest.raises(ValueError, match="finite local bounds"):
        exits.parked_tool_clear(**values)
    assert visits == ["first-hand"]


@pytest.mark.parametrize("mutation,expected", [("pose", False), ("shape", False),
                                               ("shape_in_place", False), ("shape_same_bounds", True),
                                               ("rotation", True), ("hinge", True)])
def test_live_door_math_changes_after_distance_callback_are_recomputed(monkeypatch, mutation, expected):
    values = case(hands=2)
    door = Obstacle("door", coal.Sphere(.05), pose(3.))
    values["moving_geometry"] = (door,)
    calls = counted(monkeypatch)
    original = model.distance

    def change(*args):
        result = original(*args)
        if len(calls["distance"]) == 1:
            if mutation == "pose":
                door.pose.translation[0] = 2.
            elif mutation == "shape":
                object.__setattr__(door, "shape", coal.Sphere(2.))
            elif mutation == "shape_in_place":
                door.shape.radius = 2.
            elif mutation == "shape_same_bounds":
                object.__setattr__(door, "shape", coal.Sphere(.05))
            elif mutation == "rotation":
                door.pose.rotation = pin.rpy.rpyToMatrix(0., 0., .1)
            else:
                values["hinge"].translation[0] = 1.
        return result

    monkeypatch.setattr(model, "distance", change)
    assert exits.parked_tool_clear(**values) is expected
    assert len(calls["corners"]) == 2+2
    assert len(calls["support"]) == len(calls["radius"]) == len(calls["distance"]) == 2


def test_new_invalid_door_bounds_do_not_reuse_prior_mathematics(monkeypatch):
    values = case(hands=2)
    door = Obstacle("door", coal.Sphere(.05), pose(3.))
    values["moving_geometry"] = (door,)
    calls = counted(monkeypatch)
    original = model.distance

    def change(*args):
        result = original(*args)
        object.__setattr__(door, "shape", SimpleNamespace(computeLocalAABB=lambda: None,
                           aabb_local=SimpleNamespace(min_=np.full(3, np.nan), max_=np.ones(3))))
        return result

    monkeypatch.setattr(model, "distance", change)
    with pytest.raises(ValueError, match="finite local bounds"):
        exits.parked_tool_clear(**values)
    assert len(calls["corners"]) == 3 and len(calls["support"]) == len(calls["distance"]) == 1


@pytest.mark.parametrize("gap,expected_calls", [(float("nan"), 1), (.006, 256)])
def test_original_signed_distance_rejection_and_per_pair_budget_remain(monkeypatch, gap, expected_calls):
    values = case(support=False)
    values["angle"] = 20.
    calls = []

    def limited(*args):
        calls.append(args)
        return gap, np.zeros(3), np.zeros(3)

    monkeypatch.setattr(model, "distance", limited)
    assert not exits.parked_tool_clear(**values)
    assert len(calls) == expected_calls


@pytest.mark.parametrize("change,message", [({"angle": float("nan")}, "finite"),
                                            ({"clearance": 0.}, "clearance"),
                                            ({"axis": [0., 0., 0.]}, "axis"),
                                            ({"hand_geometry": ()}, "collision geometry"),
                                            ({"moving_geometry": ()}, "collision geometry")])
def test_invalid_inputs_still_fail_before_geometry_inspection(change, message, monkeypatch):
    values = case()
    values.update(change)
    calls = counted(monkeypatch)
    with pytest.raises(ValueError, match=message):
        exits.parked_tool_clear(**values)
    assert all(not values for values in calls.values())
