"""Task pacing may select geometry without removing it from full admission."""

from types import SimpleNamespace

import pytest
from tests.task import test_basic_segment_scope as receipts
from tests.task import test_timed_joint_path as fixtures

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner

np, pin, coal = fixtures.np, fixtures.pin, fixtures.coal
setup = fixtures.setup
factory = receipts.factory
checked = receipts.checked


@pytest.fixture
def geometry(setup):
    robot, config, _limits = setup
    planner = BoundedFramePlanner(robot, None, config)
    start = fixtures.q_at(robot)
    end = fixtures.q_at(robot, yaw=.2)
    robot.update(start)
    poses = tuple(item.homogeneous.copy() for item in robot.data.oMi)
    names = {robot.model.frames[item.parentFrame].name: item.name
             for item in robot.geometry.geometryObjects}
    return robot, planner, start, end, poses, names


def restored(case):
    robot, planner, _start, _end, poses, _names = case
    for expected, actual in zip(poses, robot.data.oMi, strict=True):
        np.testing.assert_array_equal(actual.homogeneous, expected)
    assert planner.planning_runs == 0


def test_subset_is_task_math_while_public_deviation_still_includes_every_body(geometry):
    robot, planner, start, end, _, names = geometry
    original_names = tuple(item.name for item in robot.geometry.geometryObjects)
    robot.update(end)
    assert planner._geometry_subset_deviation(start, end, (names["carrier"],)) == 0.
    restored(geometry)
    assert planner.geometry_deviation(start, end) > .2
    all_names = tuple(reversed(original_names))
    assert planner._geometry_subset_deviation(start, end, all_names) == planner.geometry_deviation(start, end)
    assert tuple(item.name for item in robot.geometry.geometryObjects) == original_names
    restored(geometry)


@pytest.mark.parametrize("frame,radius", [("wrist", np.hypot(.55, .01)),
                                         ("finger", np.hypot(.01, 1.01))])
def test_rotating_corners_include_collision_placement_and_long_descendant_finger(geometry, frame, radius):
    robot, planner, start, end, _, names = geometry
    # The wrist frame origin does not translate. Its collision box and the
    # descendant finger nevertheless sweep around that joint.
    robot.update(start)
    origin = robot.pose("wrist").translation.copy()
    robot.update(end)
    np.testing.assert_array_equal(robot.pose("wrist").translation, origin)
    value = planner._geometry_subset_deviation(start, end, (names[frame],))
    assert value == pytest.approx(2*radius*np.sin(.1))
    restored(geometry)


def test_nonmember_collision_is_still_rejected_by_the_public_full_robot_validator(geometry):
    _robot, planner, start, end, _, names = geometry
    blocker = fixtures.native.Obstacle("wrist-stop", coal.Box(.003, .04, .04),
                                      pin.SE3(np.eye(3), np.array([.5, 0., 0.])))
    assert planner._geometry_subset_deviation(start, end, (names["carrier"],)) == 0.
    assert planner.validate_segment(start, end, (blocker,), {}) == "scene_collision"
    restored(geometry)


@pytest.mark.parametrize("names", [None, (), [], "carrier", ("",), (1,), ("missing",)])
def test_invalid_or_unknown_subset_rejects_and_restores_valid_start(geometry, names):
    robot, planner, start, end, _, _ = geometry
    robot.update(end)
    with pytest.raises(ValueError, match=r"geometry subset"):
        planner._geometry_subset_deviation(start, end, names)
    restored(geometry)


def test_duplicate_subset_and_duplicate_current_robot_names_are_not_ambiguous(geometry):
    robot, planner, start, end, _, names = geometry
    with pytest.raises(ValueError, match="unique collider names"):
        planner._geometry_subset_deviation(start, end, (names["carrier"], names["carrier"]))
    restored(geometry)
    item = robot.geometry.geometryObjects[1]
    item.name = robot.geometry.geometryObjects[0].name
    robot.geometry.geometryObjects[1] = item
    robot.update(end)
    with pytest.raises(ValueError, match="unique collider names"):
        planner._geometry_subset_deviation(start, end, (names["finger"],))
    restored(geometry)


def test_subset_resolves_current_membership_even_after_a_successful_math_call(geometry):
    robot, planner, start, end, _, names = geometry
    assert planner._geometry_subset_deviation(start, end, (names["finger"],)) > .2
    index = next(index for index, item in enumerate(robot.geometry.geometryObjects) if item.name == names["finger"])
    item = robot.geometry.geometryObjects[index]
    item.name = "renamed-finger"
    robot.geometry.geometryObjects[index] = item
    with pytest.raises(ValueError, match="unknown collider"):
        planner._geometry_subset_deviation(start, end, (names["finger"],))
    assert planner._geometry_subset_deviation(start, end, ("renamed-finger",)) > .2
    restored(geometry)


def test_invalid_second_configuration_and_geometry_exception_restore_start(geometry, monkeypatch):
    robot, planner, start, end, _, names = geometry
    robot.update(end)
    with pytest.raises(ValueError):
        planner._geometry_subset_deviation(start, np.full(robot.model.nq, np.nan), (names["finger"],))
    restored(geometry)
    shape = next(item.geometry for item in robot.geometry.geometryObjects if item.name == names["finger"])
    failure = RuntimeError("actual bounds failure")

    def reject(_shape):
        raise failure

    monkeypatch.setattr(type(shape), "computeLocalAABB", reject)
    with pytest.raises(RuntimeError) as caught:
        planner._geometry_subset_deviation(start, end, (names["finger"],))
    assert caught.value is failure
    restored(geometry)


def test_public_empty_geometry_still_returns_zero_and_private_subset_never_accepts_it(geometry):
    robot, _planner, start, end, _, _ = geometry
    # Keep native FK and its geometry model intact; only this isolated math
    # object's geometry inventory is empty, as allowed by the public metric.
    view = SimpleNamespace(validate_configuration=robot.validate_configuration, update=robot.update,
                           data=robot.data, geometry=SimpleNamespace(geometryObjects=()))
    planner = object.__new__(BoundedFramePlanner)
    planner.robot, planner._geometry_corners = view, {}
    assert planner.geometry_deviation(start, end) == 0.
    with pytest.raises(ValueError, match="unknown collider"):
        planner._geometry_subset_deviation(start, end, ("absent",))
    restored(geometry)


@pytest.mark.parametrize("method", ["geometry_deviation", "_geometry_subset_deviation", "_geometry_deviation"])
def test_replacing_any_shared_math_method_disables_basic_pass_reuse(checked, monkeypatch, method):
    planner, scope, _state, start, end = checked
    assert scope.check(start, end, (), {}, measured_start=True) is None
    assert scope.trusted and scope.checks == 1
    monkeypatch.setattr(planner, method, lambda *_args, **_kwargs: 0.)
    assert scope.check(start, end, (), {}, measured_start=True) is None
    assert not scope.trusted and scope.checks == 2 and scope.reuses == 0
