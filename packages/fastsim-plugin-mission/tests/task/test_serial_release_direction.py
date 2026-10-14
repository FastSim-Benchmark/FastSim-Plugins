"""Jaw progress must never overwrite the authored door-opening direction."""

from dataclasses import replace

import pytest
from tests.task import test_serial_release_clearance_opening as fixtures

np = pytest.importorskip("numpy")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
body_policy = fixtures.body_policy
unloading_case = fixtures.unloading_case
opening_case = fixtures.opening_case


def continue_unloading(policy, observed, direction, monkeypatch):
    observed = replace(observed, timestamp=observed.timestamp+policy.config.dt)
    policy.robot.update(policy.robot.configuration(observed.positions))
    policy._release_search_positions = observed.positions
    policy._issued_positions = dict(observed.positions)
    received = []

    def compound(*args):
        received.append(args[5])
        return (policy.robot.pose(policy.pull.frame).copy(),)

    monkeypatch.setattr(policy, "_fresh_release_compound", compound)
    current = policy.robot.pose(policy.pull.frame).copy()
    waiting = observed.world_from_model.inverse()*policy.waiting_world
    route = policy._continue_release_unload(
        observed, observed.obstacles[0], np.array([0., 0., 1.]), observed.hinge_pose,
        observed.hinge_axis, direction, current, waiting, observed.obstacles,
    )
    assert route is not None and policy.release_drive_ready
    return received


def test_positive_jaw_opening_retains_negative_door_direction(opening_case, monkeypatch):
    policy, _, observed, _, _ = opening_case
    assert policy.release._directions["grip"] == 1.
    clock = policy._release_unload_progress_time
    baseline = dict(policy._release_clearance_opening_positions)
    assert continue_unloading(policy, observed, -1., monkeypatch) == [-1.]
    assert policy._release_unload_progress_time == clock
    assert policy._release_clearance_opening_positions == baseline


@pytest.mark.parametrize("jaw_direction,door_direction", [(1., 1.), (-1., -1.), (-1., 1.)])
def test_door_direction_is_independent_of_jaw_opening_sign(opening_case, monkeypatch, jaw_direction, door_direction):
    policy, _, observed, _, _ = opening_case
    policy.pull = replace(policy.pull, open_joints={"grip": .04 if jaw_direction > 0 else 0.})
    policy.release.pull = policy.pull
    policy.release._directions["grip"] = jaw_direction
    clock = policy._release_unload_progress_time
    assert continue_unloading(policy, observed, door_direction, monkeypatch) == [door_direction]
    assert policy._release_unload_progress_time == clock


@pytest.mark.parametrize("order,door_direction", [("positive_last", -1.), ("negative_last", 1.)])
def test_multiple_driver_directions_do_not_make_the_last_driver_the_door_direction(
    opening_case, monkeypatch, order, door_direction,
):
    policy, _, observed, _, _ = opening_case
    # A second unchanged independent coordinate isolates multi-driver progress
    # bookkeeping. The real FK/clearance checks still use its measured value.
    limits = (("grip", .04), ("left_x", observed.positions["left_x"]-.04))
    if order == "positive_last":
        limits = tuple(reversed(limits))
    policy.pull = replace(policy.pull, open_joints=dict(limits))
    policy.release.pull = policy.pull
    policy.release._directions = {"grip": 1., "left_x": -1.}
    policy.release.tolerances["left_x"] = .002
    policy.release._progress_positions["left_x"] = observed.positions["left_x"]
    policy._release_clearance_opening_positions = {name: observed.positions[name] for name, _ in limits}
    clock = policy._release_unload_progress_time
    baseline = dict(policy._release_clearance_opening_positions)
    assert continue_unloading(policy, observed, door_direction, monkeypatch) == [door_direction]
    assert policy._release_unload_progress_time == clock
    assert policy._release_clearance_opening_positions == baseline


@pytest.mark.parametrize("door_direction", [-1., 1.])
def test_no_clearance_opening_baseline_keeps_the_original_door_direction(opening_case, monkeypatch, door_direction):
    policy, _, observed, _, _ = opening_case
    policy._release_clearance_opening_positions = None
    clock = policy._release_unload_progress_time
    assert continue_unloading(policy, observed, door_direction, monkeypatch) == [door_direction]
    assert policy._release_clearance_opening_positions is None
    assert policy._release_unload_progress_time == clock


@pytest.mark.parametrize("jaw_direction", [-1., 1.])
@pytest.mark.parametrize("change,credited", [
    (0., False), (.00002, False), (.00005, True), (-.0002, False), (.0002, True),
])
def test_direction_separation_preserves_measured_progress_and_original_anchors(
    opening_case, monkeypatch, jaw_direction, change, credited,
):
    policy, _, observed, _, _ = opening_case
    policy.pull = replace(policy.pull, open_joints={"grip": .04 if jaw_direction > 0 else 0.})
    policy.release.pull = policy.pull
    policy.release._directions["grip"] = jaw_direction
    clock, release_clock = policy._release_unload_progress_time, policy.release.progress_time
    baseline = dict(policy._release_clearance_opening_positions)
    goal = policy._release_unload_goal_world.homogeneous.copy()
    waiting = policy.waiting_world.homogeneous.copy()
    carrier = dict(policy.carrier_positions)
    fresh = replace(observed, positions={**observed.positions, "grip": observed.positions["grip"]+jaw_direction*change})
    assert continue_unloading(policy, fresh, -jaw_direction, monkeypatch) == [-jaw_direction]
    expected_time = observed.timestamp+policy.config.dt if credited else clock
    assert policy._release_unload_progress_time == expected_time
    assert policy._release_clearance_opening_positions == {
        "grip": fresh.positions["grip"] if credited else baseline["grip"]}
    assert policy.release.progress_time == (observed.timestamp+policy.config.dt if credited else release_clock)
    assert policy.carrier_positions == carrier
    np.testing.assert_array_equal(policy._release_unload_goal_world.homogeneous, goal)
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)
