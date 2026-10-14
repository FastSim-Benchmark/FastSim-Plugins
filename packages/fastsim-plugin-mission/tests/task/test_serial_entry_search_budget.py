"""Parking alternatives and pose renewal share one bounded numerical search."""

from types import SimpleNamespace

import pytest
from tests.task import test_serial_handoff as fixtures
from tests.task.test_serial_exit_safety import fake_plan, proposals

from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene


def test_extended_parking_candidates_precede_ordinary_and_are_deduplicated():
    policy = object.__new__(SerialDoorHandoff)
    ordinary = tuple((pin.SE3(np.eye(3), np.array([index*.1, 0., 0.])),) for index in range(5))
    padded = (ordinary[1], *(tuple((pin.SE3(np.eye(3), np.array([.55+index*.1, 0., 0.])),)
                                 for index in range(4))))
    margins = []

    def routes(*args, parking_margin=0.):
        margins.append(parking_margin)
        return padded if parking_margin else ordinary

    policy._exit_routes = routes
    result = policy._entry_exits(None, None, None, None, None)
    assert margins == [.05, 0.]
    assert len(result) == 7
    for actual, expected in zip(result, (*padded[:4], ordinary[0], *ordinary[2:4]), strict=True):
        np.testing.assert_array_equal(actual[0].homogeneous, expected[0].homogeneous)


@pytest.fixture
def search(serial_scene, monkeypatch):
    backend, motion, state = serial_scene
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    routes = proposals(policy, 20, policy.push.frame)
    monkeypatch.setattr(policy, "_entry_exits", lambda *args: proposals(policy, 5))
    monkeypatch.setattr(policy, "_clear_entry_routes", lambda *args: routes)
    from fastsim_plugin_mission.task.motions import door_entry_routes

    monkeypatch.setattr(door_entry_routes, "route_clear", lambda *args: True)
    policy.waiting_world = state.world_from_model*policy.robot.pose(policy.push.frame)
    calls, renewals = [], []

    def plan(q, targets, obstacles, held):
        calls.append(targets)
        return fake_plan(q, targets)

    def renew(start, route):
        renewals.append(route)
        return (*route, route[-1].copy())

    policy.planner = SimpleNamespace(plan=plan, execution=SimpleNamespace(reset=lambda **kwargs: None))
    monkeypatch.setattr(policy, "_entry_targets", renew)
    return policy, state, calls, renewals


def admit(policy, state):
    return policy._plan_entry(state, state.obstacles[0], np.array([0., 0., 1.]), state.hinge_pose,
                              state.hinge_axis, 1., policy.robot.pose(policy.pull.frame), state.obstacles)


def test_original_success_does_not_generate_or_plan_a_continuation(search):
    policy, state, calls, renewals = search
    assert admit(policy, state)
    assert len(calls) == 2 and not renewals
    assert policy.inside_path_clear and not policy.release_targets


def test_parked_path_failure_can_renew_within_the_same_budget(search, monkeypatch):
    policy, state, calls, renewals = search
    checks = []

    def parked(*args):
        checks.append(True)
        return len(checks) > 1

    monkeypatch.setattr(policy, "_entry_parked_path_clear", parked)
    assert admit(policy, state)
    assert len(calls) == 3 and len(renewals) == 1
    assert len(policy.entry_route) == 2


def test_withdrawal_original_and_renewal_calls_share_twenty_run_limit(search, monkeypatch):
    policy, state, calls, renewals = search
    monkeypatch.setattr(policy, "_entry_parked_path_clear", lambda *args: False)
    assert not admit(policy, state)
    assert len(calls) == 20 and renewals
    assert policy.plan_status == "numerical_plan_budget"
    assert policy.last_attempt_angle == state.measured_angle
    assert not policy.inside_path_clear and not policy.release_targets


def test_numerical_rejection_does_not_generate_a_pose_renewal(search):
    policy, state, calls, renewals = search
    original = policy.planner.plan

    def reject_entry(q, targets, obstacles, held):
        result = original(q, targets, obstacles, held)
        waiting = state.world_from_model.inverse()*policy.waiting_world
        withdrawal = np.allclose(targets[0][policy.push.frame].homogeneous, waiting.homogeneous)
        return result if withdrawal else fake_plan(q, targets, success=False)

    policy.planner.plan = reject_entry
    assert not admit(policy, state)
    assert len(calls) == 20 and not renewals
    assert policy.plan_status == "numerical_plan_budget" and not policy.release_targets
