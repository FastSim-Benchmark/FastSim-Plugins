"""Geometrically rejected preflights retain evidence without a numerical solve."""

from dataclasses import replace

import pytest
from tests.task import test_serial_failed_preflight_evidence as evidence
from tests.task import test_serial_wholebody_withdrawal as transfer

from fastsim_plugin_mission.task.motions import door_entry_routes
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff

np = transfer.np
pin = transfer.pin
coal = transfer.coal
Obstacle = transfer.Obstacle
scene = transfer.scene
release_scene = transfer.release_scene
serial_scene = transfer.serial_scene
shared_carrier_scene = transfer.shared_carrier_scene
body_policy = transfer.body_policy
controller = evidence.controller


def forbid_numerical(policy, monkeypatch):
    monkeypatch.setattr(policy, "_cartesian_plan", lambda *args, **kwargs: pytest.fail("Geometry must reject first"))
    monkeypatch.setattr(policy.planner.execution, "step", lambda *args: pytest.fail("No numerical solve is allowed"))
    monkeypatch.setattr(policy.planner.execution, "reset", lambda **kwargs: pytest.fail("No history reset is allowed"))


def blocked_route(policy, frame):
    target = policy.robot.pose(frame).copy()
    target.translation += target.rotation@np.array([.05, 0., 0.])
    blocker = Obstacle("preflight-endpoint-blocker", coal.Sphere(.02), target.copy())
    return (target,), blocker


def fresh_compound(policy, observed):
    robot = policy.robot
    return policy._fresh_release_compound(
        observed, observed.obstacles[0], np.array([0., 0., 1.]), observed.hinge_pose, observed.hinge_axis,
        policy.direction, robot.pose(policy.pull.frame), observed.world_from_model.inverse()*policy.waiting_world,
        policy._without_grasp(observed.obstacles),
    )


def test_real_blocked_exit_records_rejection_marker_without_numerical_calls(body_policy, monkeypatch):
    policy, observed, _ = body_policy
    policy.withdrawal_strategy = "whole_body"
    route, blocker = blocked_route(policy, policy.pull.frame)
    observed = replace(observed, obstacles=(*observed.obstacles, blocker))
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: (route,))
    forbid_numerical(policy, monkeypatch)
    assert not door_entry_routes.route_clear(policy.robot, policy.pull.frame, policy.pull_body_geometry,
                                             route, policy._without_grasp(observed.obstacles),
                                             policy.config.safe_distance)
    policy.plan_status = "cartesian_ik_rejected"
    before = evidence.fixtures.history(policy)
    attempts = policy.plan_attempts
    carrier, waiting = dict(policy.carrier_positions), policy.waiting_world.homogeneous.copy()
    with pytest.raises(RuntimeError, match="serial release preload exit rejected: body_transfer_no_clear_exit_route"):
        fresh_compound(policy, observed)
    assert policy._preflight_rejected and policy.plan_status == "body_transfer_no_clear_exit_route"
    assert not policy.compound_attempts and policy.plan_attempts == attempts
    assert evidence.fixtures.history(policy) == before
    assert policy.carrier_positions == carrier and not policy.wholebody_withdrawal_certified
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)


def test_real_step_records_zero_counter_geometric_failure_before_any_new_command(controller, monkeypatch):
    execution, policy, observed, calls, count, _ = controller
    policy.phase = "release"
    policy.withdrawal_strategy = "whole_body"
    policy.direction = -1
    policy.plan_status = "cartesian_ik_rejected"
    route, blocker = blocked_route(policy, policy.pull.frame)
    observed = replace(observed, timestamp=execution.config.dt, obstacles=(*observed.obstacles, blocker))
    policy.waiting_world = observed.world_from_model*execution.robot.pose(policy.push.frame)
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: (route,))
    forbid_numerical(policy, monkeypatch)
    errors = []

    def reject(state, goal, current, axis, hinge, delta, **kwargs):
        policy._release_search_positions = kwargs["measured_positions"]
        try:
            fresh_compound(policy, state)
        except RuntimeError as error:
            errors.append(error)
            raise
        pytest.fail("A blocked exit must not become a command")

    monkeypatch.setattr(policy, "_update", reject)
    monkeypatch.setattr(policy, "update", SerialDoorHandoff.update.__get__(policy))
    before = evidence.fixtures.history(policy)
    attempts, previous = policy.plan_attempts, execution.command_q.copy()
    with pytest.raises(RuntimeError, match="body_transfer_no_clear_exit_route") as caught:
        execution.step(observed)
    assert errors == [caught.value] and execution.closed
    captured = execution._failed_preflight_diagnostics
    assert captured is not None and captured["preflight_failed"]
    assert captured["entry_plan_status"] == "body_transfer_no_clear_exit_route"
    assert captured["failure_message"] == str(caught.value) and captured["compound_attempts"] == []
    assert captured["raw_model_positions"] == observed.positions
    assert captured["obstacles_model"][-1]["name"] == blocker.name
    assert len(calls) == count and policy.plan_attempts == attempts
    assert evidence.fixtures.history(policy) == before
    np.testing.assert_array_equal(execution.command_q, previous)


def test_entry_geometric_filter_zero_routes_replaces_an_old_ik_status(body_policy, monkeypatch):
    policy, observed, _ = body_policy
    route, blocker = blocked_route(policy, policy.push.frame)
    obstacles = (*policy._without_grasp(observed.obstacles), blocker)
    monkeypatch.setattr(policy, "_clear_entry_routes", SerialDoorHandoff._clear_entry_routes.__get__(policy))
    monkeypatch.setattr(door_entry_routes, "entry_routes", lambda *args, **kwargs: (route,))
    forbid_numerical(policy, monkeypatch)
    policy.plan_status = "cartesian_ik_rejected"
    before, attempts = evidence.fixtures.history(policy), policy.plan_attempts
    q = policy.robot.configuration(observed.positions)
    assert policy._body_entry(observed, observed.obstacles[0], np.array([0., 0., 1.]), observed.hinge_pose,
                              observed.hinge_axis, policy.direction, q, obstacles) is None
    assert policy.plan_status == "body_entry_no_clear_route"
    assert policy.entry_route_proposal["selected_proposal_count"] == 1
    assert policy.entry_route_proposal["selected_clear_count"] == 0
    assert policy.plan_attempts == attempts and evidence.fixtures.history(policy) == before


@pytest.mark.parametrize("raises", [False, True])
def test_next_update_resets_the_marker_before_nonplanning_result_or_failure(body_policy, monkeypatch, raises):
    policy, observed, _ = body_policy
    policy._preflight_rejected = True
    before = evidence.fixtures.history(policy)
    attempts = policy.plan_attempts
    error = RuntimeError("ordinary measured-state rejection")

    def observe_only(*args, **kwargs):
        assert not policy._preflight_rejected
        if raises:
            raise error
        return None, (), observed.obstacles

    monkeypatch.setattr(policy, "_update", observe_only)
    forbid_numerical(policy, monkeypatch)
    if raises:
        with pytest.raises(RuntimeError) as caught:
            transfer.stages.update(policy, observed)
        assert caught.value is error
    else:
        assert transfer.stages.update(policy, observed) == (None, (), observed.obstacles)
        assert not policy._previous_capture_planned and not policy._release_planning_capture
    assert not policy._preflight_rejected and policy.plan_attempts == attempts
    assert evidence.fixtures.history(policy) == before
