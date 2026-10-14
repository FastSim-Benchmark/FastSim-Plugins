"""Rejected serial policies expose detached inputs without changing control."""

import asyncio
from copy import deepcopy
from dataclasses import replace

import pytest
from tests.task import test_serial_prepared_command as fixtures

np = fixtures.np
pin = fixtures.pin
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller


def failing_capture(case, monkeypatch, *, counter="runs", error=None):
    execution, policy, observed, calls, count, _ = case
    policy.phase = "release"
    policy.direction = -1
    policy.plan_status = "cartesian_ik_rejected"
    policy.compound_attempts = [{"stage": "body_exit", "status": "cartesian_ik_rejected",
                                 "goals_model_se3s": [{"left": [[1., 0.], [0., 1.]]}]}]
    policy.entry_route_proposal = {"selected_margin_m": .004, "nested": {"selected": [2]}}
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "grip": .0400003})
    policy.release.start(observed)
    policy.waiting_world = observed.world_from_model*execution.robot.pose(policy.push.frame)
    previous = execution.command_q.copy()
    carrier = dict(policy.carrier_positions)
    waiting = policy.waiting_world.homogeneous.copy()
    before_history = fixtures.history(policy)
    before_attempts, before_runs = policy.plan_attempts, policy.planner.planning_runs
    error = RuntimeError("serial release preload exit rejected: cartesian_ik_rejected") if error is None else error
    received = []

    def fail(state, goal, current, *args, **kwargs):
        received.append((dict(state.positions), dict(kwargs.get("measured_positions", {})),
                         dict(kwargs.get("issued_positions", {}))))
        if counter in {"runs", "both"}:
            policy.planner.planning_runs += 1
        if counter in {"attempts", "both"}:
            policy.plan_attempts += 1
        raise error

    monkeypatch.setattr(policy, "update", fail)
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("Failed preflight must not solve live QP"))
    monkeypatch.setattr(execution.solver, "reset", lambda **kwargs: pytest.fail("Evidence must not reset live history"))
    with pytest.raises(type(error)) as caught:
        execution.step(observed)
    assert caught.value is error and execution.closed
    assert len(calls) == count and len(received) == 1
    assert policy.plan_attempts == before_attempts+int(counter in {"attempts", "both"})
    assert policy.planner.planning_runs == before_runs+int(counter in {"runs", "both"})
    after_history = list(before_history)
    after_history[5] = policy.planner.planning_runs
    assert fixtures.history(policy) == tuple(after_history)
    assert policy.carrier_positions == carrier
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)
    np.testing.assert_array_equal(execution.command_q, previous)
    return execution, policy, observed, received[0], error


@pytest.mark.parametrize("counter", ["runs", "attempts", "both", "none"])
def test_real_step_failure_records_exact_raw_model_and_issued_context_without_another_command(
    controller, monkeypatch, counter,
):
    execution, policy, observed, received, error = failing_capture(controller, monkeypatch, counter=counter)
    evidence = execution._failed_preflight_diagnostics
    assert evidence is not None and evidence["preflight_failed"] is (counter != "none")
    assert evidence["serial_policy_failed"] is True
    assert evidence["failure_type"] == "RuntimeError" and evidence["failure_message"] == str(error)
    assert evidence["sim_time_s"] == observed.timestamp and evidence["handoff_phase"] == "release"
    assert evidence["raw_model_positions"] == received[1] == observed.positions
    assert evidence["numerical_model_positions"] == received[0]
    assert evidence["issued_model_positions"] == received[2]
    assert evidence["raw_model_positions"]["grip"] == .0400003
    assert evidence["numerical_model_positions"]["grip"] == evidence["issued_model_positions"]["grip"] == .04
    assert evidence["door_direction"] == -1 and evidence["measured_angle_rad"] == observed.measured_angle
    assert evidence["entry_plan_status"] == "cartesian_ik_rejected"
    assert evidence["compound_attempts"] == policy.compound_attempts
    assert evidence["entry_route_proposal"] == policy.entry_route_proposal
    assert evidence["carrier_positions"] == policy.carrier_positions
    np.testing.assert_array_equal(evidence["world_from_model_se3"], observed.world_from_model.homogeneous)
    np.testing.assert_array_equal(evidence["hinge_model_se3"],
                                  (observed.world_from_model.inverse()*observed.hinge_pose).homogeneous)
    np.testing.assert_array_equal(evidence["hinge_axis_model"],
                                  observed.world_from_model.rotation.T@observed.hinge_axis)
    np.testing.assert_array_equal(evidence["original_waiting_world_se3"], policy.waiting_world.homogeneous)
    goal = execution.secondary_goal
    assert evidence["secondary_goal_world"] == {"position": list(goal.position), "quaternion": list(goal.quaternion)}
    normal = (observed.world_from_model.rotation.T@pin.Quaternion(*goal.quaternion).matrix())[:, 2]
    np.testing.assert_array_equal(evidence["panel_normal_model"], normal)
    assert evidence["handoff_policy_wall_s"] >= 0.
    for captured, obstacle in zip(evidence["obstacles_model"], observed.obstacles, strict=True):
        assert captured["name"] == obstacle.name and captured["allowed_frames"] == sorted(obstacle.allowed_frames)
        np.testing.assert_array_equal(captured["pose_se3"], obstacle.pose.homogeneous)
        np.testing.assert_array_equal(captured["linear_velocity"], obstacle.linear_velocity)
        np.testing.assert_array_equal(captured["angular_velocity"], obstacle.angular_velocity)


@pytest.mark.parametrize("counter", ["runs", "none"])
def test_failed_evidence_is_detached_from_mutable_inputs_and_nested_policy_diagnostics(
    controller, monkeypatch, counter,
):
    execution, policy, observed, _, _ = failing_capture(controller, monkeypatch, counter=counter)
    evidence = execution._failed_preflight_diagnostics
    assert evidence is not None
    saved = deepcopy(evidence)
    observed.positions["grip"] = 0.
    observed.world_from_model.translation[:] += .1
    observed.hinge_axis[:] *= -1.
    observed.obstacles[0].pose.translation[:] += .1
    observed.obstacles[0].linear_velocity[:] += 1.
    policy.waiting_world.translation[:] += .2
    policy.carrier_positions["carrier_x"] += .1
    policy.compound_attempts[0]["goals_model_se3s"][0]["left"][0][0] = 99.
    policy.entry_route_proposal["nested"]["selected"].append(3)
    execution.diagnostics["grasp_contact"]["gaps_m"]["tampered"] = 1.
    assert evidence == saved


def test_gradual_release_stall_records_exact_nonplanning_context_without_new_actuation(controller, monkeypatch):
    error = RuntimeError("serial handoff gradual release stalled")
    execution, policy, observed, received, caught = failing_capture(
        controller, monkeypatch, counter="none", error=error,
    )
    evidence = execution._failed_preflight_diagnostics
    assert caught is error and execution.closed
    assert evidence is not None and evidence["preflight_failed"] is False
    assert evidence["serial_policy_failed"] is True and evidence["failure_message"] == str(error)
    assert evidence["sim_time_s"] == observed.timestamp and evidence["handoff_phase"] == "release"
    assert evidence["raw_model_positions"] == received[1] == observed.positions
    assert evidence["numerical_model_positions"] == received[0]
    assert evidence["issued_model_positions"] == received[2]
    assert evidence["release_drive_ready"] == policy.release_drive_ready
    assert evidence["release_unloading"] == policy.release_unloading
    assert evidence["release_clearance_opening"] == policy.release_clearance_opening
    assert evidence["raw_partial_release_clear"] == policy.raw_partial_release_clear
    assert evidence["withdrawal_strategy"] == policy.withdrawal_strategy
    assert evidence["wholebody_withdrawal_certified"] == policy.wholebody_withdrawal_certified
    assert evidence["release_handle_clearance_m"] == policy.handle_clearance
    assert evidence["release_other_clearance_m"] == policy.release_clearance
    assert evidence["release_unload_goal_world_se3"] is None


def test_solver_runtime_error_outside_serial_update_has_no_policy_failure_snapshot(controller, monkeypatch):
    execution, _, observed, _, _, _ = controller
    error = RuntimeError("whole-body solver rejected this command")

    def fail(problem):
        raise error

    monkeypatch.setattr(execution.solver, "step", fail)
    previous = execution.command_q.copy()
    with pytest.raises(RuntimeError) as caught:
        execution.step(replace(observed, timestamp=execution.config.dt))
    assert caught.value is error and execution.closed
    assert execution._failed_preflight_diagnostics is None
    np.testing.assert_array_equal(execution.command_q, previous)


@pytest.mark.parametrize("error_type", [ValueError, asyncio.CancelledError])
def test_nonruntime_planning_exceptions_do_not_enter_the_new_evidence_branch(controller, monkeypatch, error_type):
    error = error_type("original failure")
    execution, _, _, _, caught = failing_capture(controller, monkeypatch, error=error)
    assert caught is error and execution._failed_preflight_diagnostics is None


def test_successful_new_step_clears_any_previous_failed_preflight_evidence(controller):
    execution, policy, observed, calls, count, _ = controller
    execution._failed_preflight_diagnostics = {"preflight_failed": True, "failure_message": "old capture"}
    observed = replace(observed, timestamp=execution.config.dt)
    previous = execution.command_q.copy()
    carrier = dict(policy.carrier_positions)
    command = execution.step(observed)
    assert not command.done and execution._failed_preflight_diagnostics is None
    assert len(calls) == count+1 and policy.carrier_positions == carrier
    np.testing.assert_array_equal(execution.command_q, previous)


def test_a_closed_followup_clears_old_evidence_instead_of_relabeling_the_new_failure(controller, monkeypatch):
    execution, _, observed, _, _ = failing_capture(controller, monkeypatch)
    assert execution._failed_preflight_diagnostics is not None
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    with pytest.raises(RuntimeError, match="execution is closed"):
        execution.step(fresh)
    assert execution._failed_preflight_diagnostics is None
