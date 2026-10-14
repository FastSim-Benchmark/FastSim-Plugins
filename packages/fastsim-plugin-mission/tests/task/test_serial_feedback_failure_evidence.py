"""Rejected feedback exposes only the current candidates actually inspected."""

import json
from copy import deepcopy
from dataclasses import replace

import pytest
from tests.task import test_serial_wholebody_withdrawal as fixtures

from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker

np = fixtures.np
pin = fixtures.pin
coal = fixtures.coal
Obstacle = fixtures.Obstacle
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller


def feedback_case(case, monkeypatch, *, ordinary_failure=False):
    execution, policy, observed, calls, baseline, _ = case
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": -.2, "grip": .012},
                       obstacles=policy._without_grasp(observed.obstacles))
    robot = execution.robot
    fixtures.timed_wholebody(policy, observed, robot)
    policy.release_positions = {"grip": .012}
    actual = robot.configuration(observed.positions)
    previous = robot.configuration({**observed.positions, "right_x": -.197})
    nominal = robot.configuration({**observed.positions, "right_x": -.2001})
    old_reference_x = -.2-.000356/(1-min(1., 4*execution.config.dt))
    old_reference = robot.configuration({**observed.positions, "right_x": old_reference_x})
    tracker = FeedbackJointTracker(robot, execution.config, execution._transfer_limits["velocity"],
                                   previous, old_reference)
    execution.command_q = previous.copy()
    execution._transfer_tracker = tracker
    execution._transfer_tracker_path = policy.transfer_path
    robot.update(previous)
    rim_pose = robot.pose(policy.pull.frame).copy()
    rim_pose.translation += rim_pose.rotation@np.array([.0060001, 0., 0.])
    observed = replace(observed, obstacles=(*observed.obstacles,
                       Obstacle("feedback-budget-rim", coal.Sphere(.001), rim_pose)))
    robot.update(actual)

    def schedule(state, goal, current, *args, **kwargs):
        policy.transfer_command_q = nominal.copy()
        policy.frame_targets = {policy.pull.frame: current.copy(),
                                policy.push.frame: state.world_from_model.inverse()*policy.waiting_world}
        return current.copy(), (), state.obstacles

    monkeypatch.setattr(policy, "update", schedule)
    if ordinary_failure:
        monkeypatch.setattr(policy.planner, "validate_segment", lambda *args, **kwargs: "scene_collision")
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("feedback must not solve QP"))
    monkeypatch.setattr(execution.solver, "reset", lambda **kwargs: pytest.fail("evidence must not reset history"))
    return execution, policy, observed, calls, baseline, tracker, actual, previous, nominal, old_reference


def fail_and_record(case):
    execution, _, observed, _, _, tracker, _, previous, _, old_reference = case
    original = tracker.step
    errors = []

    def retain_error(*args, **kwargs):
        try:
            return original(*args, **kwargs)
        except RuntimeError as error:
            errors.append(error)
            raise

    tracker.step = retain_error
    with pytest.raises(RuntimeError) as caught:
        execution.step(observed)
    assert errors == [caught.value] and caught.value is errors[0]
    assert execution.closed
    np.testing.assert_array_equal(execution.command_q, previous)
    np.testing.assert_array_equal(tracker.command_q, previous)
    np.testing.assert_array_equal(tracker.reference_q, old_reference)
    return caught.value, execution._failed_preflight_diagnostics


def test_real_tracker_budget_failure_records_ten_actual_guard_candidates_and_raw_context(controller, monkeypatch):
    case = feedback_case(controller, monkeypatch)
    execution, policy, observed, calls, count, tracker, actual, previous, nominal, old_reference = case
    error, evidence = fail_and_record(case)
    assert "admission budget exhausted" in str(error)
    assert "strict_tool_scene_clearance:right:feedback-budget-rim" in str(error)
    assert evidence is not None and evidence["serial_feedback_failed"] is True
    assert evidence["serial_policy_failed"] is False and evidence["preflight_failed"] is False
    assert evidence["raw_model_positions"] == observed.positions
    assert evidence["numerical_model_positions"] == observed.positions
    assert evidence["issued_model_positions"] == execution.robot.positions(previous)
    assert evidence["feedback_nominal_model_positions"] == execution.robot.positions(nominal)
    assert evidence["feedback_previous_model_positions"] == execution.robot.positions(previous)
    attempts = evidence["feedback_guard_attempts"]
    assert len(attempts) == 10 and attempts[1]["reason"] is None
    assert all(item["returned"] for item in attempts)
    assert all("previous drive segment" in attempts[index]["reason"] for index in (0, *range(2, 10)))
    positions = [item["candidate_model_positions"]["right_x"] for item in attempts]
    assert positions == pytest.approx([-.196744, -.197, *(-.197+.000256/2**n for n in range(1, 9))])
    assert evidence["feedback_final_guard_candidate_model_positions"] == attempts[-1]["candidate_model_positions"]
    for item in attempts:
        np.testing.assert_array_equal(execution.robot.configuration(item["candidate_model_positions"]),
                                      item["candidate_model_q"])
    json.dumps(evidence, allow_nan=False)
    assert len(calls) == count and policy.planner.planning_runs == 0
    assert tracker is execution._transfer_tracker
    execution.robot.update(actual)
    np.testing.assert_array_equal(tracker.reference_q, old_reference)
    saved = deepcopy(evidence)
    nominal[:] += .001
    observed.positions["grip"] += .001
    observed.obstacles[-1].pose.translation[:] += .01
    policy.waiting_world.translation[:] += .1
    assert evidence == saved


def test_feedback_evidence_is_detached_and_no_guard_call_does_not_invent_a_candidate(controller, monkeypatch):
    case = feedback_case(controller, monkeypatch, ordinary_failure=True)
    execution, policy, observed, calls, count, _, _, _, nominal, _ = case
    error, evidence = fail_and_record(case)
    assert "previous command admission rejected" in str(error)
    assert evidence["feedback_guard_attempts"] == []
    assert evidence["feedback_final_guard_candidate_model_positions"] is None
    saved = deepcopy(evidence)
    nominal[:] += .001
    observed.positions["right_x"] += .01
    observed.world_from_model.translation[:] += .01
    policy.waiting_world.translation[:] += .1
    policy.compound_attempts.append({"status": "mutated"})
    execution.diagnostics["feedback_guard_attempts"] = [{"reason": "mutated"}]
    assert evidence == saved and len(calls) == count
    with pytest.raises(RuntimeError, match="closed"):
        execution.step(observed)
    assert execution._failed_preflight_diagnostics is None


def test_guard_exception_records_only_the_started_check_and_keeps_the_original_error(controller, monkeypatch):
    case = feedback_case(controller, monkeypatch)
    execution, policy, _, _, _, _, _, _, _, _ = case
    original_error = RuntimeError("strict guard failed before returning a reason")

    def fail_guard(*args, **kwargs):
        raise original_error

    monkeypatch.setattr(policy, "_transfer_command_failure", fail_guard)
    error, evidence = fail_and_record(case)
    assert error is original_error
    attempts = evidence["feedback_guard_attempts"]
    assert len(attempts) == 1 and attempts[0]["returned"] is False and attempts[0]["reason"] is None
    assert evidence["feedback_final_guard_candidate_model_positions"] == attempts[0]["candidate_model_positions"]
    assert evidence["serial_feedback_failed"] is True and evidence["serial_policy_failed"] is False
    assert execution.closed
    json.dumps(evidence, allow_nan=False)


def test_successful_new_capture_clears_feedback_failure_evidence(controller):
    execution, _, observed, calls, baseline, _ = controller
    execution._failed_preflight_diagnostics = {"serial_feedback_failed": True, "feedback_guard_attempts": []}
    command = execution.step(replace(observed, timestamp=execution.config.dt))
    assert not command.done and execution._failed_preflight_diagnostics is None
    assert len(calls) == baseline+1
