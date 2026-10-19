"""Only one worker's exact successful entry guard can avoid its duplicate.

Toy RobotModel, production timed playback and feedback are real. Synthetic
issued coordinates exercise this private boundary without any SDK receipt.
"""

from dataclasses import replace

import pytest
from tests.task import test_serial_entry_full_reference_c1 as fixtures

from fastsim_plugin_mission.task.motions.bounded_frame_plan import FramePlanResult
from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

np = fixtures.np
coal = fixtures.fixtures.coal
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
parking_prepared = fixtures.parking_prepared
entry_prepared = fixtures.entry_prepared


@pytest.fixture
def entering(entry_prepared, monkeypatch):
    execution, policy, observed, _, _ = entry_prepared
    robot = execution.robot
    raw, goal = robot.configuration(observed.positions), fixtures.full_target(entry_prepared, push_offset=.001)
    plan = FramePlanResult(True, "succeeded", (raw, goal), 1, 0., 0., 1, 0., 0)
    limits = {kind: dict.fromkeys(robot.independent, value)
              for kind, value in (("velocity", 1.), ("acceleration", 10.), ("jerk", 100.))}
    policy.transfer_path = TimedJointPath(robot, plan, limits, execution.config)
    robot.update(goal)
    policy.waypoints = [{frame: robot.pose(frame).copy() for frame in (policy.pull.frame, policy.push.frame)}]
    robot.update(raw)
    policy._issued_positions = dict(observed.positions)
    execution.command_q = raw.copy()
    execution._prepared_command = None
    execution._transfer_limits = limits

    def update(state, _secondary, current, _axis, _hinge, _delta, **kwargs):
        policy._release_search_positions = dict(kwargs.get("measured_positions", state.positions))
        policy._check_measured_transfer_hold(state)
        policy.last_time = state.timestamp
        policy._follow(state, state.obstacles)
        return current, (), state.obstacles

    monkeypatch.setattr(policy, "update", update)
    state = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    calls = []
    original = SerialDoorHandoff._transfer_command_failure

    def inspected(active, *args, **kwargs):
        result = original(active, *args, **kwargs)
        calls.append((active, args[0], args[2].copy(), result))
        return result

    monkeypatch.setattr(SerialDoorHandoff, "_transfer_command_failure", inspected)
    return execution, policy, state, calls


def test_same_entry_candidate_reuses_only_duplicate_task_guard_and_keeps_raw_and_park_checks(entering, monkeypatch):
    execution, policy, state, calls = entering
    basic, park = [], []
    validate = policy.planner.validate_segment
    parked = execution._check_serial_parked_command

    def raw_check(*args, **kwargs):
        basic.append((args[0].copy(), args[1].copy(), kwargs.get("measured_start", False)))
        return validate(*args, **kwargs)

    def parked_check(*args, **kwargs):
        park.append(True)
        return parked(*args, **kwargs)

    monkeypatch.setattr(policy.planner, "validate_segment", raw_check)
    monkeypatch.setattr(execution, "_check_serial_parked_command", parked_check)
    command = execution.step(state)
    assert isinstance(command, WholeBodyCommand) and command.phase == "enter" and not command.done
    assert len(calls) == 1 and calls[0][3] is None and len(park) == 1
    assert execution.diagnostics["transfer_guard_reused"] is True
    raw, end, measured_start = basic[-1]
    assert measured_start
    np.testing.assert_array_equal(raw, execution.robot.configuration(state.positions))
    np.testing.assert_array_equal(end, execution.command_q)
    assert not any("receipt" in name for name in vars(execution._prepared_command.policy))


def test_candidate_change_after_tracker_success_requires_original_task_revalidation(entering, monkeypatch):
    execution, policy, state, calls = entering
    step = FeedbackJointTracker.step

    def changed(tracker, *args, **kwargs):
        candidate = step(tracker, *args, **kwargs).copy()
        joint = execution.robot.model.frames[execution.robot.model.getFrameId(policy.push.frame)].parentJoint
        candidate[execution.robot.model.joints[joint].idx_q] += .000001
        return candidate

    monkeypatch.setattr(FeedbackJointTracker, "step", changed)
    command = execution.step(state)
    assert isinstance(command, WholeBodyCommand) and len(calls) == 2
    assert all(call[3] is None for call in calls)
    assert not np.array_equal(calls[0][2], calls[1][2])
    assert execution.diagnostics["transfer_guard_reused"] is False


@pytest.mark.parametrize("mutation", ["held", "scene_pose", "permission", "scene_shape", "robot_shape",
                                    "placement", "root", "phase", "config", "carrier", "grid", "pull_subset"])
def test_changed_context_requires_complete_original_task_guard(entering, monkeypatch, mutation):
    execution, policy, state, calls = entering
    step = FeedbackJointTracker.step

    def changed(tracker, *args, **kwargs):
        candidate = step(tracker, *args, **kwargs)
        rim = state.obstacles[-1]
        if mutation == "held":
            state.positions["grip"] += .0000001
        elif mutation == "scene_pose":
            rim.pose.translation[0] += .001
        elif mutation == "permission":
            object.__setattr__(rim, "allowed_frames", frozenset({policy.push.frame}))
        elif mutation == "scene_shape":
            object.__setattr__(rim, "shape", coal.Sphere(.002))
        elif mutation in {"placement", "robot_shape"}:
            geometry = execution.robot.geometry.geometryObjects[0]
            if mutation == "placement":
                geometry.placement.translation[2] += .000001
            else:
                geometry.geometry = coal.Sphere(.010001)
            execution.robot.geometry.geometryObjects[0] = geometry
        elif mutation == "root":
            state.world_from_model.translation[0] += .000001
        elif mutation == "phase":
            policy.phase = "withdraw"
        elif mutation == "config":
            policy.config = replace(policy.config, alignment_tolerance_m=.00200001)
        elif mutation == "carrier":
            policy.carrier_positions["carrier_x"] = state.positions["carrier_x"]
        elif mutation == "grid":
            policy.planner.collision_joint_step *= .5
        else:
            policy.pull_body_geometry = (*policy.pull_body_geometry, policy.pull_body_geometry[0])
        return candidate

    monkeypatch.setattr(FeedbackJointTracker, "step", changed)
    command = execution.step(state)
    assert isinstance(command, WholeBodyCommand) and len(calls) == 2
    assert all(call[3] is None for call in calls)
    assert execution.diagnostics["transfer_guard_reused"] is False


def test_failed_latest_attempt_clears_an_earlier_success_receipt(entering, monkeypatch):
    execution, _policy, state, calls = entering
    original = SerialDoorHandoff._transfer_command_failure
    failure = "serial whole-body transfer command rejected: strict_tool_scene_clearance"
    step = FeedbackJointTracker.step

    def refused(active, *args, **kwargs):
        result = original(active, *args, **kwargs)
        return failure if len(calls) >= 2 else result

    def inconsistent_return(tracker, *args, **kwargs):
        candidate = step(tracker, *args, **kwargs)
        assert kwargs["command_guard"](candidate.copy()) == failure
        # A deliberately invalid tracker adapter must not make the task reuse
        # a prior success when the latest actual task callback refused.
        return candidate

    monkeypatch.setattr(SerialDoorHandoff, "_transfer_command_failure", refused)
    monkeypatch.setattr(FeedbackJointTracker, "step", inconsistent_return)
    with pytest.raises(RuntimeError, match="strict_tool_scene_clearance"):
        execution.step(state)
    assert execution.closed and len(calls) == 3
    assert execution.diagnostics["transfer_guard_reused"] is False


def test_prepared_c1_cannot_reuse_the_success_receipt_from_c0(entering):
    execution, _policy, state, calls = entering
    assert isinstance(execution.step(state), WholeBodyCommand)
    assert execution.diagnostics["transfer_guard_reused"] is True and len(calls) == 1
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt)
    command = fixtures.fixtures.parking.retained.revalidate(execution, fresh)
    assert isinstance(command, WholeBodyCommand) and len(calls) == 2
    assert calls[-1][1] is fresh
    assert execution.diagnostics["transfer_guard_reused"] is False


def test_rejected_c1_does_not_publish_the_old_c0_reuse_marker(entering):
    execution, policy, state, _calls = entering
    execution.step(state)
    assert execution.diagnostics["transfer_guard_reused"] is True
    joint = execution.robot.model.frames[execution.robot.model.getFrameId(policy.pull.frame)].parentJoint
    name = execution.robot.model.names[joint]
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt,
                    positions={**state.positions, name: state.positions[name]+.0021})
    with pytest.raises(RuntimeError):
        fixtures.fixtures.parking.retained.revalidate(execution, fresh)
    assert execution.diagnostics.get("transfer_guard_reused") is not True


def test_withdrawal_does_not_use_the_entry_only_receipt(entering):
    execution, policy, state, calls = entering
    policy.phase = "withdraw"
    command = execution.step(state)
    assert isinstance(command, WholeBodyCommand) and len(calls) == 2
    assert execution.diagnostics["transfer_guard_reused"] is False


def test_real_zero_feedback_candidate_still_requires_its_actual_task_guard(entering, monkeypatch):
    execution, _policy, state, calls = entering
    step = FeedbackJointTracker.step

    def current_reference(tracker, _reference, *args, **kwargs):
        # A controlled reference choice makes the real tracker produce a zero
        # active increment. It still invokes the production task callback.
        return step(tracker, tracker.command_q.copy(), *args, **kwargs)

    monkeypatch.setattr(FeedbackJointTracker, "step", current_reference)
    command = execution.step(state)
    assert isinstance(command, WholeBodyCommand) and len(calls) == 1
    np.testing.assert_array_equal(execution.command_q, execution.robot.configuration(state.positions))
    assert calls[0][3] is None and execution.diagnostics["transfer_guard_reused"] is True
