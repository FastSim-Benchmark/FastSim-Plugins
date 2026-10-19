"""One worker's actual complete-target proof can admit its identical nominal.

Robot geometry and guards are real. Issued references are synthetic unit-test
inputs, not SDK application evidence or a physical tracking claim.
"""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task import test_serial_entry_full_reference_c1 as references
from tests.task import test_serial_execution_guard_receipt as fixtures
from tests.task import test_serial_prepared_command as retained

from fastsim_plugin_mission.task.motions.bounded_frame_plan import FramePlanResult
from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff, _NominalTransferGuardReceipt
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
parking_prepared = fixtures.parking_prepared
entry_prepared = fixtures.entry_prepared
entering = fixtures.entering


@pytest.fixture
def counted(entering, monkeypatch):
    execution, policy, state, guards = entering
    checks, basic = [], []
    original = SerialDoorHandoff._transfer_nominal_failure
    validate = policy.planner.validate_segment

    def nominal(active, *args):
        checks.append((args[0].copy(), args[1].copy(), dict(args[3])))
        return original(active, *args)

    def segment(*args, **kwargs):
        basic.append((args[0].copy(), args[1].copy(), kwargs.get("measured_start", False)))
        return validate(*args, **kwargs)

    monkeypatch.setattr(SerialDoorHandoff, "_transfer_nominal_failure", nominal)
    monkeypatch.setattr(policy.planner, "validate_segment", segment)
    return execution, policy, state, guards, checks, basic


def test_same_complete_reference_reuses_its_actual_strict_proof_only(counted):
    execution, policy, state, guards, checks, basic = counted
    assert execution.step(state).phase == "enter"
    assert len(checks) == 1 and len(guards) == 1 and guards[0][3] is None
    assert execution.diagnostics["transfer_nominal_guard_checks"] == 0
    assert execution.diagnostics["transfer_nominal_guard_reuses"] == 1
    assert execution.diagnostics["transfer_guard_reused"] is True
    raw = execution.robot.configuration(state.positions)
    np.testing.assert_array_equal(checks[0][0], raw)
    np.testing.assert_array_equal(checks[0][1], policy._entry_full_reference_q)
    assert len(basic) > 3 and basic[-1][2] is True
    assert not any("receipt" in name for name in vars(execution._prepared_command.policy))
    assert policy._entry_geometry_reference_mode


def test_partial_reference_keeps_both_strict_full_and_nominal_checks(counted, entry_prepared, monkeypatch):
    from fastsim_plugin_mission.task.motions import timed_joint_path as timing

    execution, policy, state, guards, checks, _basic = counted
    full_check = SerialDoorHandoff._entry_full_reference_failure
    full_proofs = []

    def inspected_full(active, *args, **kwargs):
        result = full_check(active, *args, **kwargs)
        full_proofs.append(kwargs["_nominal_receipt"].context)
        return result

    monkeypatch.setattr(SerialDoorHandoff, "_entry_full_reference_failure", inspected_full)
    monkeypatch.setattr(timing, "parameterize_polyline", lambda request: SimpleNamespace(positions=request.waypoints))
    robot = execution.robot
    raw, goal = robot.configuration(state.positions), references.full_target(entry_prepared)
    plan = FramePlanResult(True, "succeeded", (raw, goal), 1, 0., 0., 1, 0., 0)
    policy.transfer_path = TimedJointPath(robot, plan, execution._transfer_limits, execution.config)
    robot.update(goal)
    policy.waypoints = [{frame: robot.pose(frame).copy() for frame in (policy.pull.frame, policy.push.frame)}]
    robot.update(raw)
    assert execution.step(state).phase == "enter"
    assert len(checks) == 2
    assert not np.array_equal(checks[0][1], checks[1][1])
    assert full_proofs == [None]
    assert execution.diagnostics["transfer_nominal_guard_checks"] == 1
    assert len(guards) >= 3
    assert execution.diagnostics["transfer_nominal_guard_reuses"] == len(guards)-1
    np.testing.assert_array_equal(policy._entry_full_reference_q, goal)
    assert policy.transfer_path.index == 0


def test_different_full_check_held_values_do_not_certify_the_candidate_nominal(counted, monkeypatch):
    execution, _policy, state, _guards, checks, _basic = counted
    full = SerialDoorHandoff._entry_full_reference_failure

    def changed(active, full_state, *args, **kwargs):
        positions = {**full_state.positions, "grip": full_state.positions["grip"]+1e-7}
        return full(active, replace(full_state, positions=positions), *args, **kwargs)

    monkeypatch.setattr(SerialDoorHandoff, "_entry_full_reference_failure", changed)
    assert execution.step(state).phase == "enter"
    assert len(checks) == 2 and checks[0][2]["grip"] != checks[1][2]["grip"]
    assert execution.diagnostics["transfer_nominal_guard_checks"] == 1
    assert execution.diagnostics["transfer_nominal_guard_reuses"] == 0


@pytest.mark.parametrize("mutation", ["component", "full_target", "scene"])
def test_changed_context_after_complete_proof_forces_nominal_revalidation(counted, monkeypatch, mutation):
    execution, policy, state, _guards, checks, _basic = counted
    step = FeedbackJointTracker.step

    def changed(tracker, *args, **kwargs):
        if mutation == "component":
            original = policy._transfer_parked_guard
            monkeypatch.setattr(policy, "_transfer_parked_guard", lambda *a: original(*a))
        elif mutation == "full_target":
            policy._entry_full_reference_q = policy._entry_full_reference_q.copy()
            policy._entry_full_reference_q[0] += 1e-7
        else:
            state.obstacles[-1].pose.translation[0] += 1e-7
        return step(tracker, *args, **kwargs)

    monkeypatch.setattr(FeedbackJointTracker, "step", changed)
    assert execution.step(state).phase == "enter"
    assert len(checks) == 2
    assert execution.diagnostics["transfer_nominal_guard_checks"] == 1
    assert execution.diagnostics["transfer_nominal_guard_reuses"] == 0


@pytest.mark.parametrize("outcome", ["bypass", "failure", "exception", "context_change"])
def test_only_an_executed_successful_unchanged_full_check_can_issue_proof(entry_prepared, monkeypatch, outcome):
    execution, policy, state, _, _ = entry_prepared
    robot = execution.robot
    raw = robot.configuration(state.positions)
    pose = robot.pose(policy.pull.frame).homogeneous.copy()
    policy._entry_geometry_reference_mode = outcome != "bypass"
    policy._entry_full_reference_q = references.full_target(entry_prepared, push_offset=.001)
    receipt = _NominalTransferGuardReceipt(context=("old",))
    error = RuntimeError("complete reference guard failed")
    version = []
    original = policy._transfer_nominal_failure

    def check(*args):
        if outcome == "failure":
            return "complete_target_blocked"
        if outcome == "exception":
            robot.update(references.full_target(entry_prepared, pull_offset=.003))
            raise error
        result = original(*args)
        version.append(True)
        return result

    monkeypatch.setattr(policy, "_transfer_nominal_failure", check)
    options = dict(_nominal_receipt=receipt, _full_nominal_context=lambda *_: (len(version),))
    hinge = state.world_from_model.inverse()*state.hinge_pose
    axis = state.world_from_model.rotation.T@state.hinge_axis
    if outcome == "exception":
        with pytest.raises(RuntimeError) as captured:
            policy._entry_full_reference_failure(state, raw, hinge, axis, state.obstacles, **options)
        assert captured.value is error
    else:
        reason = policy._entry_full_reference_failure(state, raw, hinge, axis, state.obstacles, **options)
        assert (reason is not None) == (outcome == "failure")
    assert receipt.context is None
    np.testing.assert_array_equal(robot.pose(policy.pull.frame).homogeneous, pose)
    assert policy.phase == "enter"


def test_fresh_c1_has_no_c0_receipt_and_rechecks_complete_and_nominal_guards(counted):
    execution, policy, state, _guards, checks, _basic = counted
    execution.step(state)
    assert len(checks) == 1
    history = references.fixtures.history(policy)
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt)
    retained.revalidate(execution, fresh)
    assert len(checks) == 3
    assert references.fixtures.history(policy) == history
    assert "transfer_nominal_guard_checks" not in execution.diagnostics
    assert "transfer_nominal_guard_reuses" not in execution.diagnostics
    assert not any("receipt" in name for name in vars(execution._prepared_command.policy))
