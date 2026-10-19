"""A worker may reuse only its unchanged, successful nominal subcheck.

Real RobotModel, timed playback and feedback use synthetic issued references;
these tests are not SDK application or physical tracking evidence.
"""

from copy import copy
from dataclasses import replace

import pytest
from tests.task import test_serial_execution_guard_receipt as fixtures

from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff, _NominalTransferGuardReceipt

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
    checks = []
    original = SerialDoorHandoff._transfer_nominal_failure

    def counted_nominal(active, *args):
        checks.append((args[0].copy(), args[1].copy(), dict(args[3])))
        return original(active, *args)

    monkeypatch.setattr(SerialDoorHandoff, "_transfer_nominal_failure", counted_nominal)
    return execution, policy, state, guards, checks


def test_real_full_rejection_zero_and_half_reuse_only_nominal_success(counted, entry_prepared, monkeypatch):
    execution, _policy, state, guards, checks = counted
    step = FeedbackJointTracker.step
    requested = fixtures.fixtures.full_target(entry_prepared, push_offset=.004)

    def request(tracker, _reference, *args, **kwargs):
        return step(tracker, requested, *args, **kwargs)

    monkeypatch.setattr(FeedbackJointTracker, "step", request)
    command = execution.step(state)
    assert command.phase == "enter" and not command.done
    assert len(guards) >= 3 and "entry_drive_geometry_step" in guards[0][3]
    assert guards[1][3] is None and guards[-1][3] is None
    assert len(checks) == 1  # The full-target owner performed the strict common check.
    assert execution.diagnostics["transfer_nominal_guard_checks"] == 0
    assert execution.diagnostics["transfer_nominal_guard_reuses"] == len(guards)
    assert not any("receipt" in name for name in vars(execution._prepared_command.policy))


@pytest.mark.parametrize("mutation", ["held", "scene", "helper", "parked", "bound_owner"])
def test_changed_nominal_inputs_or_components_require_revalidation(counted, monkeypatch, mutation):
    from fastsim_plugin_mission.task.motions import door_exit_routes

    execution, policy, state, guards, checks = counted
    step = FeedbackJointTracker.step

    def changed(tracker, *args, **kwargs):
        candidate = step(tracker, *args, **kwargs).copy()
        if mutation == "held":
            joint = execution.robot.model.joints[execution.robot.model.getJointId("grip")]
            candidate[joint.idx_q] += 1e-7
        elif mutation == "scene":
            state.obstacles[-1].pose.translation[0] += .001
        elif mutation == "helper":
            original = SerialDoorHandoff._transfer_nominal_failure

            def replacement(active, *inputs):
                return original(active, *inputs)

            monkeypatch.setattr(SerialDoorHandoff, "_transfer_nominal_failure", replacement)
        elif mutation == "parked":
            original = door_exit_routes.parked_tool_clear
            monkeypatch.setattr(door_exit_routes, "parked_tool_clear", lambda *a, **k: original(*a, **k))
        else:
            other = copy(policy.planner)
            monkeypatch.setattr(policy.planner, "validate_segment", other.validate_segment)
        assert kwargs["command_guard"](candidate.copy()) is None
        return candidate

    monkeypatch.setattr(FeedbackJointTracker, "step", changed)
    assert execution.step(state).phase == "enter"
    assert len(guards) == len(checks) == 2
    assert execution.diagnostics["transfer_nominal_guard_checks"] == 1
    assert execution.diagnostics["transfer_nominal_guard_reuses"] == 1


def direct_case(case):
    execution, policy, state, _, _ = case
    raw = execution.robot.configuration(state.positions)
    hinge = state.world_from_model.inverse()*state.hinge_pose
    axis = state.world_from_model.rotation.T@state.hinge_axis

    def check(receipt, context):
        return policy._transfer_command_failure(
            state, raw, raw, hinge, axis, state.obstacles, reference_q=raw, previous_command_q=raw,
            _nominal_receipt=receipt, _nominal_context=context,
        )

    return execution, policy, state, raw, check


@pytest.mark.parametrize("outcome", ["failure", "exception"])
def test_failed_or_raising_nominal_check_never_creates_receipt(entry_prepared, monkeypatch, outcome):
    execution, policy, _state, raw, check = direct_case(entry_prepared)
    execution.robot.update(raw)
    raw_pose = execution.robot.pose(policy.pull.frame).copy()
    receipt = _NominalTransferGuardReceipt()
    error = RuntimeError("nominal check failed")

    def refused(*_args):
        execution.robot.update(fixtures.fixtures.full_target(entry_prepared, push_offset=.003))
        if outcome == "exception":
            raise error
        return "nominal_blocked"

    monkeypatch.setattr(policy, "_transfer_nominal_failure", refused)
    if outcome == "exception":
        with pytest.raises(RuntimeError) as raised:
            check(receipt, lambda: ("same",))
        assert raised.value is error
    else:
        assert check(receipt, lambda: ("same",)) == "serial whole-body transfer reference rejected: nominal_blocked"
    assert receipt.context is None and receipt.checks == 1 and receipt.reuses == 0
    np.testing.assert_allclose(execution.robot.pose(policy.pull.frame).homogeneous, raw_pose.homogeneous)


def test_context_exception_clears_an_old_success_without_replacing_the_error(entry_prepared):
    execution, policy, _state, _raw, check = direct_case(entry_prepared)
    receipt = _NominalTransferGuardReceipt()
    assert check(receipt, lambda: ("same",)) is None and receipt.context is not None
    raw_pose = execution.robot.pose(policy.pull.frame).copy()
    error = RuntimeError("context became invalid")

    def invalid():
        raise error

    with pytest.raises(RuntimeError) as raised:
        check(receipt, invalid)
    assert raised.value is error and receipt.context is None
    assert receipt.checks == 1 and receipt.reuses == 0
    np.testing.assert_allclose(execution.robot.pose(policy.pull.frame).homogeneous, raw_pose.homogeneous)
    assert policy.phase == "enter"


def test_changed_context_during_nominal_success_does_not_certify_the_old_inputs(entry_prepared, monkeypatch):
    _execution, policy, _state, _raw, check = direct_case(entry_prepared)
    receipt = _NominalTransferGuardReceipt()
    version = []
    original = policy._transfer_nominal_failure

    def changed(*args):
        result = original(*args)
        version.append(True)
        return result

    monkeypatch.setattr(policy, "_transfer_nominal_failure", changed)
    assert check(receipt, lambda: (len(version),)) is None
    assert receipt.context is None and receipt.checks == 1 and receipt.reuses == 0


def test_fresh_c1_revalidates_and_clears_both_old_c0_counts(counted):
    execution, _policy, state, _guards, checks = counted
    execution.step(state)
    assert execution.diagnostics["transfer_nominal_guard_checks"] == 0
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt)
    fixtures.fixtures.fixtures.parking.retained.revalidate(execution, fresh)
    assert len(checks) == 3  # C1 independently rechecks both the full and nominal paths.
    assert "transfer_nominal_guard_checks" not in execution.diagnostics
    assert "transfer_nominal_guard_reuses" not in execution.diagnostics
