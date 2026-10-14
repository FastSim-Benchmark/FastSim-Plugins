"""Measured holding failures retain their own raw FK and captured world chart."""

import json
from copy import deepcopy
from dataclasses import replace

import pytest
from tests.task import test_serial_wholebody_withdrawal as fixtures
from tests.task.test_serial_carrier_command_safety import controller as _controller

from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
body_policy = fixtures.body_policy
controller = _controller


def holding_case(policy, observed, phase, kind="position", *, changed_chart=True):
    robot = policy.robot
    policy.phase = phase
    policy.wholebody_withdrawal_certified = True
    policy.carrier_positions.clear()
    root = (pin.SE3(pin.rpy.rpyToMatrix(.1, -.2, .3), np.array([.7, -.2, .1]))
            if changed_chart else observed.world_from_model.copy())
    state = replace(observed, timestamp=observed.timestamp+policy.config.dt, world_from_model=root)
    robot.update(robot.configuration(state.positions))
    policy.reference_world = root.copy()
    policy.hold = robot.pose(policy.pull.frame).copy()
    policy.waiting_world = root*robot.pose(policy.push.frame)
    frame = policy.push.frame if phase == "withdraw" else policy.pull.frame
    target = policy._steady_transfer_targets(state)[frame].copy()
    raw = dict(state.positions)
    if kind == "position":
        joint = robot.model.frames[robot.model.getFrameId(frame)].parentJoint
        raw[robot.model.names[joint]] += .003
    else:
        policy.config = replace(policy.config, alignment_tolerance_m=.1)
        raw["carrier_yaw"] += .011
    robot.update(robot.configuration(raw))
    actual = robot.pose(frame).copy()
    robot.update(robot.configuration(state.positions))
    policy._release_search_positions = raw
    return state, raw, frame, target, actual


@pytest.mark.parametrize("phase", ["withdraw", "enter"])
@pytest.mark.parametrize("kind", ["position", "rotation"])
def test_failed_hold_records_current_raw_fk_and_same_capture_world_target(body_policy, phase, kind):
    policy, observed, _ = body_policy
    state, raw, frame, target, actual = holding_case(policy, observed, phase, kind)
    original = dict(raw)
    with pytest.raises(RuntimeError, match=f"measured world hold exceeded tolerance: {frame}"):
        policy._check_measured_transfer_hold(state)
    failure = policy._measured_transfer_hold_failure
    assert failure == {
        "source": "measured_transfer_hold", "sim_time_s": state.timestamp, "frame": frame,
        "target_model_se3": target.homogeneous.tolist(),
        "target_world_se3": (state.world_from_model*target).homogeneous.tolist(),
        "actual_model_se3": actual.homogeneous.tolist(),
        "actual_world_se3": (state.world_from_model*actual).homogeneous.tolist(),
        "position_residual_m": float(np.linalg.norm(actual.translation-target.translation)),
        "rotation_residual_rad": float(np.linalg.norm(pin.log3(target.rotation.T@actual.rotation))),
        "position_residual_finite": True, "rotation_residual_finite": True,
        "position_limit_m": policy.config.alignment_tolerance_m,
        "rotation_limit_rad": policy.config.alignment_tolerance_rad,
    }
    assert raw == original
    saved = deepcopy(failure)
    state.world_from_model.translation[:] += .5
    policy.hold.translation[:] += .4
    policy.waiting_world.translation[:] += .3
    assert failure == saved
    robot_q = policy.robot.configuration(state.positions)
    poses = tuple(pose.homogeneous.copy() for pose in policy.robot.data.oMi)
    policy.robot.update(robot_q)
    assert all(np.array_equal(before, after.homogeneous)
               for before, after in zip(poses, policy.robot.data.oMi, strict=True))


@pytest.mark.parametrize("phase", ["pull", "enter"])
def test_skipped_or_successful_check_clears_previous_failure(body_policy, phase):
    policy, observed, _ = body_policy
    state, _, _, _, _ = holding_case(policy, observed, "enter")
    policy._measured_transfer_hold_failure = {"sim_time_s": -1., "frame": "obsolete"}
    policy.phase = phase
    policy._release_search_positions = state.positions
    policy._check_measured_transfer_hold(state)
    assert policy._measured_transfer_hold_failure is None


def test_new_update_clears_old_failure_even_when_capture_is_not_fresh(body_policy):
    policy, observed, _ = body_policy
    policy.last_time = observed.timestamp
    policy._measured_transfer_hold_failure = {"sim_time_s": -1.}
    with pytest.raises(ValueError, match="fresh measured states"):
        policy.update(observed, observed.secondary_goals[0], policy.robot.pose(policy.pull.frame),
                      observed.hinge_axis, observed.hinge_pose, .01)
    assert policy._measured_transfer_hold_failure is None


def test_nonfinite_error_metadata_is_nullable_without_changing_guard_rejection(body_policy, monkeypatch):
    policy, observed, _ = body_policy
    state, _, _, _, _ = holding_case(policy, observed, "enter")
    with monkeypatch.context() as isolated:
        isolated.setattr(np.linalg, "norm", lambda value: float("inf"))
        with pytest.raises(RuntimeError, match="measured world hold exceeded tolerance"):
            policy._check_measured_transfer_hold(state)
    failure = policy._measured_transfer_hold_failure
    assert failure["position_residual_m"] is failure["rotation_residual_rad"] is None
    assert failure["position_residual_finite"] is failure["rotation_residual_finite"] is False
    json.dumps(failure, allow_nan=False)


def test_execution_records_original_hold_failure_without_nominal_or_command_step(controller, monkeypatch):
    execution, policy, observed, calls, baseline, _ = controller
    state, raw, _, _, _ = holding_case(policy, observed, "enter", changed_chart=False)
    state = replace(state, positions=raw)
    # Keep the old captured target, and allow only the original policy path to
    # observe the new raw state. The failure occurs before numerical playback.
    policy.retreat_complete = True
    policy._release_search_positions = None
    previous = execution.command_q.copy()
    errors = []

    def update(*args, **kwargs):
        try:
            return SerialDoorHandoff.update(policy, *args, **kwargs)
        except RuntimeError as error:
            errors.append(error)
            raise

    monkeypatch.setattr(policy, "update", update)
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("holding failure must not solve"))
    monkeypatch.setattr(execution.solver, "reset", lambda **kwargs: pytest.fail("holding failure must not reset"))
    with pytest.raises(RuntimeError, match="measured world hold exceeded tolerance") as caught:
        execution.step(state)
    assert caught.value is errors[0] and execution.closed
    assert len(calls) == baseline and policy.planner.planning_runs == 0
    np.testing.assert_array_equal(execution.command_q, previous)
    evidence = execution._failed_preflight_diagnostics
    assert evidence["preflight_failed"] is False and evidence["serial_policy_failed"] is True
    hold = evidence["measured_transfer_hold_failure"]
    assert hold["sim_time_s"] == evidence["sim_time_s"] == state.timestamp
    assert evidence["raw_model_positions"] == raw
    assert policy._measured_transfer_hold_failure is None
    assert not any("nominal" in key or "previous" in key for key in evidence)
    saved = deepcopy(evidence)
    state.world_from_model.translation[:] += .1
    policy.hold.translation[:] += .1
    assert evidence == saved
    with pytest.raises(RuntimeError, match="closed"):
        execution.step(state)
    assert execution._failed_preflight_diagnostics is None


def test_recording_consumes_hold_evidence_and_never_copies_old_capture_metadata(controller):
    execution, policy, observed, _, _, _ = controller
    state, _, _, _, _ = holding_case(policy, observed, "enter")
    with pytest.raises(RuntimeError):
        policy._check_measured_transfer_hold(state)
    old = deepcopy(policy._measured_transfer_hold_failure)
    later = replace(state, timestamp=state.timestamp+execution.config.dt)
    policy._measured_transfer_hold_failure = old
    execution.diagnostics["measured_transfer_hold_failure"] = old
    execution._record_failed_preflight(
        later, later.positions, execution.robot.positions(execution.command_q),
        later.world_from_model.inverse()*later.hinge_pose,
        later.world_from_model.rotation.T@later.hinge_axis, execution.secondary_goal,
        RuntimeError("different policy failure"), .01, planned=False,
    )
    assert policy._measured_transfer_hold_failure is None
    assert "measured_transfer_hold_failure" not in execution._failed_preflight_diagnostics
