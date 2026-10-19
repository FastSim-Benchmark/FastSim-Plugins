"""A fresh C1 worker owns only its successful identical nominal subcheck.

Real geometric code is counted with Python profiling, without replacing a
checker. Synthetic applied references are not physical SDK evidence.
"""

import sys
from contextlib import contextmanager
from dataclasses import replace
from types import MappingProxyType

import pytest
from tests.task import test_serial_reference_window as fixtures

from fastsim_plugin_mission.task.motions import cartesian_frame_plan
from fastsim_plugin_mission.task.motions.bounded_frame_plan import FramePlanResult
from fastsim_plugin_mission.task.motions.serial_handoff import _BASIC_SERIAL_FUNCTIONS, SerialDoorHandoff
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


@pytest.fixture(params=[6, 7], ids=["six_frames", "60hz_seven_frames"])
def windowed(entering, monkeypatch, request):
    execution, policy, state, calls = entering
    if request.param == 7:
        execution.config = replace(execution.config, dt=.1)
        policy.config = policy.planner.config = execution.config
    duration = execution.config.dt
    started = execution.started_at
    execution.started_at = None
    execution._enable_entry_command_transactions()
    execution._enable_reference_windows(frame_period_s=(1/60 if request.param == 7 else duration/5),
                                        max_window_s=duration)
    execution.started_at = started
    raw = execution.robot.configuration(state.positions)
    goal = policy.transfer_path.configurations[-1].copy()
    plan = FramePlanResult(True, "succeeded", (raw, goal), 1, 0., 0., 1, 0., 0)
    path = TimedJointPath(execution.robot, plan, execution._transfer_limits, execution.config)
    policy.transfer_path = path
    path.configurations = (raw.copy(), goal)
    path.sample_count, path.index = 1, 0
    path._current_q, path._full_reference_q = raw.copy(), None
    path._reference_period_s = path._dt = duration
    monkeypatch.setattr(SerialDoorHandoff, "_transfer_command_failure",
                        dict(_BASIC_SERIAL_FUNCTIONS)["_transfer_command_failure"])
    return execution, policy, state, calls


@pytest.fixture
def bound_window(windowed):
    execution, policy, state, _ = windowed
    motion = replace(execution.motion, free_joints=tuple(name for name in execution.motion.free_joints
                                                        if name != "carrier_yaw"))
    execution.motion = policy.motion = motion
    config = replace(execution.config, held_joints=("carrier_yaw",))
    execution.config = policy.config = policy.planner.config = config
    captured = {"carrier_yaw": state.positions["carrier_yaw"]}
    execution._held_positions.update(captured)
    policy.held_positions.update(captured)
    # Establish the production binder/resolver before any window C0. The
    # inherited fixture has already isolated startup; it supplies no SDK ACK.
    started = execution.started_at, policy.started
    execution.started_at = policy.started = None
    execution._bind_owned_captured_holds(
        owned_joint_ids=tuple(name for name in execution.robot.independent if name != "grip"),
        captured_hold_positions=captured,
    )
    execution._resolve_owned_captured_holds(state.positions)
    execution.started_at, policy.started = started
    assert execution._owned_captured_hold_positions == captured
    assert execution._owned_hold_basic_authority()
    return windowed


@contextmanager
def original_calls(*, on_nominal_return=None, receipts=None):
    names = ("_transfer_nominal_failure", "_transfer_command_failure")
    functions = {getattr(SerialDoorHandoff, name).__code__: name for name in names}
    counts = dict.fromkeys(names, 0)
    counts["independent_full_nominal"] = 0
    window_code = SerialDoorHandoff._reference_window_failure.__code__
    previous = sys.getprofile()

    def profile(frame, event, arg):
        if event == "call" and frame.f_code is window_code and receipts is not None:
            receipts.append(frame.f_locals.get("_nominal_receipt"))
        if event == "call" and frame.f_code in functions:
            parent = frame.f_back
            while parent is not None and parent.f_code is not window_code:
                parent = parent.f_back
            if functions[frame.f_code] == "_transfer_nominal_failure" and parent is None:
                counts["independent_full_nominal"] += 1
            else:
                counts[functions[frame.f_code]] += 1
        if (event == "return" and on_nominal_return is not None and arg is None
                and frame.f_code in functions and functions[frame.f_code] == "_transfer_nominal_failure"):
            parent = frame.f_back
            while parent is not None and parent.f_code is not window_code:
                parent = parent.f_back
            if parent is not None:
                on_nominal_return(frame)
        if previous is not None:
            previous(frame, event, arg)

    sys.setprofile(profile)
    try:
        yield counts
    finally:
        sys.setprofile(previous)


@pytest.mark.parametrize("phase", ["withdraw", "enter"])
@pytest.mark.parametrize("enabled", [False, True], ids=["original_checks", "local_receipt"])
def test_only_identical_nominal_work_is_reused_and_every_new_c1_starts_cold(windowed, monkeypatch, phase, enabled):
    execution, policy, state, _ = windowed
    monkeypatch.setattr(SerialDoorHandoff, "_transfer_command_failure",
                        dict(_BASIC_SERIAL_FUNCTIONS)["_transfer_command_failure"])
    policy.phase, policy.withdrawal_strategy, policy.retreat_complete = phase, "whole_body", False
    command = execution.step(state)
    frame_count = len(command.reference_window.frames)
    assert frame_count in (6, 7)
    if frame_count == 7:
        assert command.reference_window.frames[-1].time_from_start_s == .1
        assert command.reference_window.frames[1].time_from_start_s == pytest.approx(1/60)
    if not enabled:
        monkeypatch.setattr(execution, "_c1_nominal_guard_inputs", lambda *args: None)
    history = policy.transfer_path.index, policy.last_progress, execution._transfer_tracker.command_q.copy()
    for offset in (execution.config.dt, 2*execution.config.dt):
        with original_calls() as calls:
            result = fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+offset))
        assert result.reference_window is not None
        assert calls["_transfer_nominal_failure"] == (1 if enabled else frame_count)
        assert calls["independent_full_nominal"] == 1
        assert calls["_transfer_command_failure"] == frame_count
        assert policy.transfer_path.index == history[0] and policy.last_progress == history[1]
        np.testing.assert_array_equal(execution._transfer_tracker.command_q, history[2])


@pytest.mark.parametrize("unknown", ["cartesian", "native_inputs", "policy_callback", "policy_tuple", "policy_map",
                                      "receipt_alias"])
def test_unknown_implementation_or_copied_hold_binding_keeps_all_original_checks(windowed, monkeypatch, unknown):
    from fastsim_plugin_mission.task.motions import bounded_frame_plan, door_execution

    execution, _policy, state, _ = windowed
    command = execution.step(state)
    frozen = execution._prepared_command.policy
    if unknown == "cartesian":
        original = cartesian_frame_plan.validate_cartesian_path
        monkeypatch.setattr(cartesian_frame_plan, "validate_cartesian_path", lambda *a, **k: original(*a, **k))
    elif unknown == "native_inputs":
        original = bounded_frame_plan._BasicSegmentScope._inputs
        monkeypatch.setattr(bounded_frame_plan._BasicSegmentScope, "_inputs", lambda active: original(active))
    elif unknown == "receipt_alias":
        class UnknownReceipt:
            def __init__(self):
                pytest.fail("unknown receipt constructor must never run")
        monkeypatch.setattr(door_execution, "_NominalTransferGuardReceipt", UnknownReceipt)
    elif unknown == "policy_callback":
        frozen._owned_captured_hold_positions = MappingProxyType({"grip": state.positions["grip"]})
        frozen._owned_hold_canonicalizer = lambda positions: dict(positions)
    elif unknown == "policy_tuple":
        frozen._owned_joint_ids = tuple(execution.robot.independent)
    else:
        frozen._owned_captured_hold_positions = {}
    with original_calls() as calls:
        result = fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert result.reference_window is not None
    assert calls["_transfer_nominal_failure"] == len(command.reference_window.frames)
    assert calls["_transfer_command_failure"] == len(command.reference_window.frames)


@pytest.mark.parametrize("binding", ["original", "callback", "mapping", "tuple_subclass", "float_subclass"])
def test_bound_scalar_ownership_is_checked_on_the_fresh_copy(bound_window, binding):
    execution, _, state, _ = bound_window
    command = execution.step(state)
    frozen = execution._prepared_command.policy
    assert frozen._owned_captured_hold_positions["carrier_yaw"] == state.positions["carrier_yaw"]
    if binding == "callback":
        original = frozen._owned_hold_canonicalizer
        frozen._owned_hold_canonicalizer = lambda positions: original(positions)
    elif binding == "mapping":
        frozen._owned_captured_hold_positions = dict(frozen._owned_captured_hold_positions)
    elif binding == "tuple_subclass":
        class TupleSubclass(tuple):
            pass
        frozen._owned_joint_ids = TupleSubclass(frozen._owned_joint_ids)
    elif binding == "float_subclass":
        class FloatSubclass(float):
            pass
        frozen._owned_captured_hold_positions = MappingProxyType({
            name: FloatSubclass(value) for name, value in frozen._owned_captured_hold_positions.items()
        })
    receipts = []
    with original_calls(receipts=receipts) as calls:
        result = fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert result.positions["carrier_yaw"] == state.positions["carrier_yaw"]
    assert calls["_transfer_nominal_failure"] == (1 if binding == "original" else len(command.reference_window.frames))
    assert calls["_transfer_command_failure"] == len(command.reference_window.frames)
    assert receipts[0].context is None


@pytest.mark.parametrize("slot", ["context", "checks", "reuses"])
def test_replaced_receipt_slot_never_constructs_an_unknown_protocol(windowed, monkeypatch, slot):
    from fastsim_plugin_mission.task.motions.serial_handoff import _NominalTransferGuardReceipt

    execution, _, state, _ = windowed
    command = execution.step(state)

    def unexpected(*args):
        pytest.fail("a changed receipt slot must disable construction and reuse")

    monkeypatch.setattr(_NominalTransferGuardReceipt, slot, property(unexpected, unexpected))
    receipts = []
    with original_calls(receipts=receipts) as calls:
        fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert receipts == [None]
    assert calls["_transfer_nominal_failure"] == len(command.reference_window.frames)
    assert calls["_transfer_command_failure"] == len(command.reference_window.frames)


def test_fresh_context_reads_the_prepared_copy_instead_of_mutated_live_policy(windowed):
    execution, policy, state, _ = windowed
    execution.step(state)
    frozen = execution._prepared_command.policy
    assert frozen is not policy
    policy.hold.translation[0] += .01
    policy.held_positions["grip"] = state.positions["grip"]+.001
    with original_calls() as calls:
        result = fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert result.reference_window is not None and calls["_transfer_nominal_failure"] == 1


def test_full_reference_refusal_still_precedes_any_window_receipt(windowed):
    execution, policy, state, _ = windowed
    execution.step(state)
    frozen = execution._prepared_command.policy
    bad = execution.robot.positions(frozen._entry_full_reference_q)
    name = execution.robot.model.names[execution.robot.model.frames[execution.robot.model.getFrameId(policy.pull.frame)]
                                     .parentJoint]
    bad[name] += .003
    frozen._entry_full_reference_q = execution.robot.configuration(bad)
    with original_calls() as calls, pytest.raises(RuntimeError, match="entry full reference rejected"):
        fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert calls["_transfer_nominal_failure"] == 0 and calls["_transfer_command_failure"] == 0


@pytest.mark.parametrize("mutation", ["scene", "limits", "config", "held"])
def test_a_changed_fresh_context_cannot_publish_or_reuse_the_earlier_nominal_proof(windowed, mutation):
    execution, _, state, _ = windowed
    command = execution.step(state)
    changed = []

    def alter(frame):
        if changed:
            return
        changed.append(True)
        active = frame.f_locals["self"]
        if mutation == "scene":
            frame.f_locals["obstacles"][0].pose.translation[0] += 1e-7
        elif mutation == "limits":
            execution.robot.model.upperPositionLimit[0] += 1e-6
        elif mutation == "config":
            active.planner.config = replace(active.planner.config, safe_distance=active.config.safe_distance+1e-8)
        else:
            active.held_positions["grip"] = state.positions["grip"]

    receipts = []
    with original_calls(on_nominal_return=alter, receipts=receipts) as calls:
        fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert changed and calls["_transfer_nominal_failure"] == 2
    assert calls["_transfer_command_failure"] == len(command.reference_window.frames)
    assert len(receipts) == 1 and receipts[0].context is None


def test_unknown_authority_is_not_called_and_the_next_c1_starts_cold(windowed, monkeypatch):
    from fastsim_plugin_mission.task.motions import bounded_frame_plan

    execution, _, state, _ = windowed
    execution.step(state)
    original = bounded_frame_plan._BasicSegmentScope._inputs
    invocations = []

    def fail(active):
        invocations.append(True)
        raise ValueError("unavailable exact authority")

    # Replacement authority is never trusted or called; original validation
    # therefore remains the complete safe path rather than fabricating a proof.
    monkeypatch.setattr(bounded_frame_plan._BasicSegmentScope, "_inputs", fail)
    receipts = []
    with original_calls(receipts=receipts) as calls:
        result = fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert not invocations and calls["_transfer_nominal_failure"] == len(result.reference_window.frames)
    assert receipts[0].context is None
    monkeypatch.setattr(bounded_frame_plan._BasicSegmentScope, "_inputs", original)
    with original_calls() as calls:
        fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+2*execution.config.dt))
    assert calls["_transfer_nominal_failure"] == 1


@pytest.mark.parametrize("namespace", ["cartesian", "native_inputs"])
def test_function_identity_change_after_a_real_pass_cannot_preserve_that_proof(windowed, monkeypatch, namespace):
    from fastsim_plugin_mission.task.motions import bounded_frame_plan

    execution, _, state, _ = windowed
    command = execution.step(state)
    changed = []

    def alter(_frame):
        if changed:
            return
        changed.append(True)
        if namespace == "cartesian":
            original = cartesian_frame_plan.validate_cartesian_path
            monkeypatch.setattr(cartesian_frame_plan, "validate_cartesian_path", lambda *a, **k: original(*a, **k))
        else:
            original = bounded_frame_plan._BasicSegmentScope._inputs
            monkeypatch.setattr(bounded_frame_plan._BasicSegmentScope, "_inputs", lambda scope: original(scope))

    receipts = []
    with original_calls(on_nominal_return=alter, receipts=receipts) as calls:
        fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert changed and calls["_transfer_nominal_failure"] == len(command.reference_window.frames)
    assert calls["_transfer_command_failure"] == len(command.reference_window.frames)
    assert receipts[0].context is None


def test_later_frame_scene_failure_still_rejects_and_destroys_the_local_receipt(windowed):
    execution, policy, state, _ = windowed
    execution.step(state)
    receipts = []
    changed = []

    def move_obstacle(frame):
        if not changed:
            changed.append(True)
            frame.f_locals["obstacles"][0].pose.translation[:] = execution.robot.pose(policy.push.frame).translation

    with original_calls(on_nominal_return=move_obstacle, receipts=receipts), pytest.raises(RuntimeError):
        fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert receipts and receipts[0].context is None and execution._prepared_command is None
