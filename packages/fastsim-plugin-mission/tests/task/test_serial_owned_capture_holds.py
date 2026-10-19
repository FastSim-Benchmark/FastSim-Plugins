"""Captured holds outrank dynamic carrier references only on SDK-owned axes."""

from copy import copy
from dataclasses import replace
from types import MappingProxyType, SimpleNamespace

import pytest
from tests.task import test_serial_grasp_drive_preparation as fixtures
from tests.task import test_serial_nominal_reference_limits as numerical_fixtures

from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff

scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
preparing = fixtures.preparing
numerical = numerical_fixtures.numerical


def bind_before_start(policy, owned, holds, **kwargs):
    started = policy.started
    policy.started = None  # Isolate the pre-Motion configuration contract.
    try:
        policy._bind_owned_captured_holds(owned_joint_ids=owned, captured_hold_positions=holds, **kwargs)
    finally:
        policy.started = started


def held_carrier(case, configured):
    execution, policy, observed = case
    name = "carrier_yaw"
    if configured:
        policy.config = replace(policy.config, held_joints=(*policy.config.held_joints, name))
    else:
        policy.motion = replace(policy.motion, free_joints=tuple(n for n in policy.motion.free_joints if n != name))
    policy.held_positions[name] = observed.positions[name]
    owned = tuple(n for n in execution.robot.independent if n in policy.motion.free_joints or n == name)
    bind_before_start(policy, owned, {name: observed.positions[name], "grip": observed.positions["grip"]})
    return execution, policy, observed, name


@pytest.mark.parametrize("configured", [False, True], ids=["omitted_hold_current", "configured_lock"])
@pytest.mark.parametrize("phase", ["pull", "settle", "release", "withdraw", "enter", "push"])
def test_owned_hold_is_literal_while_raw_and_unowned_geometry_remain_fresh(preparing, configured, phase):
    _, policy, observed, name = held_carrier(preparing, configured)
    policy.phase = phase
    measured = {**observed.positions, name: observed.positions[name]+7.8e-6, "grip": .001}
    original = dict(measured)
    state = replace(observed, positions=measured)
    body = policy._body_holds(measured)
    transfer = policy._transfer_holds(state)
    assert body[name] == transfer[name] == observed.positions[name] != measured[name]
    assert body["grip"] == measured["grip"]
    assert measured == original and name in policy.carrier_joints
    assert policy._owned_captured_hold_positions == {name: observed.positions[name]}
    with pytest.raises(TypeError):
        policy._owned_captured_hold_positions[name] = 0.
    frozen = copy(policy)
    assert frozen._owned_captured_hold_positions is policy._owned_captured_hold_positions


def test_unowned_torque_axis_and_jaw_do_not_inherit_a_capture_lock(preparing):
    execution, policy, observed = preparing
    name = "left_x"
    policy.motion = replace(policy.motion, free_joints=tuple(n for n in policy.motion.free_joints if n != name))
    policy.held_positions[name] = observed.positions[name]
    owned = tuple(n for n in execution.robot.independent if n != name)
    bind_before_start(policy, owned, {name: observed.positions[name], "grip": 0.})
    measured = {**observed.positions, name: observed.positions[name]+.001, "grip": .001}
    held = policy._body_holds(measured)
    assert held[name] == measured[name] and held["grip"] == measured["grip"]
    assert not policy._owned_captured_hold_positions


@pytest.mark.parametrize("configured", [False, True], ids=["omitted_hold_current", "configured_lock"])
def test_pull_to_settle_does_not_recapture_a_held_shared_axis(preparing, monkeypatch, configured):
    execution, policy, observed, name = held_carrier(preparing, configured)
    policy.phase = "pull"
    policy.direction = 1 if policy.motion.door.target_angle_rad >= observed.measured_angle else -1
    policy.progress_angle = observed.measured_angle
    policy.last_attempt_angle = policy.last_time = None
    state = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions={**observed.positions, name: observed.positions[name]+7.8e-6})
    execution.robot.update(execution.robot.configuration(state.positions))
    current = execution.robot.pose(policy.pull.frame).copy()
    monkeypatch.setattr(policy, "_clear_entry_routes", lambda *args: ((current,),))
    root = state.world_from_model
    # Explicit synthetic same-capture ACK authority for this direct-policy test.
    policy._carrier_capture_admission = lambda captured: (
        captured.timestamp == state.timestamp
        and fixtures.np.array_equal(captured.world_from_model.homogeneous, root.homogeneous)
        and policy._issued_positions == observed.positions
    )
    try:
        policy._update(state, state.secondary_goals[0], current, root.rotation.T@state.hinge_axis,
                       root.inverse()*state.hinge_pose, policy.motion.door.target_angle_rad-state.measured_angle,
                       measured_positions=state.positions, issued_positions=observed.positions)
    finally:
        policy._carrier_capture_admission = None
    assert policy.phase == "settle" and name in policy.carrier_joints
    assert name not in policy.carrier_positions
    assert policy._body_holds(state.positions)[name] == observed.positions[name]
    assert "carrier_x" in policy.carrier_positions
    assert policy.carrier_positions["carrier_x"] == state.positions["carrier_x"]


def test_owned_hold_uses_the_explicit_fresh_chart_canonicalizer(preparing):
    execution, policy, observed = preparing
    name = "carrier_yaw"
    policy.held_positions[name] = observed.positions[name]
    owned = tuple(n for n in execution.robot.independent if n in policy.motion.free_joints or n == name)
    offset = [.1]
    inputs = []

    def canonical(positions):
        inputs.append(dict(positions))
        positions[name] = observed.positions[name]+offset[0]
        return positions

    bind_before_start(policy, owned, {name: observed.positions[name]}, canonicalize_positions=canonical)
    raw = dict(observed.positions)
    assert policy._body_holds(raw)[name] == observed.positions[name]+.1
    offset[0] = -.1
    assert policy._transfer_holds(replace(observed, positions=raw))[name] == observed.positions[name]-.1
    assert raw == observed.positions and inputs == [observed.positions, observed.positions]


def test_a_continuous_owned_yaw_alone_still_uses_the_fresh_chart_canonicalizer(numerical):
    policy = SerialDoorHandoff.__new__(SerialDoorHandoff)
    policy.robot = numerical.robot
    policy.started = policy._owned_joint_ids = None
    policy._owned_captured_hold_positions = MappingProxyType({})
    policy.motion = SimpleNamespace(free_joints=("arm_axis",))
    policy.pull = policy.push = SimpleNamespace(open_joints={})
    captured = {"continuous": 3.1415}
    calls = []

    def canonical(positions):
        calls.append(dict(positions))
        return {**positions, "continuous": -3.1414}

    policy._bind_owned_captured_holds(owned_joint_ids=("arm_axis", "continuous"),
                                     captured_hold_positions=captured, canonicalize_positions=canonical)
    raw = {"arm_axis": 0., "continuous": 3.1416, "passive": .01}
    assert policy._owned_hold_positions(raw)["continuous"] == -3.1414
    assert calls == [raw] and policy._owned_captured_hold_positions == captured
    assert raw["continuous"] == 3.1416


@pytest.mark.parametrize("invalid", ["duplicate", "unknown", "missing_free", "nonfinite", "late", "repeat"])
def test_owned_scope_rejects_invalid_or_rebound_authority(preparing, invalid):
    execution, policy, observed = preparing
    owned = tuple(n for n in execution.robot.independent if n in policy.motion.free_joints)
    holds = {"carrier_yaw": observed.positions["carrier_yaw"]}
    if invalid == "duplicate":
        owned = (*owned, owned[0])
    elif invalid == "unknown":
        owned = (*owned, "missing")
    elif invalid == "missing_free":
        owned = owned[:-1]
    elif invalid == "nonfinite":
        holds["carrier_yaw"] = float("nan")
    elif invalid == "late":
        with pytest.raises(RuntimeError, match="before the serial Motion"):
            policy._bind_owned_captured_holds(owned_joint_ids=owned, captured_hold_positions=holds)
        return
    elif invalid == "repeat":
        bind_before_start(policy, owned, holds)
        with pytest.raises(RuntimeError, match="bound once"):
            bind_before_start(policy, owned, holds)
        return
    with pytest.raises(ValueError):
        bind_before_start(policy, owned, holds)
    assert policy._owned_joint_ids is None and not policy._owned_captured_hold_positions
