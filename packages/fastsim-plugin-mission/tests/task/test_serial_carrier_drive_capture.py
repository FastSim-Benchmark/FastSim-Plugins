"""New carrier holds retain a same-capture applied drive, not measured servo lag.

The controller and geometry are real. These supplied ACK references are synthetic
unit-test inputs; physical application is established separately by the Host.
"""

from dataclasses import replace

import pytest
from tests.task import test_serial_carrier_capture_admission as fixtures

from fastsim_plugin_mission.task.motions.door_execution import DoorRevalidationRequired

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
preparing = fixtures.preparing
pulling = fixtures.pulling


def test_physical_pull_without_a_fresh_applied_reference_cannot_capture_a_carrier(pulling, monkeypatch):
    execution, policy, observed, routes = pulling
    monkeypatch.delattr(policy, "update")
    before = policy.last_progress, policy.stage_started, policy.plan_attempts
    fresh = replace(observed, timestamp=observed.timestamp+policy.config.dt)
    fixtures.update((execution, policy, fresh, routes), applied=False)
    assert policy.phase == "pull" and not routes and not policy.carrier_positions
    assert policy.hold is None and policy.last_attempt_angle is None
    assert (policy.last_progress, policy.stage_started, policy.plan_attempts) == before


def test_same_capture_applied_drive_is_the_new_carrier_target(pulling, monkeypatch):
    execution, policy, observed, routes = pulling
    monkeypatch.delattr(policy, "update")
    execution._revalidate_after_planning = True
    fresh = replace(observed, timestamp=observed.timestamp+policy.config.dt)
    previous = {**fresh.positions, "carrier_x": fresh.positions["carrier_x"]+.0002,
                "carrier_yaw": fresh.positions["carrier_yaw"]+.0001}
    execution.command_q = execution.robot.configuration(previous)
    execution._capture_applied_command_reference(fresh, previous)
    assert not execution._requires_grasp_drive_reference()
    with pytest.raises(DoorRevalidationRequired):
        execution.step(fresh)
    assert policy.phase == "settle" and len(routes) == 1
    assert policy.carrier_positions == {name: previous[name] for name in policy.carrier_positions}
    assert policy.carrier_positions["carrier_x"] != fresh.positions["carrier_x"]
    assert policy._release_search_positions == fresh.positions
    assert policy._carrier_capture_admission is None and policy._grasp_drive_pause_admission is None
    np.testing.assert_array_equal(execution.command_q, execution.robot.configuration(previous))
    assert execution._applied_grasp_drive_reference is None


def test_the_measured_carrier_drift_anchor_does_not_move_with_the_drive_offset(pulling, monkeypatch):
    execution, policy, observed, _ = pulling
    monkeypatch.delattr(policy, "update")
    execution._revalidate_after_planning = True
    fresh = replace(observed, timestamp=observed.timestamp+policy.config.dt)
    tolerance = policy.config.alignment_tolerance_m
    previous = {**fresh.positions, "carrier_x": fresh.positions["carrier_x"]+.5*tolerance}
    execution.command_q = execution.robot.configuration(previous)
    execution._capture_applied_command_reference(fresh, previous)
    with pytest.raises(DoorRevalidationRequired):
        execution.step(fresh)
    assert policy.carrier_positions["carrier_x"] == previous["carrier_x"]
    changed = replace(fresh, positions={**fresh.positions, "carrier_x": fresh.positions["carrier_x"]+1.2*tolerance})
    with pytest.raises(RuntimeError, match="shared carrier drift"):
        policy._check_carrier(changed)


@pytest.mark.parametrize("sign", [-1., 1.])
def test_an_illegal_applied_carrier_is_not_repaired_by_a_legal_measurement(pulling, monkeypatch, sign):
    execution, policy, observed, routes = pulling
    monkeypatch.delattr(policy, "update")
    joint = execution.robot.model.joints[execution.robot.model.getJointId("carrier_yaw")]
    bound = observed.positions["carrier_yaw"]+sign*.0001
    limits = execution.robot.model.upperPositionLimit if sign > 0 else execution.robot.model.lowerPositionLimit
    limits[joint.idx_q] = bound
    fresh = replace(observed, timestamp=observed.timestamp+policy.config.dt)
    previous = {**fresh.positions, "carrier_yaw": bound+sign*.0001}
    execution.command_q = execution.robot.configuration(previous)
    execution._capture_applied_command_reference(fresh, previous)
    with pytest.raises(RuntimeError, match="carrier applied reference rejected"):
        execution.step(fresh)
    assert not routes and policy.phase == "pull" and not policy.carrier_positions
    assert policy._carrier_capture_admission is None and policy.last_attempt_angle is None
    np.testing.assert_array_equal(execution.command_q, execution.robot.configuration(previous))


@pytest.mark.parametrize("changed", ["timestamp", "root", "command"])
def test_fresh_carrier_admission_does_not_accept_a_changed_capture_or_command(pulling, monkeypatch, changed):
    execution, policy, observed, routes = pulling
    monkeypatch.delattr(policy, "update")
    fresh = replace(observed, timestamp=observed.timestamp+policy.config.dt)
    execution._capture_applied_command_reference(fresh, execution.robot.positions(execution.command_q))
    if changed == "timestamp":
        fresh = replace(fresh, timestamp=fresh.timestamp+policy.config.dt)
    elif changed == "root":
        root = fresh.world_from_model.copy()
        root.translation[0] += .0001
        fresh = replace(fresh, world_from_model=root)
    else:
        execution.command_q = execution.robot.configuration({**fresh.positions, "carrier_x": .0001})
    with pytest.raises(RuntimeError, match="same-capture applied drive reference"):
        execution.step(fresh)
    assert not routes and policy.phase == "pull" and not policy.carrier_positions
    assert policy._carrier_capture_admission is None


def test_carrier_permission_is_bound_to_this_policy_capture_issued_map_and_command(pulling, monkeypatch):
    execution, policy, observed, routes = pulling
    monkeypatch.delattr(policy, "update")
    execution._revalidate_after_planning = True
    fresh = replace(observed, timestamp=observed.timestamp+policy.config.dt)
    execution._capture_applied_command_reference(fresh, execution.robot.positions(execution.command_q))
    original = policy._carrier_capture_positions
    callbacks = []

    def inspect(captured):
        callback = policy._carrier_capture_admission
        callbacks.append(callback)
        assert callback is not None and callback(captured)
        assert policy._grasp_drive_pause_admission is None
        assert not callback(replace(captured, timestamp=captured.timestamp+policy.config.dt))
        root = captured.world_from_model.copy()
        root.translation[0] += .0001
        assert not callback(replace(captured, world_from_model=root))
        issued = dict(policy._issued_positions)
        policy._issued_positions["carrier_x"] += .0001
        assert not callback(captured)
        policy._issued_positions = issued
        command = execution.command_q.copy()
        execution.command_q = execution.robot.configuration({**issued, "carrier_x": issued["carrier_x"]+.0001})
        assert not callback(captured)
        execution.command_q = command
        execution.handoff = object()
        assert not callback(captured)
        execution.handoff = policy
        return original(captured)

    monkeypatch.setattr(policy, "_carrier_capture_positions", inspect)
    with pytest.raises(DoorRevalidationRequired):
        execution.step(fresh)
    assert len(callbacks) == len(routes) == 1
    assert not callbacks[0](fresh)
    assert policy._carrier_capture_admission is None and policy._grasp_drive_pause_admission is None


def test_fresh_independent_coordinates_do_not_authorize_an_unowned_carrier(pulling, monkeypatch):
    execution, policy, observed, routes = pulling
    monkeypatch.delattr(policy, "update")
    policy._owned_joint_ids = tuple(name for name in policy._owned_joint_ids if name != "carrier_x")
    fresh = replace(observed, timestamp=observed.timestamp+policy.config.dt)
    execution._capture_applied_command_reference(fresh, execution.robot.positions(execution.command_q))
    with pytest.raises(RuntimeError, match="SDK owned axes"):
        execution.step(fresh)
    assert not routes and not policy.carrier_positions and policy.hold is None


def test_a_physical_carrier_cannot_fall_back_from_a_missing_measured_anchor(pulling):
    _, policy, observed, _ = pulling
    policy.carrier_positions = {"carrier_x": observed.positions["carrier_x"]}
    with pytest.raises(RuntimeError, match="measured capture anchor"):
        policy._check_carrier(observed)
    policy._release_drive_preparation_enabled = False
    policy._check_carrier(observed)  # The original nonphysical target semantics remain explicit.


def test_a_settle_capture_has_no_permission_to_create_a_new_pull_carrier(preparing, monkeypatch):
    execution, policy, observed = preparing
    fresh = replace(observed, timestamp=observed.timestamp+policy.config.dt)
    execution._capture_applied_command_reference(fresh, execution.robot.positions(execution.command_q))
    before = execution.command_q.copy(), policy.last_progress

    class ScopeObserved(Exception):
        pass

    def inspect(*args, **kwargs):
        assert policy._carrier_capture_admission is None
        assert policy._grasp_drive_pause_admission is not None
        raise ScopeObserved

    monkeypatch.setattr(policy, "update", inspect)
    with pytest.raises(ScopeObserved):
        execution.step(fresh)
    assert policy._carrier_capture_admission is None and policy._grasp_drive_pause_admission is None
    assert execution._applied_grasp_drive_reference is None
    assert policy.last_progress == before[1]
    np.testing.assert_array_equal(execution.command_q, before[0])
