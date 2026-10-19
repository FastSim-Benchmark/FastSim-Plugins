"""Held quiet recaptures retain an applied reference without another QP step.

The successful preflight flags and prior ACK are explicit unit-test facts. Fresh
geometry, world holds, current-capture admission and Execution dispatch are real.
"""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim_wholebody_qp import Obstacle
from tests.task import test_serial_grasp_drive_preparation as fixtures
from tests.task import test_serial_grasp_limit_recovery as limit_fixtures

from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff, _SerialDoorQuietPause

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
preparing = fixtures.preparing


def certified_settle(preparing, monkeypatch):
    execution, policy, state = preparing
    monkeypatch.setattr(policy, "update", SerialDoorHandoff.update.__get__(policy))
    policy.direction = 1 if policy.motion.door.target_angle_rad >= state.measured_angle else -1
    policy.progress_angle = state.measured_angle
    policy.inside_path_clear = True
    policy.certificate = SimpleNamespace(success=True)
    policy.entry_transfer_path = SimpleNamespace(sample_count=1)
    policy.certified_angle = state.measured_angle
    return execution, policy, state


def capture(preparing, timestamp, *, speed=0., positions=None):
    execution, policy, original = preparing
    panel = replace(original.obstacles[0], angular_velocity=original.hinge_axis*speed)
    state = replace(original, timestamp=timestamp, positions=original.positions if positions is None else positions,
                    obstacles=(panel, *original.obstacles[1:]))
    execution._capture_applied_command_reference(state, policy._issued_positions)
    execution.robot.update(execution.robot.configuration(state.positions))
    return state


def policy_update(policy, state):
    root = state.world_from_model
    return policy.update(
        state, state.secondary_goals[0], policy.robot.pose(policy.pull.frame),
        root.rotation.T@state.hinge_axis, root.inverse()*state.hinge_pose, .01,
        measured_positions=state.positions, issued_positions=policy._issued_positions,
    )


def test_post_preflight_quiet_loss_pauses_before_a_new_qp_or_command(preparing, monkeypatch):
    execution, policy, original = certified_settle(preparing, monkeypatch)
    prior = execution.command_q.copy(), policy.stage_started, policy.last_progress
    anchor = policy.hold.homogeneous.copy()
    carriers = dict(policy.carrier_positions)
    state = capture(preparing, original.timestamp+execution.config.dt, speed=.5)
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("held quiet must not solve QP"))
    with pytest.raises(_SerialDoorQuietPause) as paused:
        execution.step(state)
    assert paused.value.phase == "settle" and paused.value.timestamp == state.timestamp
    assert paused.value.phase_deadline_s == prior[2]+max(5., 100*execution.config.dt)
    assert policy.phase == "settle" and not policy.grasp_drive_ready and not policy.release_targets
    assert policy._grasp_drive_held_quiet_waiting and not policy._grasp_drive_preparing
    assert policy._grasp_drive_window.samples == 1 and policy.release._started is None
    assert not policy.door_stationary
    assert policy.carrier_positions == carriers and (policy.stage_started, policy.last_progress) == prior[1:]
    assert policy._grasp_drive_pause_admission is None
    assert execution.diagnostics["grasp_drive_held_quiet_waiting"]
    assert execution.diagnostics["grasp_drive_bias_observed_sim_time_s"] == state.timestamp
    np.testing.assert_array_equal(policy.hold.homogeneous, anchor)
    np.testing.assert_array_equal(execution.command_q, prior[0])
    fixtures.assert_raw_fk(execution, state)


def test_recovered_quiet_uses_real_history_but_keeps_sample_and_span_minima(preparing, monkeypatch):
    execution, policy, original = certified_settle(preparing, monkeypatch)
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("waiting cannot solve"))
    initial = capture(preparing, original.timestamp+execution.config.dt, speed=.5)
    with pytest.raises(_SerialDoorQuietPause):
        execution.step(initial)
    start = initial.timestamp+execution.config.dt
    span = max(.2, 2*execution.config.dt)
    state = capture(preparing, start)
    with pytest.raises(_SerialDoorQuietPause):
        execution.step(state)
    assert policy.door_quiet and not policy.door_stationary and policy._grasp_drive_window.samples == 2
    state = capture(preparing, start+execution.config.dt)
    with pytest.raises(_SerialDoorQuietPause):
        execution.step(state)
    assert policy._grasp_drive_held_quiet_waiting and not policy.grasp_drive_ready
    assert policy._grasp_drive_window.samples == 3
    assert execution.diagnostics["grasp_drive_window_samples"] == 3
    assert execution.diagnostics["grasp_drive_ready_observed_sim_time_s"] == state.timestamp
    assert policy._grasp_drive_pause_admission is None

    class ReadyObserved(Exception):
        pass

    def begin_release(state):
        assert state.timestamp == initial.timestamp+span
        raise ReadyObserved

    monkeypatch.setattr(policy.release, "start", begin_release)
    state = capture(preparing, initial.timestamp+span)
    with pytest.raises(ReadyObserved):
        execution.step(state)
    assert policy.grasp_drive_ready and policy._grasp_drive_window.samples == 4
    assert not policy._grasp_drive_held_quiet_waiting
    assert policy.last_progress == original.timestamp and not policy.release_targets


def test_two_quiet_ticks_credit_the_prior_plan_interval_exactly_once(preparing, monkeypatch):
    execution, policy, original = certified_settle(preparing, monkeypatch)
    policy.last_time = original.timestamp
    policy._previous_capture_planned = policy._previous_capture_holding_plan = True
    policy._release_planning_capture = True
    first = capture(preparing, original.timestamp+.5, speed=.5)
    with pytest.raises(_SerialDoorQuietPause) as paused:
        execution.step(first)
    credited = original.timestamp+.5
    assert policy.last_progress == credited
    assert not policy._previous_capture_planned and not policy._previous_capture_holding_plan
    assert not policy._release_planning_capture
    for offset in (.6, .7):
        state = capture(preparing, original.timestamp+offset, speed=.5)
        with pytest.raises(_SerialDoorQuietPause) as again:
            execution.step(state)
        assert policy.last_progress == credited and again.value.phase_deadline_s == paused.value.phase_deadline_s
    assert policy.stage_started == original.timestamp


@pytest.mark.parametrize("missing", ["certificate", "success", "inside", "path", "angle"])
def test_incomplete_or_stale_preflight_keeps_the_original_preparation_flow(preparing, monkeypatch, missing):
    execution, policy, original = certified_settle(preparing, monkeypatch)
    if missing == "certificate":
        policy.certificate = None
    elif missing == "success":
        policy.certificate.success = False
    elif missing == "inside":
        policy.inside_path_clear = False
    elif missing == "path":
        policy.entry_transfer_path = None
    else:
        policy.certified_angle = original.measured_angle+.1
    state = capture(preparing, original.timestamp+execution.config.dt, speed=.5)

    class OriginalPreparation(Exception):
        pass

    monkeypatch.setattr(execution.solver, "step", lambda *args: (_ for _ in ()).throw(OriginalPreparation()))
    with pytest.raises(OriginalPreparation):
        execution.step(state)
    assert policy._grasp_drive_preparing and not policy._grasp_drive_held_quiet_waiting
    assert policy._grasp_drive_pause_admission is None
    assert policy.last_progress == original.timestamp and not policy.release_targets


@pytest.mark.parametrize("failure", ["pull_hold", "waiting_hold", "scene", "tracking", "missing_ack"])
def test_nonquiet_safety_rejection_cannot_become_a_wait(preparing, monkeypatch, failure):
    execution, policy, original = certified_settle(preparing, monkeypatch)
    state = capture(preparing, original.timestamp+execution.config.dt, speed=.5)
    if failure == "pull_hold":
        policy.hold.translation[0] += .003
    elif failure == "waiting_hold":
        policy.waiting_world.translation[0] += .003
    elif failure == "scene":
        geometry = policy.push_body_geometry[0]
        pose = execution.robot.data.oMi[geometry.parentJoint]*geometry.placement
        state = replace(state, obstacles=(*state.obstacles, Obstacle("hold_blocker", fixtures.coal.Sphere(.01), pose)))
    elif failure == "tracking":
        policy._issued_positions = {**original.positions, "right_x": original.positions["right_x"]+.051}
    else:
        policy._issued_positions = None
    previous = execution.command_q.copy()
    with pytest.raises(RuntimeError):
        policy_update(policy, state)
    assert not policy._grasp_drive_held_quiet_waiting and not policy.release_targets
    assert policy.last_progress == original.timestamp
    np.testing.assert_array_equal(execution.command_q, previous)
    fixtures.assert_raw_fk(execution, state)


def test_active_limit_recovery_cannot_enter_the_held_wait(preparing, monkeypatch):
    execution, policy, original = certified_settle(preparing, monkeypatch)
    _, _, _, _, _, applied = limit_fixtures.outside_capture(preparing, 1.)
    state = capture(preparing, original.timestamp+execution.config.dt, speed=.5)
    policy_update(policy, state)
    assert policy._grasp_drive_limit_recovery and policy._grasp_drive_preparing
    assert not policy._grasp_drive_held_quiet_waiting and policy._grasp_drive_window is None
    assert policy._issued_positions == applied and policy.last_progress == original.timestamp


def test_holding_preserves_nonzero_load_bias_instead_of_resetting_to_raw(preparing, monkeypatch):
    execution, policy, original = certified_settle(preparing, monkeypatch)
    applied = {**original.positions, "right_x": original.positions["right_x"]+.0015}
    policy._issued_positions = applied
    execution.command_q = execution.robot.configuration(applied)
    previous = execution.command_q.copy()
    state = capture(preparing, original.timestamp+execution.config.dt, speed=.5)
    with pytest.raises(_SerialDoorQuietPause):
        execution.step(state)
    assert policy.grasp_drive_bias_position_m == pytest.approx(.0015)
    assert policy._issued_positions == applied and policy.grasp_drive_bias_observed_s == state.timestamp
    np.testing.assert_array_equal(execution.command_q, previous)
    assert not np.array_equal(execution.command_q, execution.robot.configuration(state.positions))


def test_same_capture_is_not_counted_and_original_deadline_is_not_renewed(preparing, monkeypatch):
    execution, policy, original = certified_settle(preparing, monkeypatch)
    deadline = policy.last_progress+max(5., 100*execution.config.dt)
    state = capture(preparing, deadline, speed=.5)
    with pytest.raises(_SerialDoorQuietPause) as paused:
        execution.step(state)
    assert paused.value.phase_deadline_s == deadline
    with pytest.raises(ValueError, match="fresh measured states"):
        policy_update(policy, state)
    late = capture(preparing, deadline+execution.config.dt, speed=.5)
    with pytest.raises(RuntimeError, match="grasp drive preparation stalled"):
        execution.step(late)
    assert policy.last_progress == original.timestamp and policy.stage_started == original.timestamp
    assert not policy.grasp_drive_ready and not policy.release_targets


def test_unbound_state_only_call_has_no_private_pause_authority(preparing, monkeypatch):
    _, policy, original = certified_settle(preparing, monkeypatch)
    state = capture(preparing, original.timestamp+.01, speed=.5)
    assert policy._grasp_drive_pause_admission is None
    with pytest.raises(RuntimeError, match="admitted settling capture"):
        policy._pause_held_grasp_quiet(state)
    policy_update(policy, state)
    assert policy._grasp_drive_preparing and not policy._grasp_drive_held_quiet_waiting


@pytest.mark.parametrize("changed", ["timestamp", "root"])
def test_execution_rejects_stale_capture_authority_without_installing_a_callback(preparing, monkeypatch, changed):
    execution, policy, original = certified_settle(preparing, monkeypatch)
    state = capture(preparing, original.timestamp+.01, speed=.5)
    if changed == "timestamp":
        state = replace(state, timestamp=state.timestamp+.01)
    else:
        root = state.world_from_model.copy()
        root.translation[0] += 1e-6
        state = replace(state, world_from_model=root)
    with pytest.raises(RuntimeError, match="same-capture applied drive reference"):
        execution.step(state)
    assert policy._grasp_drive_pause_admission is None and not policy._grasp_drive_held_quiet_waiting


@pytest.mark.parametrize("changed", ["issued", "command"])
def test_callback_cannot_accept_changed_issued_or_memory_reference(preparing, monkeypatch, changed):
    execution, policy, original = certified_settle(preparing, monkeypatch)
    update = policy.update

    def changed_reference(*args, **kwargs):
        if changed == "issued":
            values = dict(kwargs["issued_positions"])
            values["right_x"] += 1e-6
            kwargs = {**kwargs, "issued_positions": values}
        else:
            values = execution.robot.positions(execution.command_q)
            execution.command_q = execution.robot.configuration({**values, "right_x": values["right_x"]+1e-6})
        return update(*args, **kwargs)

    monkeypatch.setattr(policy, "update", changed_reference)
    state = capture(preparing, original.timestamp+.01, speed=.5)
    with pytest.raises(RuntimeError, match="admitted settling capture"):
        execution.step(state)
    assert policy._grasp_drive_pause_admission is None and not policy._grasp_drive_held_quiet_waiting


def test_first_pull_to_settle_capture_cannot_reuse_an_old_applied_reference(preparing, monkeypatch):
    execution, policy, original = certified_settle(preparing, monkeypatch)
    policy.phase = "pull"
    policy.last_attempt_angle = None
    execution._revalidate_after_planning = True
    current = execution.robot.pose(policy.push.frame).copy()
    monkeypatch.setattr(policy, "_clear_entry_routes", lambda *args: ((current,),))
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("planning capture cannot solve QP"))
    state = replace(original, timestamp=original.timestamp+execution.config.dt)
    with pytest.raises(RuntimeError, match="same-capture applied drive reference"):
        execution.step(state)
    assert policy.phase == "pull" and not policy._grasp_drive_held_quiet_waiting
    assert policy._grasp_drive_pause_admission is None and not policy.grasp_drive_ready
    assert policy._carrier_capture_admission is None and execution._applied_grasp_drive_reference is None
