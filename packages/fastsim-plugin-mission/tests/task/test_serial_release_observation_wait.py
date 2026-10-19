"""Release observes an already applied inward reference without a new command.

ACK authority is synthetic in the policy tests; Execution and Host scope are
exercised separately. Original RobotModel and all three path guards are real.
"""
from dataclasses import replace

import pytest
from tests.task import test_serial_release_certificate_renewal as fixtures

from fastsim_plugin_mission.task.motions.serial_handoff import _SerialDoorQuietPause

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
renewal = fixtures.renewal


def outside(case, direction=1., excursion=8e-5):
    execution, policy, state, *_ = case
    # This toy scope explicitly owns every independent body axis.
    execution._owned_joint_ids = policy._owned_joint_ids = tuple(execution.robot.independent)
    name = "right_x"
    joint = execution.robot.model.joints[execution.robot.model.getJointId(name)]
    bound = state.positions[name]-direction*excursion
    limits = (execution.robot.model.upperPositionLimit if direction > 0.
              else execution.robot.model.lowerPositionLimit)
    limits[joint.idx_q] = bound
    previous = {**state.positions, name: bound-direction*2e-5}
    execution.command_q = execution.robot.configuration(previous)
    policy._issued_positions = dict(previous)
    policy._release_observation_admission = lambda captured: captured.timestamp == state.timestamp
    return execution, policy, state, name, bound, previous


def policy_update(case, state=None):
    execution, policy, original, *_ = case
    state = original if state is None else state
    execution.robot.update(execution.robot.configuration(state.positions))
    return policy.update(state, state.secondary_goals[0], execution.robot.pose(policy.pull.frame),
                         state.hinge_axis, state.hinge_pose, .01,
                         measured_positions=state.positions, issued_positions=policy._issued_positions)


def test_small_excursion_observes_legal_inward_ack_before_renewing(renewal, monkeypatch):
    execution, policy, state, name, bound, previous = outside(renewal)
    command = execution.command_q.copy()
    before = policy.plan_attempts, policy.release.progress_time, policy.stage_started, policy.certified_angle
    monkeypatch.setattr(execution.solver, "step", lambda *a: pytest.fail("wait must not solve"))
    with pytest.raises(_SerialDoorQuietPause) as stopped:
        policy_update(renewal)
    assert stopped.value.phase == "release" and stopped.value.timestamp == state.timestamp
    assert stopped.value.phase_deadline_s == before[1]+max(5., 100*policy.config.dt)
    assert (policy.plan_attempts, policy.release.progress_time, policy.stage_started, policy.certified_angle) == before
    assert state.positions[name] > bound > previous[name]
    np.testing.assert_array_equal(execution.command_q, command)


@pytest.mark.parametrize("direction", [-1., 1.])
def test_both_sides_keep_only_the_applied_drive_and_all_current_guards(renewal, monkeypatch, direction):
    execution, policy, state, _, _, previous = outside(renewal, direction)
    original = policy._grasp_drive_failure
    checked = []

    def check(captured, raw, nominal, candidate, prior, obstacles):
        np.testing.assert_array_equal(raw, execution.robot.configuration(state.positions))
        for target in (nominal, candidate, prior):
            np.testing.assert_array_equal(target, execution.robot.configuration(previous))
        result = original(captured, raw, nominal, candidate, prior, obstacles)
        checked.append(result)
        return result

    monkeypatch.setattr(policy, "_grasp_drive_failure", check)
    monkeypatch.setattr(policy, "_plan_entry", lambda *a: pytest.fail("illegal measured start cannot plan"))
    with pytest.raises(_SerialDoorQuietPause):
        policy_update(renewal)
    assert checked == [None] and policy._release_observation_waiting
    assert not policy._previous_capture_planned and not policy._previous_capture_holding_plan
    assert not policy._release_planning_capture


@pytest.mark.parametrize("invalid", [
    "missing_scope", "false_scope", "unowned", "configured_hold", "captured_hold", "carrier",
    "passive", "large", "nan", "illegal_ack", "outward_ack", "jaw", "disabled",
])
def test_ineligible_excursions_never_gain_observation_permission(renewal, monkeypatch, invalid):
    excursion = .0021 if invalid == "large" else 8e-5
    execution, policy, state, name, bound, previous = outside(renewal, excursion=excursion)
    if invalid == "missing_scope":
        policy._release_observation_admission = None
    elif invalid == "false_scope":
        policy._release_observation_admission = lambda captured: False
    elif invalid == "unowned":
        policy._owned_joint_ids = tuple(n for n in policy._owned_joint_ids if n != name)
    elif invalid == "configured_hold":
        policy.config = replace(policy.config, held_joints=(name,))
    elif invalid == "captured_hold":
        policy.held_positions[name] = previous[name]
    elif invalid == "carrier":
        policy.carrier_positions[name] = previous[name]
        policy._carrier_measured_positions[name] = state.positions[name]
    elif invalid == "passive":
        joint = execution.robot.model.joints[execution.robot.model.getJointId(name)]
        execution.robot.model.effortLimit[joint.idx_v] = 0.
    elif invalid == "nan":
        state = replace(state, positions={**state.positions, name: float("nan")})
    elif invalid in {"illegal_ack", "outward_ack"}:
        policy._issued_positions[name] = bound+(2e-5 if invalid == "illegal_ack" else .0002)
    elif invalid == "jaw":
        joint = execution.robot.model.joints[execution.robot.model.getJointId(name)]
        execution.robot.model.upperPositionLimit[joint.idx_q] = 1.
        name = next(iter(policy.pull.open_joints))
        joint = execution.robot.model.joints[execution.robot.model.getJointId(name)]
        execution.robot.model.lowerPositionLimit[joint.idx_q] = state.positions[name]+8e-5
    elif invalid == "disabled":
        policy._release_drive_preparation_enabled = False
    before = execution.command_q.copy(), policy.plan_attempts, policy.release.progress_time
    with pytest.raises((RuntimeError, ValueError)) as failed:
        policy_update(renewal, state)
    assert not isinstance(failed.value, _SerialDoorQuietPause)
    assert not policy._release_observation_waiting
    assert (policy.plan_attempts, policy.release.progress_time) == before[1:]
    np.testing.assert_array_equal(execution.command_q, before[0])


@pytest.mark.parametrize("failure", ["pull_hold", "waiting_hold", "scene"])
def test_current_world_and_collision_failures_remain_fatal(renewal, failure):
    execution, policy, state, *_ = outside(renewal)
    if failure == "pull_hold":
        policy.hold.translation[0] += .003
    elif failure == "waiting_hold":
        policy.waiting_world.translation[0] += .003
    else:
        from fastsim_wholebody_qp import Obstacle
        from tests.task.test_serial_grasp_drive_preparation import coal
        geometry = policy.push_body_geometry[0]
        pose = execution.robot.data.oMi[geometry.parentJoint]*geometry.placement
        state = replace(state, obstacles=(*state.obstacles, Obstacle("wait_blocker", coal.Sphere(.01), pose)))
    with pytest.raises(RuntimeError):
        policy_update(renewal, state)
    assert not policy._release_observation_waiting


@pytest.mark.parametrize("failure", ["hard_angle", "mechanical", "repeated_time"])
def test_original_deadlines_and_capture_freshness_run_before_wait(renewal, failure):
    _, policy, state, *_ = outside(renewal)
    if failure == "hard_angle":
        policy.certified_angle = state.measured_angle-1.01*renewal[3]
    elif failure == "mechanical":
        policy.release.progress_time = state.timestamp-max(5., 100*policy.config.dt)-.01
    else:
        policy.last_time = state.timestamp
    with pytest.raises((RuntimeError, ValueError), match={
        "hard_angle": "checked release clearance", "mechanical": "gradual release stalled",
        "repeated_time": "fresh measured states",
    }[failure]):
        policy_update(renewal)
    assert not policy._release_observation_waiting


def test_waiting_under_soft_prediction_exhaustion_does_not_grant_motion(renewal):
    _, policy, state, *_ = outside(renewal)
    panel = replace(state.obstacles[0], angular_velocity=state.hinge_axis*1.)
    fresh = replace(state, obstacles=(panel, *state.obstacles[1:]))
    before = policy.certified_angle, policy.release.progress_time, policy.plan_attempts
    with pytest.raises(_SerialDoorQuietPause):
        policy_update(renewal, fresh)
    assert not policy.door_quiet
    assert (policy.certified_angle, policy.release.progress_time, policy.plan_attempts) == before


@pytest.mark.parametrize("corrupt", [None, "timestamp", "root", "command", "issued", "owner", "false"])
def test_execution_scope_is_current_release_only_and_cleared_on_every_exit(renewal, monkeypatch, corrupt):
    execution, policy, state, _, _, previous = outside(renewal)
    policy._release_observation_admission = None
    execution._capture_release_observation_reference(state, previous)
    old = execution.command_q.copy()
    monkeypatch.setattr(execution.solver, "step", lambda *a: pytest.fail("observation must not solve QP"))
    if corrupt == "timestamp":
        state = replace(state, timestamp=state.timestamp+.1)
    elif corrupt == "root":
        root = state.world_from_model.copy()
        root.translation[0] += .0001
        state = replace(state, world_from_model=root)
    elif corrupt == "command":
        execution.command_q = execution.command_q.copy()
        execution.command_q[0] += .0001
    elif corrupt in {"issued", "owner", "false"}:
        original = policy._pause_release_observation

        def altered(captured, obstacles):
            if corrupt == "issued":
                policy._issued_positions = {**policy._issued_positions, "right_x": previous["right_x"]-.0001}
            elif corrupt == "owner":
                execution.handoff = object()
            else:
                policy._release_observation_admission = lambda captured: False
            return original(captured, obstacles)

        monkeypatch.setattr(policy, "_pause_release_observation", altered)
    if corrupt is None:
        with pytest.raises(_SerialDoorQuietPause):
            execution.step(state)
        assert execution.diagnostics["release_observation_waiting"]
        assert execution.diagnostics["release_observation"]["observed_sim_time_s"] == state.timestamp
        np.testing.assert_array_equal(execution.command_q, old)
    else:
        try:
            with pytest.raises((RuntimeError, AttributeError)):
                execution.step(state)
        finally:
            execution.handoff = policy
    assert policy._release_observation_admission is None
    assert policy._grasp_drive_pause_admission is None and policy._carrier_capture_admission is None
    assert execution._release_observation_reference is None and execution._release_observation_command_q is None


def test_next_strictly_legal_capture_replans_without_wait_or_fictitious_credit(renewal, monkeypatch):
    execution, policy, state, _, _, previous = outside(renewal)
    policy._release_observation_admission = None
    execution._capture_release_observation_reference(state, previous)
    before = policy.release.progress_time, policy.release._started, policy.stage_started, policy.last_progress
    with pytest.raises(_SerialDoorQuietPause):
        execution.step(state)
    fresh = replace(state, timestamp=state.timestamp+max(.2, 2*policy.config.dt), positions=dict(previous))
    execution._revalidate_after_planning = True
    execution._capture_release_observation_reference(fresh, previous)
    planned = []

    def plan(captured, *args):
        assert captured is not state and captured.timestamp == fresh.timestamp
        planned.append(captured)
        policy.plan_attempts += 1
        policy.certified_angle = captured.measured_angle
        policy._release_compound_capture_time = captured.timestamp
        return True

    from fastsim_plugin_mission.task.motions.door_execution import DoorRevalidationRequired
    monkeypatch.setattr(policy, "_plan_entry", plan)
    monkeypatch.setattr(execution.solver, "step", lambda *a: pytest.fail("planning-only cannot solve"))
    with pytest.raises(DoorRevalidationRequired):
        execution.step(fresh)
    assert len(planned) == 1 and not policy._release_observation_waiting
    assert (policy.release.progress_time, policy.release._started, policy.stage_started, policy.last_progress) == before
    assert execution._prepared_command is None
    assert execution._release_observation_reference is None


def test_release_receipt_is_detached_frozen_and_has_no_other_purpose(renewal):
    from dataclasses import FrozenInstanceError

    execution, policy, state, _, _, previous = outside(renewal)
    execution._capture_release_observation_reference(state, previous)
    reference = execution._release_observation_reference
    saved = dict(previous)
    previous["right_x"] -= .0001
    assert dict(reference.positions) == saved
    assert reference.owner is execution and reference.policy is policy
    assert not reference.root.flags.writeable and not reference.command_q.flags.writeable
    with pytest.raises(TypeError):
        reference.positions["right_x"] = 0.
    with pytest.raises(FrozenInstanceError):
        reference.timestamp += .1
    assert execution._applied_grasp_drive_reference is None
    assert policy._grasp_drive_pause_admission is None and policy._carrier_capture_admission is None


@pytest.mark.parametrize("changed", ["owner", "policy", "positions", "snapshot"])
def test_a_changed_private_receipt_is_never_an_applied_reference(renewal, changed):
    execution, policy, state, _, _, previous = outside(renewal)
    execution._capture_release_observation_reference(state, previous)
    reference = execution._release_observation_reference
    policy._release_observation_admission = None
    if changed == "snapshot":
        execution._release_observation_command_q = reference.command_q.copy()
    else:
        execution._release_observation_reference = replace(reference, **{
            "owner": {"owner": object()}, "policy": {"policy": object()},
            "positions": {"positions": dict(reference.positions)},
        }[changed])
    with pytest.raises(RuntimeError, match="same-capture applied reference"):
        execution.step(state)
    assert execution._release_observation_reference is None
    assert policy._release_observation_admission is None


@pytest.mark.parametrize("mode", ["pull", "settle", "unloading", "reserve", "cleared"])
def test_release_capture_cannot_authorize_another_phase_or_substate(renewal, mode):
    execution, policy, state, _, _, previous = outside(renewal)
    if mode in {"pull", "settle"}:
        policy.phase = mode
    elif mode == "unloading":
        policy.release_unloading = True
    elif mode == "reserve":
        policy._release_reserve_pending = True
    else:
        policy.primary_cleared = True
    with pytest.raises(RuntimeError, match="ordinary physical release"):
        execution._capture_release_observation_reference(state, previous)
    assert execution._release_observation_reference is None


def test_consecutive_waits_do_not_repeat_the_existing_single_planning_credit(renewal):
    _, policy, state, *_ = outside(renewal)
    policy._release_observation_admission = lambda captured: True
    marker = (*tuple(sorted(policy.release._progress_positions.items())),
              ("__release_unload_progress", policy._release_unload_progress_distance))
    policy._pending_held_release_plan = policy.last_time, marker
    policy._previous_capture_planned = policy._release_planning_capture = True
    before = policy.release.progress_time
    prior_time = policy.last_time
    with pytest.raises(_SerialDoorQuietPause):
        policy_update(renewal)
    credited = before+state.timestamp-prior_time
    assert policy.release.progress_time == credited and policy._pending_held_release_plan is None
    for offset in (.1, .2):
        fresh = replace(state, timestamp=state.timestamp+offset)
        with pytest.raises(_SerialDoorQuietPause) as paused:
            policy_update(renewal, fresh)
        assert policy.release.progress_time == credited
        assert paused.value.phase_deadline_s == credited+max(5., 100*policy.config.dt)
        assert not policy._release_planning_capture and not policy._previous_capture_planned


@pytest.mark.parametrize("invalid", ["missing", "extra", "nan", "inf", "bool"])
def test_release_receipt_rejects_incomplete_or_nonfinite_positions_before_binding(renewal, invalid):
    execution, _, state, _, _, previous = outside(renewal)
    if invalid == "missing":
        previous.pop("right_x")
    elif invalid == "extra":
        previous["unknown"] = 0.
    else:
        previous["right_x"] = {"nan": float("nan"), "inf": float("inf"), "bool": True}[invalid]
    with pytest.raises(ValueError, match="complete finite"):
        execution._capture_release_observation_reference(state, previous)
    assert execution._release_observation_reference is None
