"""A new carrier hold cannot freeze an illegal measured planning coordinate.

Geometry and command guards are real. Applied references in these unit tests
are synthetic inputs, not claims of physical SDK application.
"""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task import test_serial_grasp_drive_preparation as fixtures

from fastsim_plugin_mission.task.motions.door_execution import DoorRevalidationRequired

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
preparing = fixtures.preparing


@pytest.fixture
def pulling(preparing, monkeypatch):
    execution, policy, observed = preparing
    policy.phase = "pull"
    policy.hold = None
    policy.carrier_positions.clear()
    policy._carrier_measured_positions.clear()
    execution._applied_grasp_drive_reference = None
    execution._applied_grasp_drive_command_q = None
    started = policy.started
    policy.started = None  # Configure the synthetic SDK scope before this test's pull Motion.
    try:
        policy._bind_owned_captured_holds(owned_joint_ids=tuple(execution.robot.independent),
                                          captured_hold_positions={})
    finally:
        policy.started = started
    policy.direction = 1 if policy.motion.door.target_angle_rad >= observed.measured_angle else -1
    policy.progress_angle = observed.measured_angle
    policy.last_attempt_angle = policy.last_time = None
    policy.certificate = None
    policy.certified_angle = None
    routes = []

    def clear(*args):
        routes.append(args)
        return ((execution.robot.pose(policy.push.frame).copy(),),)

    monkeypatch.setattr(policy, "_clear_entry_routes", clear)
    return execution, policy, observed, routes


def captured(pulling, sign, *, excursion=8e-5, name="carrier_yaw"):
    execution, policy, observed, routes = pulling
    joint = execution.robot.model.joints[execution.robot.model.getJointId(name)]
    bound = observed.positions[name]-sign*excursion
    limits = execution.robot.model.lowerPositionLimit if sign < 0 else execution.robot.model.upperPositionLimit
    limits[joint.idx_q] = bound
    state = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    previous = {**state.positions, name: bound-sign*2e-5}
    execution.command_q = execution.robot.configuration(previous)
    return execution, policy, state, routes, name, bound, previous


def update(case, state=None, *, applied=True):
    execution, policy, observed, *_ = case
    state = observed if state is None else state
    execution.robot.update(execution.robot.configuration(state.positions))
    root = state.world_from_model
    current = execution.robot.pose(policy.pull.frame).copy()
    issued = execution.robot.positions(execution.command_q)
    # This direct-policy fixture explicitly supplies a synthetic same-capture
    # ACK receipt. Real Execution/Host receipt binding has separate tests.
    policy._carrier_capture_admission = (
        lambda captured: captured.timestamp == state.timestamp
        and np.array_equal(captured.world_from_model.homogeneous, root.homogeneous)
        and policy._issued_positions == issued
    ) if applied else None
    try:
        return policy.update(
            state, state.secondary_goals[0], current, root.rotation.T@state.hinge_axis,
            root.inverse()*state.hinge_pose, policy.motion.door.target_angle_rad-state.measured_angle,
            measured_positions=state.positions, issued_positions=issued,
        )
    finally:
        policy._carrier_capture_admission = None


@pytest.mark.parametrize("sign", [-1., 1.], ids=["lower", "upper"])
def test_small_active_carrier_excursion_does_not_freeze_an_illegal_settle_hold(pulling, monkeypatch, sign):
    case = captured(pulling, sign)
    execution, policy, state, routes, _name, _bound, _previous = case
    monkeypatch.delattr(policy, "update")  # Exercise the real Serial update wrapper.
    before = policy.last_progress, policy.stage_started, policy.plan_attempts
    command = execution.command_q.copy()
    result = update(case)
    assert result[0] is None and policy.phase == "pull"
    assert policy.plan_status == "carrier_capture_limit_recovery"
    assert not routes and policy.last_attempt_angle is None and policy.last_attempt_positions is None
    assert policy.hold is None and not policy.carrier_positions and not policy.grasp_drive_ready
    assert (policy.last_progress, policy.stage_started, policy.plan_attempts) == before
    assert not policy._previous_capture_planned and not policy._previous_capture_holding_plan
    np.testing.assert_array_equal(execution.command_q, command)
    fixtures.assert_raw_fk(execution, state)


@pytest.mark.parametrize("sign", [-1., 1.])
def test_same_angle_fresh_legal_capture_still_runs_the_original_route_search(pulling, monkeypatch, sign):
    case = captured(pulling, sign)
    execution, policy, state, routes, name, bound, previous = case
    monkeypatch.delattr(policy, "update")
    update(case)
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt,
                    positions={**state.positions, name: bound-sign*2e-5})
    result = update(case, fresh)
    assert result[0] is policy.hold and policy.phase == "settle" and len(routes) == 1
    assert policy.last_attempt_angle == fresh.measured_angle == state.measured_angle
    assert policy.plan_attempts == 1 and policy.carrier_positions[name] == previous[name]
    assert policy._carrier_measured_positions[name] == fresh.positions[name]
    assert policy._previous_capture_planned and not policy._previous_capture_holding_plan
    assert policy.grasp_drive_ready is False and policy._grasp_drive_pause_admission is None
    assert policy._issued_positions == previous
    np.testing.assert_array_equal(execution.command_q, execution.robot.configuration(previous))


@pytest.mark.parametrize("sign", [-1., 1.])
@pytest.mark.parametrize("name", ["carrier_x", "carrier_yaw"])
def test_the_original_strict_scalar_boundary_remains_the_capture_boundary(pulling, monkeypatch, sign, name):
    case = captured(pulling, sign, excursion=.5e-10, name=name)
    execution, policy, state, routes, _, _, _ = case
    monkeypatch.delattr(policy, "update")
    assert policy.planner.joint_limit_status(execution.robot.configuration(state.positions)) is None
    update(case)
    assert policy.phase == "settle" and len(routes) == 1
    assert policy.carrier_positions[name] == case[-1][name]
    assert policy._carrier_measured_positions[name] == state.positions[name]


def test_deferral_does_not_create_a_retry_when_the_original_angle_gate_was_already_consumed(pulling, monkeypatch):
    case = captured(pulling, 1.)
    execution, policy, state, routes, name, bound, _ = case
    monkeypatch.delattr(policy, "update")
    policy.last_attempt_angle = state.measured_angle
    update(case)
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt,
                    positions={**state.positions, name: bound-2e-5})
    update(case, fresh)
    assert not routes and policy.phase == "pull" and policy.plan_attempts == 0
    assert policy.last_attempt_angle == state.measured_angle and policy.hold is None


def test_existing_roundoff_model_admission_is_preserved_without_overwriting_raw(pulling, monkeypatch):
    case = captured(pulling, 1., excursion=2e-6)
    execution, policy, observed, routes, name, bound, _ = case
    monkeypatch.delattr(policy, "update")
    execution._revalidate_after_planning = True
    raw_positions = dict(observed.positions)
    execution._capture_applied_command_reference(observed, execution.robot.positions(execution.command_q))
    with pytest.raises(DoorRevalidationRequired):
        execution.step(observed)
    assert policy.phase == "settle" and len(routes) == 1
    assert policy.carrier_positions[name] == case[-1][name]
    assert policy._carrier_measured_positions[name] == bound
    assert policy._release_search_positions == raw_positions == observed.positions
    assert execution.diagnostics["joint_limit_roundoff_adjustments"][name] == {
        "measured": observed.positions[name], "model": bound,
    }


@pytest.mark.parametrize("reason", ["large", "raw_large", "passive", "not_free", "already_locked", "nonfinite"])
def test_deferral_does_not_admit_unrecoverable_carrier_inputs(pulling, monkeypatch, reason):
    case = captured(pulling, 1.)
    execution, policy, state, routes, name, bound, previous = case
    monkeypatch.delattr(policy, "update")
    joint = execution.robot.model.joints[execution.robot.model.getJointId(name)]
    if reason == "large":
        state = replace(state, positions={**state.positions, name: bound+policy.config.alignment_tolerance_rad+.0001})
    elif reason == "passive":
        execution.robot.model.effortLimit[joint.idx_v] = 0.
    elif reason == "not_free":
        policy.motion = replace(policy.motion, free_joints=tuple(n for n in policy.motion.free_joints if n != name))
    elif reason == "already_locked":
        policy.carrier_positions[name] = previous[name]
        policy._carrier_measured_positions[name] = previous[name]
    elif reason == "nonfinite":
        state = replace(state, positions={**state.positions, name: float("nan")})
    if reason == "raw_large":
        policy._release_search_positions = {**state.positions,
                                            name: bound+policy.config.alignment_tolerance_rad+.0001}
        with pytest.raises(RuntimeError, match="carrier capture rejected"):
            policy._carrier_capture_positions(state)
    else:
        with pytest.raises((RuntimeError, ValueError), match=r"carrier capture rejected|finite"):
            update(case, state)
    assert not routes and policy.phase == "pull" and policy.hold is None
    assert policy.last_attempt_angle is None and policy.plan_attempts == 0
    np.testing.assert_array_equal(execution.command_q, execution.robot.configuration(previous))


def test_repeat_observation_and_original_stall_deadline_are_not_bypassed(pulling, monkeypatch):
    case = captured(pulling, 1.)
    _, policy, state, routes, *_ = case
    monkeypatch.delattr(policy, "update")
    update(case)
    deadline = policy.last_progress+max(5., 100*policy.config.dt)
    with pytest.raises(ValueError, match="fresh measured"):
        update(case)
    with pytest.raises(RuntimeError, match="serial pull stalled"):
        update(case, replace(state, timestamp=deadline+policy.config.dt))
    assert not routes and policy.last_progress < state.timestamp
    assert policy.last_attempt_angle is None and policy.phase == "pull"


@pytest.mark.parametrize("configured", [False, True])
def test_captured_holds_are_excluded_from_both_admission_and_dynamic_capture(pulling, monkeypatch, configured):
    execution, policy, state, routes = pulling
    name = "carrier_yaw"
    if configured:
        policy.config = replace(policy.config, held_joints=(*policy.config.held_joints, name))
    else:
        policy.motion = replace(policy.motion, free_joints=tuple(n for n in policy.motion.free_joints if n != name))
    policy.held_positions[name] = state.positions[name]
    monkeypatch.delattr(policy, "update")
    update((execution, policy, replace(state, timestamp=state.timestamp+policy.config.dt), routes))
    assert policy.phase == "settle" and len(routes) == 1
    assert name in policy.carrier_joints and name not in policy.carrier_positions
    assert policy.carrier_positions["carrier_x"] == state.positions["carrier_x"]


def test_legacy_nonphysical_capture_behavior_is_unchanged(pulling, monkeypatch):
    case = captured(pulling, 1.)
    _, policy, state, routes, name, _, _ = case
    policy._release_drive_preparation_enabled = False
    monkeypatch.delattr(policy, "update")
    update(case)
    assert policy.phase == "settle" and len(routes) == 1
    assert policy.carrier_positions[name] == state.positions[name]


@pytest.mark.parametrize("collision", [False, True])
def test_execution_runs_normal_qp_and_all_raw_command_guards_before_any_recovery_command(
    pulling, monkeypatch, collision,
):
    case = captured(pulling, 1.)
    execution, policy, state, routes, name, bound, previous = case
    monkeypatch.delattr(policy, "update")
    calls, segments = [], []

    def solve(problem):
        calls.append(problem)
        velocity = np.zeros(execution.robot.model.nv)
        joint = execution.robot.model.joints[execution.robot.model.getJointId(name)]
        velocity[joint.idx_v] = (bound-2e-5-problem.q[joint.idx_q])/execution.config.dt
        return SimpleNamespace(velocity=velocity, status="solved", minimum_distance=.1, closest_pair=None)

    original = policy.planner.validate_segment

    def check(*args, **kwargs):
        segments.append((args, kwargs))
        return original(*args, **kwargs)

    monkeypatch.setattr(execution._prepared_solver, "step", solve)
    monkeypatch.setattr(policy.planner, "validate_segment", check)
    if collision:
        from fastsim_wholebody_qp import Obstacle

        blocker = Obstacle("carrier-recovery-blocked", fixtures.coal.Sphere(.004),
                           execution.robot.pose(policy.push.frame).copy())
        state = replace(state, obstacles=(*state.obstacles, blocker))
        with pytest.raises(RuntimeError, match="raw measured command rejected: scene_collision"):
            execution.step(state)
        np.testing.assert_array_equal(execution.command_q, execution.robot.configuration(previous))
    else:
        command = execution.step(state)
        assert command.phase == "pull" and command.reference_window is None
        assert command.positions[name] < previous[name] <= bound
        assert not policy.grasp_drive_ready and not policy._grasp_drive_preparing
    assert len(calls) == 1 and segments and any(row[1].get("measured_start") for row in segments)
    assert not routes and policy.phase == "pull" and policy.hold is None
    assert not policy.carrier_positions and policy.last_attempt_angle is None
    assert policy.last_progress < state.timestamp and policy._grasp_drive_pause_admission is None
    fixtures.assert_raw_fk(execution, state)


def test_first_legal_transition_still_requires_fresh_capture_without_solve_or_ack(pulling, monkeypatch):
    execution, policy, observed, routes = pulling
    monkeypatch.delattr(policy, "update")
    monkeypatch.setattr(execution._prepared_solver, "step", lambda *args: pytest.fail("planning capture cannot solve"))
    execution._revalidate_after_planning = True
    state = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    before = execution.command_q.copy()
    execution._capture_applied_command_reference(state, execution.robot.positions(before))
    with pytest.raises(DoorRevalidationRequired):
        execution.step(state)
    assert policy.phase == "settle" and len(routes) == 1
    assert not policy.grasp_drive_ready and not policy.release_targets
    assert policy._grasp_drive_pause_admission is None
    np.testing.assert_array_equal(execution.command_q, before)
