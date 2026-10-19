"""Owned capture targets do not turn a measured planning start into a strict hold.

Real toy geometry and the original BFP validator are used. The applied/captured
references in these unit tests are synthetic, not physical SDK evidence.
"""

from dataclasses import replace

import pytest
from fastsim_wholebody_qp import Obstacle
from tests.task import test_serial_grasp_drive_preparation as fixtures

from fastsim_plugin_mission.task.motions import cartesian_frame_plan, door_entry_routes

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
preparing = fixtures.preparing


class PlanningObserved(Exception):
    """Stop after a real first rollout; later transfer planning is not this test."""


def planning_case(preparing, monkeypatch, drift):
    execution, policy, initial = preparing
    name = "carrier_yaw"
    policy.motion = replace(policy.motion, free_joints=tuple(n for n in policy.motion.free_joints if n != name))
    policy.held_positions[name] = initial.positions[name]
    policy.carrier_positions.pop(name, None)
    started = policy.started
    policy.started = None
    policy._bind_owned_captured_holds(
        owned_joint_ids=tuple(n for n in execution.robot.independent if n in policy.motion.free_joints or n == name),
        captured_hold_positions={name: initial.positions[name]},
    )
    policy.started = started
    measured = replace(initial, positions={**initial.positions, name: initial.positions[name]+drift})
    policy._release_search_positions = dict(measured.positions)
    execution.robot.update(execution.robot.configuration(measured.positions))
    pull = execution.robot.pose(policy.pull.frame).copy()
    push = execution.robot.pose(policy.push.frame).copy()
    monkeypatch.setattr(policy, "_entry_exits", lambda *args: ((pull,),))
    monkeypatch.setattr(policy, "_clear_entry_routes", lambda *args: ((push,),))
    # Route proposal is independent; all robot/scene/hold admission remains real.
    monkeypatch.setattr(door_entry_routes, "route_clear", lambda *args: True)
    return execution, policy, initial, measured, name


def plan_entry(policy, state):
    root = state.world_from_model
    return policy._plan_entry(
        state, state.obstacles[0], np.array([0., 0., 1.]), root.inverse()*state.hinge_pose,
        root.rotation.T@state.hinge_axis, 1., policy.hold, state.obstacles,
    )


def admit_start(policy, state, *, state_guard=None):
    start = policy.robot.configuration(state.positions)
    return policy._owned_planning_start(
        state, start, state.obstacles, policy._transfer_holds(state, carrier=True),
        {policy.pull.frame: policy.hold,
         policy.push.frame: state.world_from_model.inverse()*policy.waiting_world},
        state_guard=state_guard,
    )


@pytest.mark.parametrize("drift", [-7.8e-6, 7.8e-6])
def test_first_strict_rollout_starts_at_the_checked_owned_proposal(preparing, monkeypatch, drift):
    execution, policy, initial, measured, name = planning_case(preparing, monkeypatch, drift)
    original = policy.planner.plan
    observed = []
    previous = execution.command_q.copy()
    deadlines = policy.stage_started, policy.last_progress

    def first_rollout(start, goals, obstacles, held):
        result = original(start, goals, obstacles, held)
        observed.append((execution.robot.positions(start), dict(held), result))
        raise PlanningObserved

    monkeypatch.setattr(policy.planner, "plan", first_rollout)
    with pytest.raises(PlanningObserved):
        plan_entry(policy, measured)
    positions, held, result = observed[0]
    assert result.success, result.status
    assert result.steps == 0 and result.completed_segments == 1
    assert positions[name] == held[name] == initial.positions[name] != measured.positions[name]
    assert policy._release_search_positions == measured.positions
    assert policy._issued_positions == initial.positions
    assert policy.phase == "settle" and not policy.inside_path_clear and not policy.release_targets
    assert (policy.stage_started, policy.last_progress) == deadlines
    np.testing.assert_array_equal(execution.command_q, previous)
    fixtures.assert_raw_fk(execution, measured)


def test_admission_uses_raw_and_preserves_unowned_geometry_and_grasp_permissions(preparing, monkeypatch):
    execution, policy, initial, measured, name = planning_case(preparing, monkeypatch, 7.8e-6)
    measured = replace(measured, positions={**measured.positions, "grip": .0119})
    policy._release_search_positions = dict(measured.positions)
    original = policy.planner.validate_segment
    segments = []
    history = policy.planner.planning_runs
    previous = execution.command_q.copy()
    permissions = tuple(item.allowed_frames for item in measured.obstacles)

    def checked(start, end, obstacles, held, *, measured_start=False):
        segments.append((execution.robot.positions(start), execution.robot.positions(end),
                         tuple(obstacles), dict(held), measured_start))
        return original(start, end, obstacles, held, measured_start=measured_start)

    monkeypatch.setattr(policy.planner, "validate_segment", checked)
    proposed, failure = admit_start(policy, measured)
    assert failure is None and len(segments) == 1
    raw, target, obstacles, held, actual_start = segments[0]
    assert actual_start and raw == measured.positions
    assert raw[name] != target[name] == held[name] == initial.positions[name]
    assert target["grip"] == held["grip"] == measured.positions["grip"]
    assert obstacles == measured.obstacles and tuple(item.allowed_frames for item in obstacles) == permissions
    assert execution.robot.positions(proposed) == target
    assert policy.planner.planning_runs == history
    np.testing.assert_array_equal(execution.command_q, previous)
    fixtures.assert_raw_fk(execution, measured)


@pytest.mark.parametrize("drift", [-.02001, .02001])
def test_original_held_start_envelope_cannot_be_enlarged(preparing, monkeypatch, drift):
    execution, policy, _, measured, _ = planning_case(preparing, monkeypatch, drift)
    monkeypatch.setattr(policy.planner, "plan", lambda *args: pytest.fail("unsafe start cannot roll out"))
    previous = execution.command_q.copy()
    deadline = policy.stage_started, policy.last_progress
    assert not plan_entry(policy, measured)
    assert policy.plan_status == "withdrawal_start_held_position_mismatch"
    assert (policy.stage_started, policy.last_progress) == deadline
    assert not policy.inside_path_clear and not policy.release_targets
    np.testing.assert_array_equal(execution.command_q, previous)
    fixtures.assert_raw_fk(execution, measured)


@pytest.mark.parametrize("frame", ["pull", "push"])
def test_both_original_world_holds_are_checked_before_rollout(preparing, monkeypatch, frame):
    execution, policy, _, measured, _ = planning_case(preparing, monkeypatch, 7.8e-6)
    if frame == "pull":
        policy.hold.translation[0] += .003
        expected = policy.pull.frame
    else:
        policy.waiting_world.translation[0] += .003
        expected = policy.push.frame
    monkeypatch.setattr(policy.planner, "plan", lambda *args: pytest.fail("world hold failure cannot roll out"))
    assert not plan_entry(policy, measured)
    assert policy.plan_status == "withdrawal_start_steady_frame_pose:"+expected
    fixtures.assert_raw_fk(execution, measured)


def test_complete_scene_and_original_contact_permissions_are_not_bypassed(preparing, monkeypatch):
    execution, policy, _, measured, _ = planning_case(preparing, monkeypatch, 7.8e-6)
    geometry = policy.push_body_geometry[0]
    pose = execution.robot.data.oMi[geometry.parentJoint]*geometry.placement
    blocker = Obstacle("owned_start_blocker", fixtures.coal.Sphere(.01), pose)
    measured = replace(measured, obstacles=(*measured.obstacles, blocker))
    permissions = tuple(item.allowed_frames for item in measured.obstacles)
    monkeypatch.setattr(policy.planner, "plan", lambda *args: pytest.fail("collision cannot roll out"))
    assert not plan_entry(policy, measured)
    assert "scene_collision" in policy.plan_status
    assert tuple(item.allowed_frames for item in measured.obstacles) == permissions
    assert not policy.primary_cleared and not policy.release_targets
    fixtures.assert_raw_fk(execution, measured)


def test_owned_admission_runs_a_callers_original_state_guard(preparing, monkeypatch):
    execution, policy, _, measured, _ = planning_case(preparing, monkeypatch, 7.8e-6)
    samples = []

    def rejected(q):
        samples.append(q.copy())
        return "original_future_guard_rejected"

    _, failure = admit_start(policy, measured, state_guard=rejected)
    assert failure == "original_future_guard_rejected" and len(samples) == 1
    np.testing.assert_array_equal(samples[0], execution.robot.configuration(measured.positions))
    fixtures.assert_raw_fk(execution, measured)


def test_exception_restores_the_supplied_model_without_committing_history(preparing, monkeypatch):
    execution, policy, _, measured, _ = planning_case(preparing, monkeypatch, 7.8e-6)
    previous = execution.command_q.copy()
    history = policy.planner.planning_runs, policy.stage_started, policy.last_progress

    def raises(planner, configurations, *args, **kwargs):
        planner.robot.update(configurations[-1])
        raise RuntimeError("original geometry checker failed")

    monkeypatch.setattr(cartesian_frame_plan, "validate_cartesian_path", raises)
    with pytest.raises(RuntimeError, match="original geometry checker failed"):
        plan_entry(policy, measured)
    assert (policy.planner.planning_runs, policy.stage_started, policy.last_progress) == history
    np.testing.assert_array_equal(execution.command_q, previous)
    fixtures.assert_raw_fk(execution, measured)


def test_unbound_legacy_start_keeps_the_original_identity_and_checks(preparing, monkeypatch):
    execution, policy, measured = preparing
    start = execution.robot.configuration(measured.positions)
    monkeypatch.setattr(cartesian_frame_plan, "validate_cartesian_path",
                        lambda *args, **kwargs: pytest.fail("unbound legacy flow is unchanged"))
    proposed, failure = policy._owned_planning_start(measured, start, measured.obstacles, {}, {})
    assert proposed is start and failure is None


def test_wholebody_compound_also_uses_the_checked_owned_start(preparing, monkeypatch):
    execution, policy, initial, measured, name = planning_case(preparing, monkeypatch, 7.8e-6)
    calls = []

    def cartesian(start, *args, **kwargs):
        calls.append(execution.robot.positions(start))
        return None

    monkeypatch.setattr(policy, "_cartesian_plan", cartesian)
    root = measured.world_from_model
    assert policy._plan_body_transfer(
        measured, measured.obstacles[0], np.array([0., 0., 1.]), root.inverse()*measured.hinge_pose,
        root.rotation.T@measured.hinge_axis, 1., root.inverse()*policy.waiting_world, measured.obstacles,
    ) is None
    assert calls and all(values[name] == initial.positions[name] for values in calls)
    assert not policy.wholebody_withdrawal_certified and policy._body_withdrawal_path is None
    assert policy._release_search_positions == measured.positions
    fixtures.assert_raw_fk(execution, measured)


def test_release_exit_retains_raw_and_applied_while_starting_the_owned_rollout(preparing, monkeypatch):
    execution, policy, initial, measured, name = planning_case(preparing, monkeypatch, 7.8e-6)
    policy.withdrawal = None
    current = execution.robot.pose(policy.pull.frame).copy()
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: ((current,),))
    observed = []
    original = policy.planner.plan

    def first_rollout(start, goals, obstacles, held):
        result = original(start, goals, obstacles, held)
        observed.append((execution.robot.positions(start), result))
        raise PlanningObserved

    monkeypatch.setattr(policy.planner, "plan", first_rollout)
    root = measured.world_from_model
    with pytest.raises(PlanningObserved):
        policy._release_exit(measured, measured.obstacles[0], root.inverse()*measured.hinge_pose,
                             root.rotation.T@measured.hinge_axis, current, root.inverse()*policy.waiting_world,
                             measured.obstacles)
    assert observed[0][0][name] == initial.positions[name]
    assert observed[0][1].success and policy._issued_positions == initial.positions
    fixtures.assert_raw_fk(execution, measured)


def test_nonzero_qp_rollout_retains_every_strict_held_target_after_owned_admission(preparing, monkeypatch):
    execution, policy, initial, measured, name = planning_case(preparing, monkeypatch, 7.8e-6)
    target = execution.robot.pose(policy.pull.frame).copy()
    target.translation -= target.rotation@np.array([.02, 0., 0.])
    monkeypatch.setattr(policy, "_entry_exits", lambda *args: ((target,),))
    original = policy.planner.plan
    observed = []
    previous = execution.command_q.copy()
    deadlines = policy.stage_started, policy.last_progress

    def first_rollout(start, goals, obstacles, held):
        # Use the real QP and the original complete BFP checks at every sample.
        result = original(start, goals, obstacles, held)
        observed.append((dict(held), result))
        raise PlanningObserved

    monkeypatch.setattr(policy.planner, "plan", first_rollout)
    with pytest.raises(PlanningObserved):
        plan_entry(policy, measured)
    held, result = observed[0]
    assert result.success, result.status
    assert result.steps > 0 and result.completed_segments == 1
    assert len(result.configurations) == result.steps+1
    assert held[name] == initial.positions[name] != measured.positions[name]
    for q in result.configurations:
        positions = execution.robot.positions(q)
        assert all(abs(positions[axis]-value) <= 1e-6 for axis, value in held.items())
    assert result.max_position_residual_m <= policy.config.alignment_tolerance_m
    assert result.max_rotation_residual_rad <= policy.config.alignment_tolerance_rad
    assert policy._release_search_positions == measured.positions and policy._issued_positions == initial.positions
    assert (policy.stage_started, policy.last_progress) == deadlines
    assert not policy.inside_path_clear and not policy.release_targets
    np.testing.assert_array_equal(execution.command_q, previous)
    fixtures.assert_raw_fk(execution, measured)
