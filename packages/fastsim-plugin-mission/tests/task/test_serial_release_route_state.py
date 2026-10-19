"""Release translation certificates use their captured model FK, not rollout FK.

The geometry/owned-start admission are real. A synthetic numerical refusal
models the planner's documented restoration to its supplied planning start.
Applied references are explicit unit facts rather than physical SDK evidence.
"""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim_wholebody_qp import Obstacle
from tests.task import test_serial_grasp_drive_preparation as fixtures

from fastsim_plugin_mission.task.motions import door_entry_routes

np = fixtures.np
pin = fixtures.pin
coal = fixtures.coal
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
preparing = fixtures.preparing


def owned_case(case):
    execution, policy, initial = case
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
    state = replace(initial, positions={**initial.positions, name: initial.positions[name]+7.8e-6})
    raw = {**state.positions, name: initial.positions[name]+8.1e-6}
    policy._release_search_positions = dict(raw)
    policy.withdrawal = None
    execution.robot.update(execution.robot.configuration(state.positions))
    return execution, policy, initial, state, raw, name


def search(case, state, current):
    _, policy, _ = case
    root = state.world_from_model
    return policy._release_exit(
        state, state.obstacles[0], root.inverse()*state.hinge_pose,
        root.rotation.T@state.hinge_axis, current, root.inverse()*policy.waiting_world, state.obstacles,
    )


def test_second_translation_candidate_restores_its_seed_after_a_failed_owned_rollout(preparing, monkeypatch):
    execution, policy, initial, state, raw, name = owned_case(preparing)
    current = execution.robot.pose(policy.pull.frame).copy()
    routes = ((current.copy(),), (current.copy(),))
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: routes)
    previous = execution.command_q.copy(), policy.last_progress, policy.stage_started
    calls, admitted = [], []
    original_plan = policy.planner.plan
    original_admission = policy._owned_planning_start
    original_clear = door_entry_routes.route_clear

    def admission(*args, **kwargs):
        proposed, failure = original_admission(*args, **kwargs)
        admitted.append((execution.robot.positions(proposed), failure))
        return proposed, failure

    def plan(start, goals, obstacles, held):
        calls.append((start.copy(), goals))
        if len(calls) == 1:
            # This is the real BFP.plan postcondition on failure, not an
            # unsupported planner that leaves an arbitrary integration sample.
            execution.robot.update(start)
            return SimpleNamespace(success=False, status="no_progress")
        return original_plan(start, goals, obstacles, held)

    rotations = []

    def clear(*args):
        rotations.append(execution.robot.pose(policy.pull.frame).rotation.copy())
        return original_clear(*args)

    monkeypatch.setattr(policy, "_owned_planning_start", admission)
    monkeypatch.setattr(policy.planner, "plan", plan)
    monkeypatch.setattr(door_entry_routes, "route_clear", clear)
    assert search(preparing, state, current) is routes[1]
    assert len(calls) == len(rotations) == 2 and len(admitted) == 1
    assert admitted[0][1] is None and admitted[0][0][name] == initial.positions[name]
    assert all(execution.robot.positions(start)[name] == initial.positions[name] for start, _ in calls)
    for measured in rotations:
        np.testing.assert_array_equal(measured, current.rotation)
    assert policy._release_search_positions == raw and policy._issued_positions == initial.positions
    assert (policy.last_progress, policy.stage_started) == previous[1:]
    np.testing.assert_array_equal(execution.command_q, previous[0])
    fixtures.assert_raw_fk(execution, state)


def test_proposal_generation_and_first_translation_check_share_the_legal_capture_seed(preparing, monkeypatch):
    execution, policy, initial, state, raw, name = owned_case(preparing)
    current = execution.robot.pose(policy.pull.frame).copy()
    generated = []

    def routes(*args):
        target = execution.robot.pose(policy.pull.frame).copy()
        generated.append(target)
        return ((target,),)

    monkeypatch.setattr(policy, "_exit_routes", routes)
    # Fresh actual data is distinct but legally admitted. A prior checker may
    # have restored raw FK; it is not this routine's model-route basis.
    execution.robot.update(execution.robot.configuration(raw))
    assert search(preparing, state, current)[0] is generated[0]
    np.testing.assert_array_equal(generated[0].rotation, current.rotation)
    assert policy._release_search_positions == raw and raw[name] != state.positions[name] != initial.positions[name]
    fixtures.assert_raw_fk(execution, state)


def test_four_refused_candidates_keep_the_original_budget_and_do_not_publish_a_prefix(preparing, monkeypatch):
    execution, policy, _, state, raw, _ = owned_case(preparing)
    current = execution.robot.pose(policy.pull.frame).copy()
    routes = tuple((current.copy(),) for _ in range(6))
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: routes)
    previous = execution.command_q.copy(), policy.last_progress, policy.stage_started
    calls = []

    def refused(start, goals, obstacles, held):
        calls.append(goals[0][policy.pull.frame])
        execution.robot.update(start)
        return SimpleNamespace(success=False, status="no_progress")

    monkeypatch.setattr(policy.planner, "plan", refused)
    assert search(preparing, state, current) is None
    assert len(calls) == 4 and all(target is routes[index][0] for index, target in enumerate(calls))
    assert policy.plan_status == "release_exit_no_progress" and policy._release_exit_failure is not None
    assert not policy.wholebody_withdrawal_certified and policy._body_withdrawal_path is None
    assert policy._release_search_positions == raw and (policy.last_progress, policy.stage_started) == previous[1:]
    np.testing.assert_array_equal(execution.command_q, previous[0])
    fixtures.assert_raw_fk(execution, state)


def test_numerical_exception_restores_the_model_seed_without_changing_raw_ack_or_deadline(preparing, monkeypatch):
    execution, policy, initial, state, raw, _ = owned_case(preparing)
    current = execution.robot.pose(policy.pull.frame).copy()
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: ((current,),))
    previous = execution.command_q.copy(), policy.last_progress, dict(policy.carrier_positions)

    class FailedNumerics(Exception):
        pass

    def fail(start, *args):
        execution.robot.update(start)
        raise FailedNumerics

    monkeypatch.setattr(policy.planner, "plan", fail)
    with pytest.raises(FailedNumerics):
        search(preparing, state, current)
    assert policy._release_search_positions == raw and policy._issued_positions == initial.positions
    assert policy.last_progress == previous[1] and policy.carrier_positions == previous[2]
    np.testing.assert_array_equal(execution.command_q, previous[0])
    fixtures.assert_raw_fk(execution, state)


def test_a_genuinely_rotating_route_is_still_rejected_without_rewriting_its_goal(preparing, monkeypatch):
    execution, policy, _, state, _, _ = owned_case(preparing)
    current = execution.robot.pose(policy.pull.frame).copy()
    rotated = current.copy()
    rotated.rotation = rotated.rotation@pin.exp3(np.array([0., 0., .001]))
    before = rotated.homogeneous.copy()
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: ((rotated,),))
    monkeypatch.setattr(policy.planner, "plan", lambda *args: pytest.fail("unsupported rotation must precede rollout"))
    with pytest.raises(ValueError, match="fixed-orientation translations only"):
        search(preparing, state, current)
    np.testing.assert_array_equal(rotated.homogeneous, before)
    fixtures.assert_raw_fk(execution, state)


def test_raw_to_owned_start_scene_admission_cannot_be_bypassed_by_reseeding(preparing, monkeypatch):
    execution, policy, _, state, raw, _ = owned_case(preparing)
    current = execution.robot.pose(policy.pull.frame).copy()
    blocker = Obstacle("raw-release-start-blocker", coal.Sphere(.01), current)
    state = replace(state, obstacles=(*state.obstacles, blocker))
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: ((current,),))
    monkeypatch.setattr(policy.planner, "plan", lambda *args: pytest.fail("raw admission must reject first"))
    assert search(preparing, state, current) is None
    assert policy.plan_status.startswith("release_exit_start_")
    assert policy._release_search_positions == raw and not policy.wholebody_withdrawal_certified
    fixtures.assert_raw_fk(execution, state)
