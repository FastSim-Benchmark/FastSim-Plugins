"""Final-reference feedback precedes a measured whole-body parking handshake."""

from dataclasses import replace

import pytest
from tests.task import test_serial_wholebody_withdrawal as fixtures

from fastsim_plugin_mission.task.motions.bounded_frame_plan import FramePlanResult
from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath

np = fixtures.np
pin = fixtures.pin
coal = fixtures.coal
Obstacle = fixtures.Obstacle
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
body_policy = fixtures.body_policy


@pytest.fixture
def terminal(body_policy):
    policy, observed, _ = body_policy
    observed = replace(observed, positions={**observed.positions, "right_x": -.25})
    robot = policy.robot
    q = robot.configuration(observed.positions)
    robot.update(q)
    policy.phase = "withdraw"
    policy.withdrawal_strategy = "whole_body"
    policy.wholebody_withdrawal_certified = policy.primary_cleared = True
    policy.carrier_positions.clear()
    policy.retreat_complete = False
    policy.last_progress = 0.
    policy.waiting_world = observed.world_from_model*robot.pose(policy.push.frame)
    policy.waypoints = [{policy.pull.frame: robot.pose(policy.pull.frame).copy(),
                         policy.push.frame: robot.pose(policy.push.frame).copy()}]
    plan = FramePlanResult(True, "succeeded", (q.copy(), q.copy()), 1, 0., 0., 1, 0., 1)
    limits = {kind: dict.fromkeys(robot.independent, value)
              for kind, value in (("velocity", 1.), ("acceleration", 10.), ("jerk", 100.))}
    path = TimedJointPath(robot, plan, limits, policy.config)
    # These are synthetic acknowledged coordinates, not native SDK evidence.
    # The timed final reference is already reached when this unit substage starts.
    path.index = path.sample_count
    path.complete = True
    path._current_q = path.configurations[-1]
    policy.transfer_path = path
    policy._release_search_positions = dict(observed.positions)
    policy._issued_positions = dict(observed.positions)
    policy.door_quiet = policy.door_stationary = True
    return policy, observed, limits


def follow(case, time, *, actual=None, issued=None):
    policy, observed, _ = case
    state = replace(observed, timestamp=time, positions=observed.positions if actual is None else actual)
    policy._release_search_positions = dict(state.positions)
    if issued is not None:
        policy._issued_positions = dict(issued)
    policy.robot.update(policy.robot.configuration(state.positions))
    poses = tuple(pose.homogeneous.copy() for pose in policy.robot.data.oMi)
    try:
        return policy._follow(state, policy._without_grasp(state.obstacles))
    finally:
        for expected, pose in zip(poses, policy.robot.data.oMi, strict=True):
            np.testing.assert_array_equal(expected, pose.homogeneous)


def test_terminal_keeps_the_same_final_nominal_until_three_stable_captures(terminal):
    policy, observed, _ = terminal
    path = policy.transfer_path
    index, clock = path.index, policy.last_progress
    for time, count in ((.1, 1), (.2, 2)):
        assert follow(terminal, time)
        assert policy._parking_pending and policy._parking_window_samples == count
        assert policy.transfer_command_q is not None and policy.waypoints
        assert not policy.retreat_complete and path.index == index and policy.transfer_path is path
        np.testing.assert_array_equal(policy.transfer_command_q, path.current_q)
        assert policy.last_progress == clock and policy.planner.planning_runs == 0
    assert follow(terminal, .31) == {}
    assert not policy._parking_pending and not policy.waypoints and policy.transfer_command_q is None
    assert policy.last_progress == clock and path.index == index
    policy.robot.update(policy.robot.configuration(observed.positions))
    expected = observed.world_from_model*policy.robot.pose(policy.pull.frame)
    np.testing.assert_array_equal(policy._parking_anchor_world.homogeneous, expected.homogeneous)


def test_stability_requires_elapsed_window_and_distinct_captures(terminal):
    policy, _, _ = terminal
    for time in (.1, .11, .12):
        assert follow(terminal, time)
    assert policy._parking_window_samples == 3 and policy._parking_pending
    assert follow(terminal, .12)
    assert policy._parking_window_samples == 3
    assert follow(terminal, .31) == {}


@pytest.mark.parametrize("joint", ["right_x", "left_x"])
def test_measured_wrist_motion_resets_only_the_window_not_the_goal_or_deadline(terminal, joint):
    policy, observed, _ = terminal
    first = {**observed.positions, joint: observed.positions[joint]-.0004}
    follow(terminal, .1, actual=first, issued=first)
    goal = policy._parking_goal_world.homogeneous.copy()
    deadline = policy._parking_deadline_s
    changed = {**observed.positions, joint: observed.positions[joint]+.0004}
    assert follow(terminal, .2, actual=changed, issued=changed)
    assert policy._parking_window_samples == 1 and policy._parking_window_start_s == .2
    np.testing.assert_array_equal(policy._parking_goal_world.homogeneous, goal)
    assert policy._parking_deadline_s == deadline and policy.last_progress == 0.


@pytest.mark.parametrize("joint", ["right_x", "left_x"])
def test_actual_nominal_convergence_can_complete_with_a_safe_issued_preload(terminal, joint):
    policy, observed, _ = terminal
    biased = {**observed.positions, joint: observed.positions[joint]+.00075}
    frame = policy.push.frame if joint == "left_x" else policy.pull.frame
    policy.robot.update(policy.robot.configuration(biased))
    issued_pose = policy.robot.pose(frame).copy()
    policy.robot.update(policy.robot.configuration(observed.positions))
    assert np.linalg.norm(issued_pose.translation-policy.robot.pose(frame).translation) > (
        .25*policy.config.alignment_tolerance_m)
    assert follow(terminal, .1, issued=biased)
    assert policy._parking_window_samples == 1 and policy._parking_pending
    assert policy.transfer_command_q is not None and policy.last_progress == 0.
    # The acknowledged active reference is never replaced with measured q.
    assert policy._issued_positions == biased
    assert follow(terminal, .2)
    assert follow(terminal, .31) == {}
    assert policy._issued_positions == biased and policy._parking_anchor_world is not None


@pytest.mark.parametrize("joint", ["right_x", "left_x"])
def test_a_close_issued_reference_does_not_replace_the_fixed_nominal_goal(terminal, joint):
    policy, observed, _ = terminal
    actual = {**observed.positions, joint: observed.positions[joint]+.00075}
    for time in (.1, .2, .31):
        assert follow(terminal, time, actual=actual, issued=actual)
        assert policy._parking_window_samples == 0 and policy._parking_anchor_world is None
    assert policy._parking_pending and policy.transfer_command_q is not None


@pytest.mark.parametrize("frame_name", ["pull", "push"])
def test_parking_uses_checked_nominal_fk_not_the_tolerated_geometric_endpoint(terminal, frame_name):
    policy, observed, _ = terminal
    frame = getattr(policy, frame_name).frame
    geometric = policy.waypoints[-1][frame]
    geometric.translation += np.array([.001, 0., 0.])
    policy.robot.update(policy.transfer_path.current_q)
    nominal = observed.world_from_model*policy.robot.pose(frame)
    assert .25*policy.config.alignment_tolerance_m < np.linalg.norm(
        geometric.translation-policy.robot.pose(frame).translation) < policy.config.alignment_tolerance_m
    for time in (.1, .2):
        assert follow(terminal, time)
        np.testing.assert_array_equal(policy._parking_reference_world[frame].homogeneous, nominal.homogeneous)
    assert follow(terminal, .31) == {}


def test_a_new_model_root_does_not_move_either_frozen_nominal_world_goal(terminal):
    policy, observed, _ = terminal
    policy.reference_world = observed.world_from_model.copy()
    follow(terminal, .1)
    references = {frame: pose.homogeneous.copy() for frame, pose in policy._parking_reference_world.items()}
    change = pin.SE3(np.eye(3), np.array([.0003, 0., 0.]))
    root = observed.world_from_model*change
    actual = {**observed.positions, "carrier_x": observed.positions["carrier_x"]-.0003}
    obstacles = tuple(replace(item, pose=change.inverse()*item.pose) for item in observed.obstacles)
    policy._rebase(root)
    for time in (.2, .31):
        state = replace(observed, timestamp=time, positions=actual, world_from_model=root, obstacles=obstacles)
        policy._release_search_positions = dict(actual)
        policy._issued_positions = dict(actual)
        policy.robot.update(policy.robot.configuration(actual))
        expected_fk = tuple(pose.homogeneous.copy() for pose in policy.robot.data.oMi)
        result = policy._follow(state, policy._without_grasp(obstacles))
        assert bool(result) is (time == .2)
        for frame, expected in references.items():
            np.testing.assert_array_equal(policy._parking_reference_world[frame].homogeneous, expected)
        for expected, pose in zip(expected_fk, policy.robot.data.oMi, strict=True):
            np.testing.assert_array_equal(expected, pose.homogeneous)
    assert policy._parking_anchor_world is not None


def test_real_feedback_corrects_terminal_preload_without_resetting_or_advancing_the_path(terminal):
    policy, observed, limits = terminal
    robot = policy.robot
    nominal = robot.configuration(observed.positions)
    biased = {**observed.positions, "right_x": observed.positions["right_x"]+.001}
    previous = robot.configuration(biased)
    tracker = FeedbackJointTracker(robot, policy.config, limits["velocity"], previous, nominal)
    path, index = policy.transfer_path, policy.transfer_path.index
    actual = {**observed.positions, "right_x": observed.positions["right_x"]+.0008}
    assert follow(terminal, .1, actual=actual, issued=biased)
    state = replace(observed, timestamp=.1, positions=actual)
    raw = robot.configuration(actual)
    before = tracker.command_q.copy()

    def command_guard(candidate):
        return policy._transfer_command_failure(
            state, raw, candidate, state.hinge_pose, state.hinge_axis, state.obstacles,
            reference_q=policy.transfer_command_q, previous_command_q=before,
        )

    accepted = tracker.step(policy.transfer_command_q, raw, policy._body_holds(actual),
                            policy.planner, state.obstacles, command_guard=command_guard)
    assert robot.positions(accepted)["right_x"] < biased["right_x"]
    assert policy.transfer_path is path and path.index == index and policy.last_progress == 0.
    np.testing.assert_array_equal(tracker.reference_q, nominal)


def test_missing_issued_reference_cannot_certify_terminal_parking(terminal):
    policy, _, _ = terminal
    policy._issued_positions = None
    with pytest.raises(RuntimeError, match="current issued drive reference"):
        follow(terminal, .1)
    assert not policy._parking_pending and policy._parking_anchor_world is None
    assert policy.waypoints and not policy.retreat_complete


def test_pending_parking_loses_issued_reference_explicitly(terminal):
    policy, _, _ = terminal
    follow(terminal, .1)
    policy._issued_positions = None
    with pytest.raises(RuntimeError, match="current issued drive reference"):
        follow(terminal, .2)
    assert policy._parking_pending and policy._parking_anchor_world is None


def test_inactive_drift_and_terminal_corrections_cannot_renew_the_frozen_deadline(terminal):
    policy, observed, _ = terminal
    follow(terminal, .1)
    deadline = policy._parking_deadline_s
    changed = {**observed.positions, "grip": observed.positions["grip"]+.00001}
    follow(terminal, .2, actual=changed)
    assert policy.last_progress == 0. and policy._parking_deadline_s == deadline
    with pytest.raises(RuntimeError, match="parking stalled"):
        follow(terminal, deadline+.01, actual=changed)
    assert policy.last_progress == 0. and policy._parking_anchor_world is None


def test_parking_pending_includes_both_original_world_holds_and_future_arc(terminal, monkeypatch):
    from fastsim_plugin_mission.task.motions import door_exit_routes

    policy, observed, _ = terminal
    follow(terminal, .1)
    state = replace(observed, timestamp=.2)
    assert set(policy._steady_transfer_targets(state)) == {policy.pull.frame, policy.push.frame}
    raw = policy.robot.configuration(observed.positions)
    calls = []

    def blocked(*args, **kwargs):
        calls.append(True)
        return False

    monkeypatch.setattr(door_exit_routes, "parked_tool_clear", blocked)
    reason = policy._transfer_command_failure(
        state, raw, raw, state.hinge_pose, state.hinge_axis, state.obstacles,
        reference_q=raw, previous_command_q=raw,
    )
    assert calls and "parked_tool_path_uncertified" in reason
    assert policy._parking_pending and policy._parking_anchor_world is None


@pytest.mark.parametrize("joint", ["right_x", "left_x"])
def test_original_two_mm_world_hold_exceedance_is_fatal_during_parking(terminal, joint):
    policy, observed, _ = terminal
    follow(terminal, .1)
    actual = {**observed.positions, joint: observed.positions[joint]+.0021}
    with pytest.raises(RuntimeError, match="measured world hold exceeded tolerance"):
        follow(terminal, .2, actual=actual, issued=actual)
    assert policy._parking_pending and policy._parking_anchor_world is None


def test_phase_transition_resets_only_parking_lifecycle_fields(terminal):
    policy, _, _ = terminal
    follow(terminal, .1)
    waiting = policy.waiting_world.homogeneous.copy()
    policy._transition("enter", .2)
    assert not policy._parking_pending and policy._parking_goal_world is None
    assert policy._parking_reference_world is None
    assert policy._parking_anchor_world is None and policy._parking_window_samples == 0
    assert policy._parking_window_start_s is None and policy._parking_deadline_s is None
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)


def test_controlled_held_axis_is_not_replaced_with_a_fresh_measurement(terminal):
    policy, observed, _ = terminal
    policy.config = replace(policy.config, held_joints=("right_x",))
    biased = {**observed.positions, "right_x": observed.positions["right_x"]+.00075}
    assert "right_x" in policy.motion.free_joints and "right_x" in policy._body_holds(observed.positions)
    with pytest.raises(RuntimeError, match="held_position_mismatch"):
        follow(terminal, .1, issued=biased)
    assert policy._parking_window_samples == 0 and policy._issued_positions == biased


def test_raw_tracking_bound_is_not_hidden_by_a_different_legal_model_value(terminal):
    policy, observed, _ = terminal
    follow(terminal, .1)
    model = {**observed.positions, "carrier_x": .0400001}
    raw = {**model, "carrier_x": .0399999}
    issued = {**observed.positions, "carrier_x": .09000005}
    assert abs(issued["carrier_x"]-model["carrier_x"]) < policy.config.max_tracking_error_si
    assert abs(issued["carrier_x"]-raw["carrier_x"]) > policy.config.max_tracking_error_si
    policy._issued_positions, policy._release_search_positions = issued, raw
    state = replace(observed, timestamp=.2, positions=model)
    with pytest.raises(RuntimeError, match="issued tracking error"):
        policy._observe_parking(state, state.obstacles)
    assert policy._parking_pending and policy._parking_anchor_world is None


def test_stable_wrists_do_not_complete_a_timed_reference_that_is_not_followed(terminal, monkeypatch):
    policy, _, _ = terminal
    follow(terminal, .1)
    follow(terminal, .2)
    with monkeypatch.context() as lag:
        lag.setattr(policy.planner, "geometry_deviation", lambda *args: .005)
        assert follow(terminal, .31)
    assert not policy.transfer_path.complete and policy._parking_pending
    assert policy._parking_anchor_world is None and policy.transfer_command_q is not None
    assert follow(terminal, .4) == {}


def test_stale_planning_credit_is_consumed_without_extending_a_parking_deadline(terminal):
    policy, observed, _ = terminal
    follow(terminal, .1)
    clock, deadline = policy.last_progress, policy._parking_deadline_s
    policy.last_time = .1
    policy._pending_held_transfer_plan = (.1, "withdraw")
    # Fail before the numerical/planning parts of update; the credit boundary
    # itself must preserve the original physical parking deadline.
    bad = replace(observed, timestamp=.2, positions={**observed.positions,
                  "left_x": observed.positions["left_x"]+.0021})
    with pytest.raises(RuntimeError, match="measured world hold exceeded tolerance"):
        fixtures.stages.update(policy, bad)
    assert policy._pending_held_transfer_plan is None
    assert policy.last_progress == clock and policy._parking_deadline_s == deadline
