"""Entry pacing retains checked references and admits only bounded steady corrections."""

from dataclasses import replace

import pytest
from tests.task import test_serial_parking_handshake as fixtures
from tests.task import test_timed_joint_path as timing

from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath

np, pin = fixtures.np, fixtures.pin
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
body_policy = fixtures.body_policy
terminal = fixtures.terminal
setup = timing.setup


@pytest.fixture
def entering(terminal):
    policy, observed, _ = terminal
    robot = policy.robot
    q0 = robot.configuration(observed.positions)
    q1 = robot.configuration({**observed.positions, "left_x": observed.positions["left_x"]+.01})
    q2 = robot.configuration({**observed.positions, "left_x": observed.positions["left_x"]+.03})
    robot.update(q0)
    policy.hold = robot.pose(policy.pull.frame).copy()
    robot.update(q2)
    policy.waypoints = [{policy.pull.frame: policy.hold.copy(),
                         policy.push.frame: robot.pose(policy.push.frame).copy()}]
    # Synthetic retained samples isolate pacing, not native timing or ACKs.
    path = policy.transfer_path
    path.configurations = (q0, q1, q2)
    path.sample_count, path.index, path.complete = 2, 1, False
    path._current_q = q1
    policy.phase, policy.retreat_complete = "enter", True
    robot.update(q0)
    return terminal


def test_moving_tool_outside_original_tracking_budget_holds_without_clock_credit(entering):
    policy, _, _ = entering
    path, clock = policy.transfer_path, policy.last_progress
    current = policy.robot.positions(path.current_q)
    actual = {**current, "left_x": current["left_x"]-.0041}
    assert fixtures.follow(entering, .1, actual=actual, issued=actual)
    assert path.index == 1 and policy.transfer_command_q is not None
    np.testing.assert_array_equal(policy.transfer_command_q, path.current_q)
    assert policy.last_progress == clock and policy.planner.planning_runs == 0
    previous = path.current_q.copy()
    original_full = path.configurations[2].copy()
    assert fixtures.follow(entering, .2, actual=current, issued=current)
    assert path.index == 1 and policy.last_progress == .2
    assert np.max(np.abs(pin.difference(policy.robot.model, previous, path.current_q))) > 1e-12
    assert path._geometry_step_m == 2*policy.config.alignment_tolerance_m
    assert policy.planner.geometry_deviation(previous, path.current_q) <= path._tracking_tolerance
    np.testing.assert_array_equal(path.full_reference_q, original_full)
    np.testing.assert_array_equal(path.configurations[2], original_full)
    assert not np.array_equal(path.current_q, original_full)
    assert policy.planner.planning_runs == 0


@pytest.mark.parametrize("lag", [.0006, .0039])
def test_moving_tool_uses_original_tracking_budget_while_parked_tool_remains_fixed(entering, lag):
    policy, _, _ = entering
    path = policy.transfer_path
    current = policy.robot.positions(path.current_q)
    actual = {**current, "left_x": current["left_x"]-lag}
    prior = path.current_q.copy()
    assert fixtures.follow(entering, .1, actual=actual, issued=actual)
    assert policy.last_progress == .1 and path.index == 1
    assert np.linalg.norm(pin.difference(policy.robot.model, prior, path.current_q)) > 1e-12
    np.testing.assert_array_equal(path.full_reference_q, path.configurations[2])
    assert policy.planner.planning_runs == 0


@pytest.mark.parametrize("finger_drift, ready", [(.0004, True), (.0006, False)])
def test_raw_parked_finger_retains_quarter_gate_even_with_a_stationary_wrist(
    entering, finger_drift, ready,
):
    policy, observed, _ = entering
    positions = policy.robot.positions(policy.transfer_path.current_q)
    state = replace(observed, timestamp=.1, positions=positions)
    policy._release_search_positions = {**positions, "grip": positions["grip"]+finger_drift}
    measured = policy.robot.configuration(state.positions)
    policy.robot.update(measured)
    wrist = policy.robot.pose(policy.pull.frame).homogeneous.copy()
    before = tuple(pose.homogeneous.copy() for pose in policy.robot.data.oMi)
    clock, index = policy.last_progress, policy.transfer_path.index
    assert len(policy.pull_body_geometry) >= 2
    assert policy._entry_reference_ready(state) is ready
    np.testing.assert_array_equal(policy.robot.pose(policy.pull.frame).homogeneous, wrist)
    for expected, pose in zip(before, policy.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(expected, pose.homogeneous)
    assert policy.last_progress == clock and policy.transfer_path.index == index


@pytest.mark.parametrize("drift, ready", [(.0039, True), (.0041, False)])
def test_raw_moving_body_keeps_original_tracking_budget_even_if_legal_model_follows(entering, drift, ready):
    policy, observed, _ = entering
    positions = policy.robot.positions(policy.transfer_path.current_q)
    state = replace(observed, timestamp=.1, positions=positions)
    policy._release_search_positions = {**positions, "left_x": positions["left_x"]-drift}
    policy.robot.update(policy.robot.configuration(state.positions))
    before = tuple(pose.homogeneous.copy() for pose in policy.robot.data.oMi)
    assert policy._entry_reference_ready(state) is ready
    for expected, pose in zip(before, policy.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(expected, pose.homogeneous)


def test_fixed_parked_hand_quarter_is_independent_of_current_reference_tracking(entering):
    policy, _, _ = entering
    positions = policy.robot.positions(policy.transfer_path.current_q)
    policy.transfer_path._current_q = policy.robot.configuration({**positions,
        "right_x": positions["right_x"]+.0004})
    actual = {**positions, "right_x": positions["right_x"]+.0006}
    raw = policy.robot.configuration(actual)
    assert policy.planner.geometry_deviation(raw, policy.transfer_path.current_q) < .0005
    assert fixtures.follow(entering, .1, actual=actual, issued=actual)
    assert policy.transfer_path.index == 1 and policy.last_progress == 0.


def test_reference_holding_inactive_drift_and_score_improvement_do_not_renew_deadline(entering):
    policy, _, _ = entering
    current = policy.robot.positions(policy.transfer_path.current_q)
    first = {**current, "left_x": current["left_x"]-.0045}
    later = {**current, "left_x": current["left_x"]-.0041, "grip": current["grip"]+.00001}
    policy.best_error = 1e6
    fixtures.follow(entering, .1, actual=first, issued=first)
    fixtures.follow(entering, .2, actual=later, issued=later)
    assert policy.last_progress == 0. and policy.best_error == 1e6
    with pytest.raises(RuntimeError, match="enter stalled"):
        fixtures.follow(entering, max(5., 100*policy.config.dt)+.01, actual=later, issued=later)
    assert policy.transfer_path.index == 1 and policy.last_progress == 0.


def test_hard_measured_hold_is_not_replaced_by_a_reference_pause(entering):
    policy, _, _ = entering
    actual = policy.robot.positions(policy.transfer_path.current_q)
    actual["right_x"] += .0021
    with pytest.raises(RuntimeError, match="measured world hold exceeded tolerance"):
        fixtures.follow(entering, .1, actual=actual, issued=actual)
    assert policy.transfer_path.index == 1


def test_an_unready_final_entry_reference_remains_nonempty(entering):
    policy, _, _ = entering
    final = policy.robot.positions(policy.transfer_path.configurations[-1])
    policy.transfer_path.index = policy.transfer_path.sample_count
    policy.transfer_path._current_q = policy.robot.configuration({**final, "right_x": final["right_x"]+.0004})
    actual = {**final, "right_x": final["right_x"]+.0006}
    assert fixtures.follow(entering, .1, actual=actual, issued=actual)
    assert policy.transfer_path.complete and policy.waypoints and policy.transfer_command_q is not None
    assert policy.phase == "enter" and policy.last_progress == 0.


def reserve_failure(entering, raw_offset, increment):
    policy, observed, _ = entering
    robot = policy.robot
    actual = {**observed.positions, "right_x": observed.positions["right_x"]+raw_offset}
    previous = {**observed.positions, "right_x": observed.positions["right_x"]+.003}
    proposed = {**previous, "right_x": previous["right_x"]+increment}
    state = replace(observed, positions=actual)
    start = robot.configuration(actual)
    robot.update(start)
    before = tuple(pose.homogeneous.copy() for pose in robot.data.oMi)
    try:
        return policy._transfer_command_failure(
            state, start, robot.configuration(proposed), state.hinge_pose, state.hinge_axis, state.obstacles,
            reference_q=robot.configuration(observed.positions), previous_command_q=robot.configuration(previous),
        )
    finally:
        for expected, pose in zip(before, robot.data.oMi, strict=True):
            np.testing.assert_array_equal(expected, pose.homogeneous)


@pytest.mark.parametrize("increment, accepted", [(0., True), (.0004, True), (.0008, False)])
def test_new_drive_reserve_preserves_static_preload_and_rejects_large_new_offsets(entering, increment, accepted):
    reason = reserve_failure(entering, 0., increment)
    assert (reason is None) is accepted
    if not accepted:
        assert reason.endswith("entry_steady_drive_reserve")


@pytest.mark.parametrize("increment, accepted", [(-.0004, True), (-.0001, True), (0., True), (.0001, False)])
def test_outside_quarter_allows_only_strictly_inward_nonzero_corrections(entering, increment, accepted):
    reason = reserve_failure(entering, .0008, increment)
    assert (reason is None) is accepted
    if not accepted:
        assert reason.endswith("entry_steady_drive_reserve")


def test_unrelated_positive_motion_cannot_refresh_an_outside_quarter_hand(entering):
    policy, observed, _ = entering
    actual = {**observed.positions, "right_x": observed.positions["right_x"]+.0008}
    previous = {**observed.positions, "right_x": observed.positions["right_x"]+.003}
    proposed = {**previous, "left_x": previous["left_x"]+.0001}
    state = replace(observed, positions=actual)
    reason = policy._transfer_command_failure(
        state, policy.robot.configuration(actual), policy.robot.configuration(proposed),
        state.hinge_pose, state.hinge_axis, state.obstacles,
        reference_q=policy.robot.configuration(observed.positions),
        previous_command_q=policy.robot.configuration(previous),
    )
    assert reason.endswith("entry_steady_drive_reserve")


def test_real_feedback_backtracks_the_new_reserve_without_committing_rejected_history(entering):
    policy, observed, limits = entering
    policy.config = replace(policy.config, dt=.1)
    robot = policy.robot
    raw_positions = {**observed.positions, "right_x": observed.positions["right_x"]+.0002}
    previous_positions = {**observed.positions, "right_x": observed.positions["right_x"]+.003}
    old_nominal = robot.configuration({**observed.positions, "right_x": observed.positions["right_x"]-.0004})
    nominal = robot.configuration({**observed.positions, "right_x": observed.positions["right_x"]+.0004})
    raw, previous = robot.configuration(raw_positions), robot.configuration(previous_positions)
    state = replace(observed, positions=raw_positions)
    tracker = FeedbackJointTracker(robot, policy.config, limits["velocity"], previous, old_nominal)
    attempts = []

    def guard(candidate):
        np.testing.assert_array_equal(tracker.command_q, previous)
        np.testing.assert_array_equal(tracker.reference_q, old_nominal)
        reason = policy._transfer_command_failure(
            state, raw, candidate, state.hinge_pose, state.hinge_axis, state.obstacles,
            reference_q=nominal, previous_command_q=previous,
        )
        attempts.append((candidate.copy(), reason))
        return reason

    accepted = tracker.step(nominal, raw, policy._body_holds(raw_positions),
                            policy.planner, state.obstacles, command_guard=guard)
    assert len(attempts) == 3 and attempts[0][1].endswith("entry_steady_drive_reserve")
    assert attempts[1][1] is attempts[2][1] is None
    assert robot.positions(accepted)["right_x"] == pytest.approx(previous_positions["right_x"]+.00028)
    np.testing.assert_array_equal(tracker.command_q, accepted)
    np.testing.assert_array_equal(tracker.reference_q, nominal)
    assert not accepted.flags.writeable and policy.planner.planning_runs == 0
    assert policy.last_progress == 0. and policy.transfer_path.index == 1
    robot.update(raw)


def test_timed_hold_checks_fresh_held_geometry_and_default_resume(setup):
    robot, config, limits = setup
    path = TimedJointPath(robot, timing.plan(timing.q_at(robot), timing.q_at(robot, slide=.1)), limits, config)
    planner = timing.RecordingPlanner(robot)
    actual = timing.q_at(robot, jaw=.001)
    robot.update(actual)
    expected_fk = robot.pose("wrist").homogeneous.copy()
    returned = path.advance(actual, (), {"jaw": .001}, planner, 0., allow_advance=False)
    assert path.index == 0 and robot.positions(returned)["jaw"] == .001
    assert planner.segment_modes == [False, True]
    np.testing.assert_array_equal(robot.pose("wrist").homogeneous, expected_fk)
    path.advance(actual, (), {"jaw": .001}, planner, config.dt)
    assert path.index == 1


def test_timed_hold_preserves_collision_failure_and_original_tracking_timeout(setup):
    robot, config, limits = setup
    path = TimedJointPath(robot, timing.plan(timing.q_at(robot), timing.q_at(robot, slide=.1)), limits, config)
    actual = timing.q_at(robot)
    rejected = timing.RecordingPlanner(robot, statuses=(None, "blocked"))
    with pytest.raises(RuntimeError, match="segment rejected: blocked"):
        path.advance(actual, (), {}, rejected, 0., allow_advance=False)
    assert path.index == 0 and path._last_timestamp is None
    lag = timing.RecordingPlanner(robot, error=.005)
    path.advance(actual, (), {}, lag, 0., allow_advance=False)
    with pytest.raises(RuntimeError, match="tracking timeout"):
        path.advance(actual, (), {}, lag, max(5., 100*config.dt), allow_advance=False)
    assert path.index == 0
