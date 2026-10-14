"""A reached fixed unloading goal can request bounded, separately admitted opening."""

from dataclasses import replace

import pytest
from tests.task import test_serial_release_unloading as fixtures

from fastsim_plugin_mission.task.motions.incremental_release import IncrementalRelease

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
body_policy = fixtures.body_policy
unloading_case = fixtures.unloading_case


@pytest.fixture
def opening_case(unloading_case):
    policy, first, _ = fixtures.start_unloading(unloading_case)
    quiet = fixtures.observe_quiet_window(policy, first)
    aligned = replace(quiet, timestamp=quiet.timestamp+policy.config.dt,
                      positions={**quiet.positions, "right_x": first.positions["right_x"]-.004})
    # The actual hand clears, but this existing loaded arm reference remains
    # inside the handle's strict margin under its original grasp permission.
    issued_arm = aligned.positions["right_x"]+.006
    result = fixtures.update(policy, aligned, {**aligned.positions, "right_x": issued_arm})
    assert policy.release_clearance_opening and not policy.release_drive_ready
    return policy, first, aligned, issued_arm, result


def update(policy, observed, issued_arm):
    return fixtures.update(policy, observed, {**observed.positions, "right_x": issued_arm})


def test_reached_fixed_goal_requests_one_measured_increment_without_releasing_the_grasp(opening_case):
    policy, _, aligned, issued_arm, result = opening_case
    goal = policy._release_unload_goal_world.homogeneous.copy()
    carrier = dict(policy.carrier_positions)
    waiting = policy.waiting_world.homogeneous.copy()
    runs = policy.planner.planning_runs
    assert policy._release_unload_goal_reached(aligned)
    assert policy.release_targets == {"grip": pytest.approx(aligned.positions["grip"]+.0005)}
    assert policy.plan_status == "release_unloading_clearance_opening"
    assert policy.phase == "release" and policy.release_unloading and not policy.primary_cleared
    assert policy.raw_partial_release_clear and not policy.release_path_clear
    assert result[2][1].allowed_frames & set(policy.pull.contact_frames)
    later = replace(aligned, timestamp=aligned.timestamp+policy.config.dt)
    update(policy, later, issued_arm)
    assert policy.release_targets["grip"] == pytest.approx(aligned.positions["grip"]+.0005)
    assert policy.carrier_positions == carrier and policy.planner.planning_runs == runs
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)
    np.testing.assert_array_equal(policy._release_unload_goal_world.homogeneous, goal)


def test_goal_gate_uses_this_capture_instead_of_the_previous_raw_search_state(opening_case):
    policy, first, aligned, _, _ = opening_case
    policy._release_search_positions = aligned.positions
    missing = replace(aligned, positions=first.positions)
    goal = policy._release_unload_goal_world.homogeneous.copy()
    assert not policy._release_unload_goal_reached(missing)
    assert policy._release_unload_goal_reached(missing, measured_positions=aligned.positions)
    expected = policy.robot.pose(policy.pull.frame).homogeneous.copy()
    policy.robot.update(policy.robot.configuration(missing.positions))
    np.testing.assert_array_equal(policy.robot.pose(policy.pull.frame).homogeneous, expected)
    np.testing.assert_array_equal(policy._release_unload_goal_world.homogeneous, goal)


@pytest.mark.parametrize("scale, reached", [(.95, True), (1.05, False)])
def test_goal_gate_checks_complete_orientation_in_the_fresh_world_chart(opening_case, scale, reached):
    policy, _, aligned, _, _ = opening_case
    policy.robot.update(policy.robot.configuration(aligned.positions))
    actual = policy.robot.pose(policy.pull.frame)
    rotation = pin.rpy.rpyToMatrix(0., 0., scale*policy.config.alignment_tolerance_rad)
    root = pin.SE3(rotation, policy._release_unload_goal_world.translation-rotation@actual.translation)
    fresh = replace(aligned, world_from_model=root)
    goal = policy._release_unload_goal_world.homogeneous.copy()
    assert policy._release_unload_goal_reached(fresh) is reached
    np.testing.assert_array_equal(policy._release_unload_goal_world.homogeneous, goal)


@pytest.mark.parametrize("condition", ["goal", "quiet"])
def test_lost_goal_or_quiet_window_pauses_opening_without_new_planning(opening_case, condition):
    policy, _, aligned, issued_arm, _ = opening_case
    fresh = replace(aligned, timestamp=aligned.timestamp+policy.config.dt)
    if condition == "goal":
        fresh = replace(fresh, positions={**fresh.positions, "right_x": fresh.positions["right_x"]+.0021})
    else:
        panel = replace(fresh.obstacles[0], angular_velocity=np.array([0., .1, 0.]))
        fresh = replace(fresh, obstacles=(panel, fresh.obstacles[1]))
    clock = policy._release_unload_progress_time
    baseline = dict(policy._release_clearance_opening_positions)
    runs = policy.planner.planning_runs
    update(policy, fresh, issued_arm)
    assert not policy.release_clearance_opening and policy.release_unloading
    assert policy.release_targets == {"grip": fresh.positions["grip"]}
    assert not policy.primary_cleared and not policy.release_path_clear
    assert policy._release_unload_progress_time == clock
    assert policy._release_clearance_opening_positions == baseline and policy.planner.planning_runs == runs


def test_true_opening_progress_is_the_only_recovery_clock_authority(opening_case):
    policy, _first, aligned, issued_arm, _ = opening_case
    start = policy._release_unload_progress_time
    old_release_clock = policy.release.progress_time
    assert start == aligned.timestamp, "The actual preceding wrist step is credited before selecting opening."
    assert old_release_clock == policy.release._started, "Local clearance alone is not measured jaw progress."
    unchanged = replace(aligned, timestamp=aligned.timestamp+.2)
    update(policy, unchanged, issued_arm)
    assert policy._release_unload_progress_time == start
    assert policy.release.progress_time == old_release_clock
    actual = replace(unchanged, timestamp=unchanged.timestamp+.2,
                     positions={**unchanged.positions, "grip": unchanged.positions["grip"]+.0002})
    update(policy, actual, issued_arm)
    assert policy._release_unload_progress_time == actual.timestamp
    assert policy._release_clearance_opening_positions["grip"] == actual.positions["grip"]
    assert policy.release_targets["grip"] == pytest.approx(actual.positions["grip"]+.0005)


@pytest.mark.parametrize("change", ["unchanged", "reverse", "noise", "other_axis"])
def test_targets_elapsed_time_and_nondriver_motion_cannot_renew_recovery(opening_case, change):
    policy, _, aligned, issued_arm, _ = opening_case
    clock = policy._release_unload_progress_time
    deadline = max(5., 100*policy.config.dt)
    positions = dict(aligned.positions)
    if change == "reverse":
        positions["grip"] -= .0002
    elif change == "noise":
        positions["grip"] += .00002
    elif change == "other_axis":
        positions["left_x"] += .00015
    policy.release_targets["grip"] += .001
    late = replace(aligned, timestamp=clock+deadline+.01, positions=positions)
    with pytest.raises(RuntimeError, match="preload unloading stalled"):
        update(policy, late, issued_arm)
    assert policy._release_unload_progress_time == clock
    assert not policy.primary_cleared


def test_new_actual_opening_is_observed_before_the_existing_deadline_gate(opening_case):
    policy, _, aligned, issued_arm, _ = opening_case
    late = replace(aligned, timestamp=policy._release_unload_progress_time+max(5., 100*policy.config.dt)+.01,
                   positions={**aligned.positions, "grip": aligned.positions["grip"]+.0002})
    update(policy, late, issued_arm)
    assert policy._release_unload_progress_time == late.timestamp and policy.release_unloading
    assert not policy.release_clearance_opening and policy.release_targets == {"grip": late.positions["grip"]}


def test_exhausted_opening_range_is_an_explicit_refusal(opening_case):
    policy, _, aligned, issued_arm, _ = opening_case
    full = replace(aligned, timestamp=aligned.timestamp+policy.config.dt,
                   positions={**aligned.positions, "grip": .04})
    policy.robot.update(policy.robot.configuration(full.positions))
    handle = replace(full.obstacles[1], pose=policy.robot.pose(policy.pull.frame))
    handle.pose.translation += handle.pose.rotation@np.array([.013, 0., 0.])
    full = replace(full, obstacles=(full.obstacles[0], handle))
    with pytest.raises(RuntimeError, match="exhausted its authored jaw range"):
        update(policy, full, issued_arm)
    assert not policy.primary_cleared and not policy.release_path_clear
    assert policy.release_targets == {"grip": full.positions["grip"]}


def test_driver_clearance_still_requires_a_fresh_complete_compound(opening_case):
    policy, _, aligned, _, _ = opening_case
    runs = policy.planner.planning_runs
    clear = replace(aligned, timestamp=aligned.timestamp+policy.config.dt)
    update(policy, clear, clear.positions["right_x"]+.0003)
    assert policy.planner.planning_runs > runs
    assert policy._release_compound_capture_time == clear.timestamp
    assert policy.phase == "withdraw" and policy.primary_cleared and policy.release_path_clear
    assert not policy.release_clearance_opening and not policy.release_unloading
    assert policy.carrier_positions and not policy.wholebody_withdrawal_certified


@pytest.mark.parametrize("limit, measured, expected", [(.04, .012, .0125), (0., .012, .0115),
                                                       (.04, .0399, .04), (.04, .04, None)])
def test_opening_proposals_keep_the_original_direction_step_and_limit(
    unloading_case, limit, measured, expected,
):
    policy, observed = unloading_case
    release = IncrementalRelease(policy.config, policy.motion, policy.robot,
                                 replace(policy.pull, open_joints={"grip": limit}))
    observed = replace(observed, positions={**observed.positions, "grip": measured})
    release.start(observed)
    clock, baseline, raw = release.progress_time, dict(release._progress_positions), dict(observed.positions)
    targets = release._next_opening_targets(observed)
    assert targets == ({} if expected is None else {"grip": pytest.approx(expected)})
    assert release.progress_time == clock and release._progress_positions == baseline and observed.positions == raw


def test_opening_proposals_reject_nonfinite_measurements_without_mutating_history(unloading_case):
    policy, observed = unloading_case
    before = policy.release.progress_time
    invalid = replace(observed, positions={**observed.positions, "grip": float("nan")})
    with pytest.raises(ValueError, match="finite measured gripper positions"):
        policy.release._next_opening_targets(invalid)
    assert policy.release.progress_time == before
