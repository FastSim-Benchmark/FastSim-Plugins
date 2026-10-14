"""Measured reserve precedes the one fixed unloading goal, never unsafe recovery."""

from copy import copy
from dataclasses import replace

import pytest
from tests.task import test_release_clearance_admission as physical
from tests.task import test_serial_prepared_command as prepared_fixtures
from tests.task import test_serial_release_unloading as fixtures

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
body_policy = fixtures.body_policy
unloading_case = fixtures.unloading_case
controller = prepared_fixtures.controller
prepared = prepared_fixtures.prepared
physical_case = physical.physical_case


def move_handle(observed, displacement):
    handle = observed.obstacles[1]
    pose = handle.pose.copy()
    pose.translation += pose.rotation@np.array([displacement, 0., 0.])
    return replace(observed, obstacles=(observed.obstacles[0], replace(handle, pose=pose)))


def begin_reserve(case, gap=.0021):
    policy, observed = case
    first = move_handle(replace(observed, timestamp=policy.config.dt), gap-.0025)
    result = fixtures.update(policy, first, fixtures.issued_with_preload(first))
    assert policy._release_reserve_pending and policy._release_reserve_opening
    assert not policy.release_unloading and policy._release_unload_goal_world is None
    assert policy.handle_clearance == pytest.approx(gap)
    return policy, first, result


@pytest.mark.parametrize("gap", [.0021, .0025, .0039])
def test_clear_but_unreserved_hand_keeps_original_holds_and_requests_strict_opening(unloading_case, gap):
    policy, _observed = unloading_case
    hold, waiting = policy.hold.homogeneous.copy(), policy.waiting_world.homogeneous.copy()
    carrier, clock = dict(policy.carrier_positions), policy.release.progress_time
    policy, first, result = begin_reserve(unloading_case, gap)
    assert policy.phase == "release" and not policy.primary_cleared and not policy.release_path_clear
    assert policy.release_targets["grip"] == pytest.approx(first.positions["grip"]+.0005)
    assert policy.release.progress_time == clock and policy._release_unload_progress_time is None
    np.testing.assert_array_equal(policy.hold.homogeneous, hold)
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)
    assert policy.carrier_positions == carrier
    assert result[2][1].allowed_frames & set(policy.pull.contact_frames)
    runs = policy.planner.planning_runs
    fresh = replace(first, timestamp=first.timestamp+policy.config.dt)
    fixtures.update(policy, fresh, fixtures.issued_with_preload(fresh))
    assert policy.planner.planning_runs == runs and policy._release_reserve_pending
    assert not policy.raw_partial_release_clear and not policy.release_path_clear
    assert policy.release.progress_time == clock and policy.release._last_time == first.timestamp


@pytest.mark.parametrize("gap", [.004, .0042])
def test_raw_reserve_boundary_starts_original_fixed_unload_once(unloading_case, gap):
    policy, observed = unloading_case
    first = move_handle(replace(observed, timestamp=policy.config.dt), gap-.0025)
    fixtures.update(policy, first, fixtures.issued_with_preload(first))
    assert policy.handle_clearance >= policy.config.safe_distance+policy.config.alignment_tolerance_m
    assert policy.release_unloading and not policy._release_reserve_pending
    goal = policy._release_unload_goal_world.homogeneous.copy()
    fresh = replace(first, timestamp=first.timestamp+policy.config.dt)
    fixtures.update(policy, fresh, fixtures.issued_with_preload(fresh))
    np.testing.assert_array_equal(policy._release_unload_goal_world.homogeneous, goal)


def test_pending_reserve_gets_fresh_compound_before_one_unload_goal(unloading_case):
    policy, first, _ = begin_reserve(unloading_case)
    runs = policy.planner.planning_runs
    ready = move_handle(replace(first, timestamp=first.timestamp+policy.config.dt), .0021)
    fixtures.update(policy, ready, fixtures.issued_with_preload(ready))
    assert policy.planner.planning_runs > runs
    assert policy._release_compound_capture_time == ready.timestamp
    assert policy.release_unloading and not policy._release_reserve_pending
    assert policy._release_unload_progress_time is None and policy.release.progress_time == policy.release._started


def test_already_ready_driver_can_withdraw_without_unrelated_raw_reserve(unloading_case):
    policy, observed = unloading_case
    first = move_handle(replace(observed, timestamp=policy.config.dt), -.0004)
    issued = fixtures.issued_with_preload(first, -.004)
    fixtures.assert_issued_handle_reserve(policy, first, issued)
    assert policy._issued_release_handle_ready(policy.robot.configuration(issued), first.obstacles)
    fixtures.update(policy, first, issued)
    assert policy.handle_clearance == pytest.approx(.0021)
    assert policy.release_drive_ready and policy.phase == "withdraw"
    assert not policy._release_reserve_pending and not policy.release_unloading


def test_reserve_quiet_pause_retains_strict_lifecycle_and_original_deadline(unloading_case):
    policy, first, _ = begin_reserve(unloading_case)
    panel = replace(first.obstacles[0], angular_velocity=np.array([0., .1, 0.]))
    fresh = replace(first, timestamp=first.timestamp+policy.config.dt,
                    obstacles=(panel, first.obstacles[1]))
    clock, runs = policy.release.progress_time, policy.planner.planning_runs
    fixtures.update(policy, fresh, fixtures.issued_with_preload(fresh))
    assert policy._release_reserve_pending and not policy._release_reserve_opening
    assert policy.release_targets == {"grip": fresh.positions["grip"]}
    assert policy.planner.planning_runs == runs and policy.release.progress_time == clock
    late = replace(fresh, timestamp=clock+max(5., 100*policy.config.dt)+.001)
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        fixtures.update(policy, late, fixtures.issued_with_preload(late))
    assert policy._release_reserve_pending and policy._release_unload_goal_world is None


def test_pending_stage_does_not_recover_from_native_failing_1946_mm_gap(unloading_case):
    policy, first, _ = begin_reserve(unloading_case)
    fresh = move_handle(replace(first, timestamp=first.timestamp+policy.config.dt), .00194609826101144-.0021)
    with pytest.raises(RuntimeError, match="measured reserve clearance invalidated"):
        fixtures.update(policy, fresh, fixtures.issued_with_preload(fresh))
    assert policy.handle_clearance == pytest.approx(.00194609826101144)
    assert not policy.raw_partial_release_clear and not policy.release_path_clear
    assert policy._release_reserve_pending and not policy.primary_cleared
    assert policy._release_unload_goal_world is None and not policy._release_reserve_opening


def test_original_unload_failure_exports_its_fresh_gap_not_the_previous_one(unloading_case):
    policy, first, _ = fixtures.start_unloading(unloading_case)
    fresh = move_handle(replace(first, timestamp=first.timestamp+policy.config.dt), .00194609826101144-.0045)
    with pytest.raises(RuntimeError, match="withdrawal clearance invalidated during unloading"):
        fixtures.update(policy, fresh, fixtures.issued_with_preload(fresh))
    assert policy.handle_clearance == pytest.approx(.00194609826101144)
    assert not policy.raw_partial_release_clear and not policy.release_path_clear
    assert policy.release_unloading and not policy.primary_cleared


def test_current_geometry_observation_does_not_advance_incremental_release(unloading_case):
    policy, observed = unloading_case
    release = policy.release
    before = (release._last_time, release._last_observed_time, release.progress_time,
              dict(release.targets), dict(release._progress_positions), release.path_clear)
    shared = policy.robot.pose(policy.pull.frame).homogeneous.copy()
    gaps = release._measure_clearance(observed.positions, observed.obstacles)
    assert min(gaps[0]) == pytest.approx(.0025)
    assert (release._last_time, release._last_observed_time, release.progress_time,
            dict(release.targets), dict(release._progress_positions), release.path_clear) == before
    np.testing.assert_array_equal(policy.robot.pose(policy.pull.frame).homogeneous, shared)


@pytest.fixture
def reserve_physical_case(physical_case):
    execution, policy, observed, calls = physical_case
    policy.release_unloading = policy.release_clearance_opening = False
    policy._release_reserve_pending = policy._release_reserve_opening = True
    policy._release_unload_goal_world = None
    policy._release_unload_progress_time = None
    policy.release.progress_time = observed.timestamp
    policy.reference_world = observed.world_from_model.copy()
    policy.hold = execution.robot.pose(policy.pull.frame).copy()
    pose = execution.robot.pose("finger").copy()
    pose.translation += pose.rotation@np.array([.0085, 0., 0.])
    observed = replace(observed, obstacles=(observed.obstacles[0], replace(observed.obstacles[1], pose=pose)))
    return execution, policy, observed, calls


def test_reserve_sdk_uses_same_125_um_cap_and_strict_handle_sweep(reserve_physical_case):
    _execution, policy, observed, calls = reserve_physical_case
    result = physical.admit(reserve_physical_case)
    assert result["grip"] == pytest.approx(observed.positions["grip"]+.000125)
    assert len(calls) == 1 and calls[0][2] is False
    assert policy._release_unload_goal_world is None and policy._release_unload_progress_time is None
    assert policy.release.progress_time == observed.timestamp


@pytest.mark.parametrize("failure", ["waiting", "carrier", "door", "quiet", "deadline"])
def test_reserve_sdk_preserves_existing_fresh_hold_and_clock_guards(reserve_physical_case, failure):
    execution, policy, observed, calls = reserve_physical_case
    positions = dict(observed.positions)
    if failure == "waiting":
        positions["left_x"] += execution.config.alignment_tolerance_m+.0001
    elif failure == "carrier":
        positions["carrier_x"] += .0021
        positions["left_x"] -= .0021
        positions["right_x"] -= .0021
    fresh = replace(observed, positions=positions)
    if failure == "door":
        fresh = replace(fresh, measured_angle=observed.measured_angle+.03)
    elif failure == "quiet":
        fresh = replace(fresh, obstacles=(replace(fresh.obstacles[0], angular_velocity=np.array([0., 1., 0.])),
                                           fresh.obstacles[1]))
    elif failure == "deadline":
        fresh = replace(fresh, timestamp=observed.timestamp+max(5., 100*execution.config.dt)+.001)
    assert physical.admit(reserve_physical_case, fresh) == {"grip": fresh.positions["grip"]}
    assert not calls and policy._release_reserve_pending


def test_rejected_strict_opening_holds_without_new_clock_or_goal(reserve_physical_case):
    execution, policy, observed, calls = reserve_physical_case
    execution._release_opening.admit = lambda *args, **kwargs: False
    assert physical.admit(reserve_physical_case) == {"grip": observed.positions["grip"]}
    assert policy.release.progress_time == observed.timestamp
    assert policy._release_unload_goal_world is None and policy._release_reserve_pending
    assert not calls and not policy.primary_cleared


def test_reserve_sdk_uses_original_world_hold_across_a_fresh_model_chart(reserve_physical_case):
    execution, policy, observed, calls = reserve_physical_case
    robot = execution.robot
    original_hold = policy.reference_world*policy.hold
    # The stored C0 reference chart differs legally from this physical capture.
    # Preserve the exact world anchor; do not compare coordinates across charts.
    change = pin.SE3(pin.exp3(np.array([0., 0., .9*execution.config.alignment_tolerance_rad])),
                     np.array([0., .0019, 0.]))
    policy.reference_world = observed.world_from_model*change
    policy.hold = policy.reference_world.inverse()*original_hold
    anchored = (policy.reference_world*policy.hold).homogeneous.copy()
    robot.update(robot.configuration(observed.positions))
    actual = robot.pose(policy.pull.frame).copy()
    fresh = observed
    np.testing.assert_allclose((fresh.world_from_model*actual).homogeneous, original_hold.homogeneous, atol=1e-15)
    assert np.linalg.norm(actual.translation-policy.hold.translation) > execution.config.alignment_tolerance_m
    reference = execution.command_q.copy()
    result = physical.admit(reserve_physical_case, fresh)
    assert result["grip"] == pytest.approx(fresh.positions["grip"]+.000125)
    assert len(calls) == 1 and calls[0][2] is False
    np.testing.assert_array_equal(execution.command_q, reference)
    np.testing.assert_array_equal((policy.reference_world*policy.hold).homogeneous, anchored)
    np.testing.assert_allclose(anchored, original_hold.homogeneous, atol=1e-15)


@pytest.mark.parametrize("axis", ["translation", "rotation"])
def test_reserve_sdk_does_not_hide_real_world_hold_drift(reserve_physical_case, axis):
    execution, policy, observed, calls = reserve_physical_case
    root = observed.world_from_model.copy()
    if axis == "translation":
        root.translation += np.array([.0021, 0., 0.])
    else:
        root.rotation = root.rotation@pin.exp3(np.array([0., 0., execution.config.alignment_tolerance_rad+.001]))
    fresh = replace(observed, world_from_model=root)
    assert physical.admit(reserve_physical_case, fresh) == {"grip": fresh.positions["grip"]}
    assert not calls and policy._release_reserve_pending


def test_reserve_range_exhaustion_is_explicit_without_creating_a_goal(unloading_case):
    policy, first, _ = begin_reserve(unloading_case)
    exhausted = replace(first, timestamp=first.timestamp+policy.config.dt,
                        positions={**first.positions, "grip": policy.pull.open_joints["grip"]})
    policy.robot.update(policy.robot.configuration(exhausted.positions))
    pose = policy.robot.pose("finger").copy()
    pose.translation += pose.rotation@np.array([.0081, 0., 0.])
    exhausted = replace(exhausted, obstacles=(exhausted.obstacles[0], replace(exhausted.obstacles[1], pose=pose)))
    with pytest.raises(RuntimeError, match="reserve opening exhausted"):
        fixtures.update(policy, exhausted, fixtures.issued_with_preload(exhausted))
    assert policy._release_reserve_pending and policy._release_unload_goal_world is None


def test_fresh_raw_reserve_completion_holds_instead_of_requesting_another_sdk_step(reserve_physical_case):
    execution, policy, observed, calls = reserve_physical_case
    ready = move_handle(observed, .002)
    assert physical.admit(reserve_physical_case, ready) == {"grip": ready.positions["grip"]}
    assert not calls and execution.diagnostics["release_opening_status"] == "raw_reserve_already_clear"
    assert policy._release_reserve_pending and policy._release_unload_goal_world is None


@pytest.mark.parametrize("gap", [.0025, .00194609826101144])
def test_retained_reserve_command_keeps_strict_raw_and_nominal_admission(prepared, gap):
    execution, original_policy, observed, _, _, _, _ = prepared
    robot = execution.robot
    robot.update(robot.configuration(observed.positions))
    handle_pose = robot.pose("finger").copy()
    handle_pose.translation += handle_pose.rotation@np.array([.006+gap, 0., 0.])
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    obstacles=(observed.obstacles[0], replace(observed.obstacles[1], pose=handle_pose)))
    frozen = execution._prepared_command
    policy = copy(frozen.policy)
    policy.release_unloading = policy.release_clearance_opening = False
    policy._release_reserve_pending = policy._release_reserve_opening = True
    policy.hold = robot.pose(policy.pull.frame).copy()
    policy.reference_world = observed.world_from_model.copy()
    policy._release_unload_goal_world = None
    execution._prepared_command = replace(frozen, policy=policy)
    before = prepared_fixtures.history(original_policy)
    if gap < execution.config.safe_distance:
        with pytest.raises(RuntimeError, match="measured reserve clearance invalidated"):
            prepared_fixtures.revalidate(execution, fresh)
    else:
        assert prepared_fixtures.revalidate(execution, fresh).phase == "release"
    assert prepared_fixtures.history(original_policy) == before
