"""Actual opening progress follows the existing physical step, never a request."""

from dataclasses import replace

import pytest
from tests.task import test_serial_release_clearance_opening as clearance
from tests.task import test_serial_release_planning_time as clocks

from fastsim_plugin_mission.task.motions.incremental_release import IncrementalRelease

np = clocks.np
scene = clocks.scene
release_scene = clocks.release_scene
serial_scene = clocks.serial_scene
releasing_policy = clocks.releasing_policy
shared_carrier_scene = clearance.shared_carrier_scene
body_policy = clearance.body_policy
unloading_case = clearance.unloading_case
opening_case = clearance.opening_case
NATIVE_PROGRESS_M = -.014140105806291103-(-.014234991744160652)


def observation(observed, timestamp, opening):
    return replace(observed, timestamp=timestamp, positions={**observed.positions, "grip": opening})


def anchors(policy):
    return (policy.hold.homogeneous.copy(), policy.waiting_world.homogeneous.copy(),
            dict(policy.carrier_positions), policy.certified_angle,
            None if policy._release_unload_goal_world is None else policy._release_unload_goal_world.homogeneous.copy())


def assert_anchors(policy, saved):
    hold, waiting, carrier, angle, goal = saved
    np.testing.assert_array_equal(policy.hold.homogeneous, hold)
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)
    assert policy.carrier_positions == carrier and policy.certified_angle == angle
    if goal is None:
        assert policy._release_unload_goal_world is None
    else:
        np.testing.assert_array_equal(policy._release_unload_goal_world.homogeneous, goal)


def test_native_net_progress_matches_serial_physical_cap_while_generic_contract_is_unchanged(releasing_policy):
    policy, observed, _ = releasing_policy
    generic = IncrementalRelease(policy.config, policy.motion, policy.robot, policy.pull)
    generic.start(observed)
    assert policy.release._physical_opening_step("grip") == .000125
    assert generic._physical_opening_step("grip") == .0005
    assert .00003125 < NATIVE_PROGRESS_M < .000125
    # The old generic threshold would reject this actual accumulated movement.
    assert not (generic._physical_opening_step("grip")*.25 < NATIVE_PROGRESS_M)
    fresh = observation(observed, policy.config.dt, NATIVE_PROGRESS_M)
    assert policy.release.observe_progress(fresh)
    assert not generic.observe_progress(fresh)
    assert policy.release.progress_time == fresh.timestamp and generic.progress_time == observed.timestamp
    assert policy.release._progress_positions == {"grip": NATIVE_PROGRESS_M}
    # Numerical requests retain their established tolerance/4 authoring rule.
    assert policy.release._next_opening_targets(fresh) == generic._next_opening_targets(fresh)
    assert policy.release._next_opening_targets(fresh)["grip"] == pytest.approx(NATIVE_PROGRESS_M+.0005)


def test_generic_progress_retains_the_original_strict_125_micrometer_boundary(releasing_policy):
    policy, observed, _ = releasing_policy
    generic = IncrementalRelease(policy.config, policy.motion, policy.robot, policy.pull)
    generic.start(observed)
    boundary = observation(observed, policy.config.dt, .000125)
    assert not generic.observe_progress(boundary) and generic.progress_time == observed.timestamp
    above = observation(observed, 2*policy.config.dt, .000125000001)
    assert generic.observe_progress(above) and generic.progress_time == above.timestamp
    assert generic._physical_opening_fraction == .25


@pytest.mark.parametrize("change, progresses", [
    (0., False), (.000001, False), (.000031, False), (.00003125, False),
    (.000031250001, True), (NATIVE_PROGRESS_M, True),
])
def test_serial_physical_quarter_step_is_a_strict_actual_progress_boundary(releasing_policy, change, progresses):
    policy, observed, _ = releasing_policy
    release = policy.release
    fresh = observation(observed, policy.config.dt, observed.positions["grip"]+change)
    before = anchors(policy)
    fk = [pose.homogeneous.copy() for pose in policy.robot.data.oMi]
    assert release.observe_progress(fresh) is progresses
    assert release.progress_time == (fresh.timestamp if progresses else observed.timestamp)
    expected = fresh.positions["grip"] if progresses else observed.positions["grip"]
    assert release._progress_positions == {"grip": expected}
    assert fresh.positions == {**observed.positions, "grip": change}
    assert_anchors(policy, before)
    for expected, actual in zip(fk, policy.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(actual.homogeneous, expected)


def test_small_real_increments_accumulate_against_the_last_progress_observation(releasing_policy):
    policy, observed, _ = releasing_policy
    release = policy.release
    for index, change in enumerate((.00001, .00002, .00003125), 1):
        assert not release.observe_progress(observation(observed, index*policy.config.dt, change))
        assert release._progress_positions == {"grip": 0.} and release.progress_time == observed.timestamp
    fresh = observation(observed, 4*policy.config.dt, .000032)
    assert release.observe_progress(fresh)
    assert release.progress_time == fresh.timestamp and release._progress_positions == {"grip": .000032}
    assert not release.observe_progress(observation(observed, 5*policy.config.dt, .000033))
    assert release.observe_progress(observation(observed, 6*policy.config.dt, .000064))
    assert release._progress_positions == {"grip": .000064}


def test_duplicate_reverse_and_held_observations_cannot_refresh_or_move_the_baseline(releasing_policy):
    policy, observed, _ = releasing_policy
    release = policy.release
    progressed = observation(observed, policy.config.dt, NATIVE_PROGRESS_M)
    assert release.observe_progress(progressed)
    assert not release.observe_progress(observation(progressed, progressed.timestamp, 2*NATIVE_PROGRESS_M))
    for index, position in enumerate((NATIVE_PROGRESS_M, NATIVE_PROGRESS_M/2, NATIVE_PROGRESS_M+.00001), 2):
        assert not release.observe_progress(observation(observed, index*policy.config.dt, position))
        assert release.progress_time == progressed.timestamp
        assert release._progress_positions == {"grip": NATIVE_PROGRESS_M}


def test_authored_open_limit_exhaustion_cannot_refresh_on_held_or_reverse_motion(releasing_policy):
    policy, observed, _ = releasing_policy
    release = policy.release
    limit = policy.pull.open_joints["grip"]
    fresh = observation(observed, policy.config.dt, limit)
    assert release.observe_progress(fresh)
    for index, position in enumerate((limit, limit-.0001, limit), 2):
        assert not release.observe_progress(observation(observed, index*policy.config.dt, position))
        assert release.progress_time == fresh.timestamp and release._progress_positions == {"grip": limit}


def test_raw_capture_progress_remains_authoritative_over_a_larger_numerical_value(releasing_policy):
    policy, observed, _ = releasing_policy
    modeled = observation(observed, policy.config.dt, .0005)
    assert not policy.release.observe_progress(modeled, measured_positions=observed.positions)
    later = observation(modeled, 2*policy.config.dt, .0005)
    raw = {**observed.positions, "grip": NATIVE_PROGRESS_M}
    assert policy.release.observe_progress(later, measured_positions=raw)
    assert policy.release._progress_positions == {"grip": NATIVE_PROGRESS_M}


def test_late_native_sized_actual_progress_is_observed_before_timeout_and_search(releasing_policy, monkeypatch):
    policy, observed, planning = releasing_policy
    planning["enabled"] = False
    late = observation(clocks.delayed(policy, observed), clocks.delayed(policy, observed).timestamp, NATIVE_PROGRESS_M)
    saved = anchors(policy)
    searched = []

    def search(*args, **kwargs):
        searched.append(policy.release.progress_time)
        assert policy.release.progress_time == late.timestamp
        return None

    monkeypatch.setattr(policy, "_release_exit", search)
    clocks.update(policy, late)
    assert searched == [late.timestamp] and policy.phase == "release"
    assert policy.release_targets["grip"] == pytest.approx(NATIVE_PROGRESS_M+.0005)
    assert not policy.release_path_clear and not policy.primary_cleared
    assert_anchors(policy, saved)
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        clocks.update(policy, clocks.delayed(policy, late))
    assert searched == [late.timestamp] and policy.release.progress_time == late.timestamp


def test_host_confirmed_planning_credit_renews_only_after_real_progress_and_never_ratchets(releasing_policy):
    policy, observed, _ = releasing_policy
    saved = anchors(policy)
    first = clocks.first_plan(policy, observed)
    policy.note_planning_capture_held(first.timestamp)
    second = observation(clocks.delayed(policy, first), clocks.delayed(policy, first).timestamp, NATIVE_PROGRESS_M)
    clocks.update(policy, second)
    assert policy.release.progress_time == second.timestamp
    assert policy.release._progress_positions == {"grip": NATIVE_PROGRESS_M}
    policy.note_planning_capture_held(second.timestamp)
    third = clocks.delayed(policy, second)
    clocks.update(policy, third)
    assert policy.release.progress_time == third.timestamp
    marker = policy._release_planning_credit_marker
    policy.note_planning_capture_held(third.timestamp)
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        clocks.update(policy, clocks.delayed(policy, third))
    assert policy.release.progress_time == third.timestamp and policy._release_planning_credit_marker == marker
    assert policy._pending_held_release_plan is None
    assert_anchors(policy, saved)


def test_numerical_search_without_host_confirmation_cannot_credit_the_clock(releasing_policy):
    policy, observed, _ = releasing_policy
    first = clocks.first_plan(policy, observed)
    assert policy._release_planning_capture and policy._pending_held_release_plan is None
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        clocks.update(policy, clocks.delayed(policy, first))
    assert policy.release.progress_time == observed.timestamp


@pytest.mark.parametrize("change, progresses", [(0., False), (.000001, False), (.000031, False),
                                                (NATIVE_PROGRESS_M, True)])
def test_clearance_opening_uses_the_same_actual_floor_without_reanchoring(opening_case, change, progresses):
    policy, _, aligned, issued_arm, _ = opening_case
    saved = anchors(policy)
    before = policy._release_unload_progress_time
    baseline = dict(policy._release_clearance_opening_positions)
    runs = policy.planner.planning_runs
    fresh = observation(aligned, aligned.timestamp+policy.config.dt, aligned.positions["grip"]+change)
    clearance.update(policy, fresh, issued_arm)
    assert policy._release_unload_progress_time == (fresh.timestamp if progresses else before)
    assert policy._release_clearance_opening_positions == (dict(grip=fresh.positions["grip"])
                                                          if progresses else baseline)
    assert policy.release_unloading and not policy.primary_cleared and not policy.release_path_clear
    assert policy.planner.planning_runs == runs and policy.release._physical_opening_step("grip") == .000125
    assert_anchors(policy, saved)
