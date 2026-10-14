"""A retained direction prepares one checked local goal before full transfer."""

from dataclasses import replace

import pytest
from tests.task import test_serial_release_preunload_reserve as reserve
from tests.task import test_serial_release_route_proposal as proposal
from tests.task import test_serial_release_unloading as fixtures
from tests.task.test_serial_prepared_command import history

np = fixtures.np
pin = fixtures.pin
coal = fixtures.coal
Obstacle = fixtures.Obstacle
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
body_policy = fixtures.body_policy
unloading_case = fixtures.unloading_case


def prepare(case, *, pending=False):
    policy, observed = case
    observed = reserve.move_handle(observed, .002)
    proposal.attest_discarded_compound(policy, observed)
    policy._release_reserve_pending = pending
    fresh = replace(observed, timestamp=policy.config.dt)
    return policy, fresh, fixtures.issued_with_preload(fresh)


@pytest.mark.parametrize("pending", [False, True])
def test_host_proposal_with_raw_reserve_prepares_local_goal_without_full_search(
    unloading_case, monkeypatch, pending,
):
    policy, fresh, issued = prepare(unloading_case, pending=pending)
    proposal.forbid_search(policy, monkeypatch)
    before = (dict(policy.carrier_positions), policy.waiting_world.homogeneous.copy(), policy.withdrawal.copy())
    runs = policy.planner.planning_runs
    last_time = policy.release._last_time
    calls = []
    measured = policy.release._measure_withdrawal

    def inspect(positions, obstacles, vector):
        calls.append(vector.copy())
        return measured(positions, obstacles, vector)

    monkeypatch.setattr(policy.release, "_measure_withdrawal", inspect)
    fixtures.update(policy, fresh, issued)
    assert policy.handle_clearance == pytest.approx(.0045)
    assert policy.release_unloading and not policy._release_route_proposal_pending
    assert not policy._release_reserve_pending and not policy._release_reserve_opening
    assert not policy.release_drive_ready and not policy.primary_cleared and not policy.release_path_clear
    assert not policy.wholebody_withdrawal_certified and policy.carrier_positions == before[0]
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, before[1])
    np.testing.assert_array_equal(policy.withdrawal, before[2])
    displacement = policy._release_unload_goal_world.translation-policy._release_unload_start_world.translation
    assert np.linalg.norm(displacement) == pytest.approx(.004)
    np.testing.assert_array_equal(policy._release_unload_goal_world.rotation,
                                  policy._release_unload_start_world.rotation)
    np.testing.assert_allclose(calls[-1], fresh.world_from_model.rotation.T@displacement, atol=0., rtol=0.)
    assert len(calls) == (1 if pending else 2)
    assert policy.release._last_time == (last_time if pending else fresh.timestamp)
    assert policy._release_unload_progress_time is None and policy._release_unload_progress_distance == 0.
    assert policy.release_targets == {"grip": fresh.positions["grip"]}
    assert policy.planner.planning_runs == runs and not policy._release_planning_capture
    policy.note_planning_capture_held(fresh.timestamp)
    assert policy._pending_held_release_plan is None and not policy._release_route_proposal_pending
    goal = policy._release_unload_goal_world.homogeneous.copy()
    later = replace(fresh, timestamp=fresh.timestamp+policy.config.dt)
    fixtures.update(policy, later, fixtures.issued_with_preload(later))
    np.testing.assert_array_equal(policy._release_unload_goal_world.homogeneous, goal)
    assert policy._release_unload_progress_time == later.timestamp and policy.planner.planning_runs == runs


@pytest.mark.parametrize("mode", ["no_proposal", "issued_ready", "state_only"])
def test_without_preparation_gate_the_original_full_compound_is_required(unloading_case, monkeypatch, mode):
    policy, fresh, issued = prepare(unloading_case, pending=True)
    if mode == "no_proposal":
        policy._release_route_proposal_pending = False
    elif mode == "issued_ready":
        issued = fixtures.issued_with_preload(fresh, -.004)
    else:
        issued = None
    calls = []

    def unavailable(*args, **kwargs):
        calls.append(args[0].timestamp)
        raise RuntimeError("full compound still required")

    monkeypatch.setattr(policy, "_fresh_release_compound", unavailable)
    with pytest.raises(RuntimeError, match="full compound still required"):
        fixtures.update(policy, fresh, issued)
    assert calls == [fresh.timestamp]
    assert policy._release_unload_goal_world is None and not policy.release_unloading
    assert not policy.primary_cleared and policy.carrier_positions


def direct_case(case):
    policy, fresh, _ = prepare(case)
    policy._release_search_positions = fresh.positions
    policy._stationary(fresh, fresh.obstacles[0], 1.)
    policy.robot.update(policy.robot.configuration(fresh.positions))
    return policy, fresh


def start_checked(policy, observed):
    return policy._start_release_unload(observed, policy.robot.pose(policy.pull.frame), observed.obstacles,
                                        angular_room=policy.config.alignment_tolerance_m)


def assert_rejected_without_commit(policy, observed, reason):
    before = (history(policy), policy.release._last_time, dict(policy.release.targets), dict(policy.release_targets),
              dict(policy.carrier_positions), policy._release_route_proposal_pending,
              policy._release_reserve_pending, policy._release_reserve_opening, policy._release_unload_progress_time,
              policy._release_unload_progress_distance)
    robot = policy.robot
    robot.update(robot.configuration(observed.positions))
    poses = tuple(pose.homogeneous.copy() for pose in robot.data.oMi)
    with pytest.raises((RuntimeError, ValueError), match=reason):
        start_checked(policy, observed)
    assert before == (history(policy), policy.release._last_time,
                      dict(policy.release.targets), dict(policy.release_targets),
                      dict(policy.carrier_positions), policy._release_route_proposal_pending,
                      policy._release_reserve_pending, policy._release_reserve_opening,
                      policy._release_unload_progress_time, policy._release_unload_progress_distance)
    assert policy._release_unload_goal_world is policy._release_unload_start_world is None
    assert not policy.release_unloading and not policy.primary_cleared and not policy.wholebody_withdrawal_certified
    for expected, pose in zip(poses, robot.data.oMi, strict=True):
        np.testing.assert_array_equal(expected, pose.homogeneous)


@pytest.mark.parametrize("condition", ["handle", "other_scene", "limit", "waiting", "carrier", "door", "deadline"])
def test_direct_starter_validates_the_fresh_domain_before_writing_any_goal(unloading_case, condition):
    policy, observed = direct_case(unloading_case)
    reason = "measured state invalidated"
    if condition == "handle":
        observed = reserve.move_handle(observed, -.003)
    elif condition == "other_scene":
        blocker = Obstacle("raw_blocker", coal.Sphere(.003), policy.robot.pose("finger").copy())
        observed = replace(observed, obstacles=(*observed.obstacles, blocker))
    elif condition == "limit":
        observed = replace(observed, positions={**observed.positions, "right_x": 1.001})
    elif condition == "waiting":
        observed = replace(observed, positions={**observed.positions, "left_x": observed.positions["left_x"]+.0021})
    elif condition == "carrier":
        observed = replace(observed, positions={**observed.positions,
                           "carrier_x": observed.positions["carrier_x"]+.0021})
        reason = "shared carrier drift"
    elif condition == "door":
        observed = replace(observed, measured_angle=observed.measured_angle+.0021)
        reason = "original quiet angle budget"
    else:
        observed = replace(observed, timestamp=policy.release.progress_time+max(5., 100*policy.config.dt)+.01)
        reason = "gradual release stalled"
    policy._release_search_positions = observed.positions
    assert_rejected_without_commit(policy, observed, reason)


@pytest.mark.parametrize("speed", [float("nan"), float("inf"), .1])
def test_direct_starter_checks_actual_panel_speed_even_if_quiet_flags_are_true(unloading_case, speed):
    policy, observed = direct_case(unloading_case)
    panel = replace(observed.obstacles[0])
    # A provider can mutate the public DTO's array after its constructor
    # validation. The Mission entry boundary still rejects nonfinite speed.
    panel.angular_velocity[1] = speed
    observed = replace(observed, obstacles=(panel, observed.obstacles[1]))
    assert policy.door_quiet and policy.door_stationary
    assert_rejected_without_commit(policy, observed, "quiet captured door")


def test_local_tool_mid_interval_rejection_cannot_be_rescued_by_clear_endpoints(unloading_case):
    from fastsim_wholebody_qp.model import distance

    policy, observed = direct_case(unloading_case)
    robot = policy.robot
    vector = policy.withdrawal/np.linalg.norm(policy.withdrawal)*.004
    item = next(item for item in policy.pull_body_geometry if robot.model.frames[item.parentFrame].name == "finger")
    pose = robot.data.oMi[item.parentJoint]*item.placement
    blocker_pose = pose.copy()
    blocker_pose.translation += vector*.5+pose.rotation@np.array([0., .0048, 0.])
    blocker = Obstacle("local_mid_rim", coal.Sphere(.0001), blocker_pose)
    actual_gaps = []
    for fraction in (0., .5, 1.):
        moved = pose.copy()
        moved.translation += vector*fraction
        actual_gaps.append(float(distance(item.geometry, moved, blocker.shape, blocker.pose)[0]))
    assert actual_gaps[0] > .002 and actual_gaps[2] > .002 and actual_gaps[1] < .002
    observed = replace(observed, obstacles=(*observed.obstacles, blocker))
    assert_rejected_without_commit(policy, observed, "local unloading tool ray is uncertified")


def test_successful_local_proof_does_not_change_progress_clocks_or_fk(unloading_case):
    policy, observed = direct_case(unloading_case)
    robot = policy.robot
    before = (history(policy), policy.release._last_time, dict(policy.release.targets))
    poses = tuple(pose.homogeneous.copy() for pose in robot.data.oMi)
    start_checked(policy, observed)
    assert before == (history(policy), policy.release._last_time, dict(policy.release.targets))
    assert policy._release_unload_progress_time is None and not policy._release_route_proposal_pending
    for expected, pose in zip(poses, robot.data.oMi, strict=True):
        np.testing.assert_array_equal(expected, pose.homogeneous)
    goal = policy._release_unload_goal_world.homogeneous.copy()
    with pytest.raises(RuntimeError, match="already has its fixed world goal"):
        start_checked(policy, observed)
    np.testing.assert_array_equal(policy._release_unload_goal_world.homogeneous, goal)


def test_ready_local_unload_still_requires_fresh_complete_compound(unloading_case, monkeypatch):
    policy, fresh, issued = prepare(unloading_case, pending=True)
    proposal.forbid_search(policy, monkeypatch)
    fixtures.update(policy, fresh, issued)
    monkeypatch.undo()
    calls = []

    def reject(*args, **kwargs):
        calls.append(args[0].timestamp)
        raise RuntimeError("ready local unload still needs a fresh compound")

    monkeypatch.setattr(policy, "_fresh_release_compound", reject)
    later = replace(fresh, timestamp=fresh.timestamp+policy.config.dt)
    ready = fixtures.issued_with_preload(later, -.004)
    assert policy._issued_release_handle_ready(policy.robot.configuration(ready), later.obstacles)
    with pytest.raises(RuntimeError, match="still needs a fresh compound"):
        fixtures.update(policy, later, ready)
    assert calls == [later.timestamp]
    assert not policy.primary_cleared and policy.carrier_positions and policy.release_unloading


def test_finite_direction_with_overflowing_norm_is_rejected_without_a_goal(unloading_case):
    policy, observed = direct_case(unloading_case)
    policy.withdrawal = np.array([1e308, 0., 0.])
    assert np.all(np.isfinite(policy.withdrawal))
    with np.errstate(over="ignore"):
        assert_rejected_without_commit(policy, observed, "nonzero checked withdrawal direction")
