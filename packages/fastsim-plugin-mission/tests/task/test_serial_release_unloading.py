"""Release retains grasp permission until measured and issued geometry clear."""

from dataclasses import replace

import pytest
from tests.task import test_serial_carrier_command_safety as command_fixtures
from tests.task import test_serial_wholebody_withdrawal as fixtures

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
model = pytest.importorskip("fastsim_wholebody_qp.model")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
body_policy = fixtures.body_policy
controller = command_fixtures.controller


def update(policy, observed, issued):
    policy.robot.update(policy.robot.configuration(observed.positions))
    return policy.update(observed, observed.secondary_goals[0], policy.robot.pose(policy.pull.frame),
                         observed.hinge_axis, observed.hinge_pose, .01, issued_positions=issued)


def issued_with_preload(observed, offset=.003):
    return {**observed.positions, "right_x": observed.positions["right_x"]+offset}


def assert_issued_handle_reserve(policy, observed, issued):
    robot = policy.robot
    handle, = [item for item in observed.obstacles if item.name == policy.motion.contact.geometry]
    try:
        robot.update(robot.configuration(issued))
        gaps = [model.distance(item.geometry, robot.data.oMi[item.parentJoint]*item.placement,
                               handle.shape, handle.pose)[0] for item in policy.pull_body_geometry]
        assert all(np.isfinite(gap) for gap in gaps)
        assert min(gaps) >= policy.config.safe_distance+policy.config.alignment_tolerance_m
    finally:
        robot.update(robot.configuration(observed.positions))


@pytest.fixture
def unloading_case(body_policy):
    policy, observed, route = body_policy
    robot = policy.robot
    robot.update(robot.configuration(observed.positions))
    handle = observed.obstacles[1]
    pose = robot.pose("finger").copy()
    pose.translation += pose.rotation@np.array([.0085, 0., 0.])
    observed = replace(observed, obstacles=(observed.obstacles[0], replace(handle, pose=pose)))
    policy.phase = "release"
    policy.primary_cleared = False
    policy.withdrawal_strategy = "whole_body"
    policy.withdrawal = route[-1].translation-robot.pose(policy.pull.frame).translation
    policy.release.start(observed)
    return policy, observed


def start_unloading(case):
    policy, observed = case
    # Fixtures exercising the unload lifecycle first provide its measured
    # 4 mm reserve. The original 2.5 mm scene remains available for reserve
    # opening and strict-clearance refusal tests.
    handle = observed.obstacles[1]
    pose = handle.pose.copy()
    pose.translation += pose.rotation@np.array([.002, 0., 0.])
    observed = replace(observed, obstacles=(observed.obstacles[0], replace(handle, pose=pose)))
    first = replace(observed, timestamp=policy.config.dt)
    result = update(policy, first, issued_with_preload(first))
    assert policy.release_unloading and policy.phase == "release"
    return policy, first, result


def observe_quiet_window(policy, first):
    latest = first
    for step in range(1, 15):
        latest = replace(first, timestamp=first.timestamp+step*policy.config.dt)
        update(policy, latest, issued_with_preload(latest))
        if policy.door_stationary:
            return latest
    raise AssertionError("A fixed quiet door never acquired its required measured window")


def test_partial_physical_clearance_cannot_revoke_permission_for_an_uncleared_issued_target(unloading_case):
    policy, first, result = start_unloading(unloading_case)
    assert policy.raw_partial_release_clear and not policy.release_path_clear
    assert not policy.release_drive_ready and not policy.primary_cleared
    assert policy.carrier_positions and not policy.wholebody_withdrawal_certified
    assert policy.release_targets == {"grip": first.positions["grip"]}
    assert policy.release.targets == {}, "Partial release must not request another jaw opening"
    handle, = [item for item in result[2] if item.name == policy.motion.contact.geometry]
    assert handle.allowed_frames & set(policy.pull.contact_frames)
    start = policy._release_unload_start_world
    goal = policy._release_unload_goal_world
    assert np.linalg.norm(goal.translation-start.translation) == pytest.approx(.004)
    assert policy._release_unload_progress_time is None


def test_unloading_keeps_one_world_anchor_and_does_not_repeat_compound_search(unloading_case):
    policy, first, _ = start_unloading(unloading_case)
    goal = policy._release_unload_goal_world.homogeneous.copy()
    runs = policy.planner.planning_runs
    second = replace(first, timestamp=.3, positions={**first.positions, "right_x": first.positions["right_x"]-.0005})
    update(policy, second, issued_with_preload(second))
    assert policy.release_unloading and not policy.release_path_clear
    assert policy.planner.planning_runs == runs
    assert policy._release_unload_progress_distance == pytest.approx(.0005)
    np.testing.assert_array_equal(policy._release_unload_goal_world.homogeneous, goal)
    assert policy.release_targets == {"grip": first.positions["grip"]}


def test_discarded_deciding_capture_does_not_start_the_mechanical_unload_deadline(unloading_case):
    policy, first, _ = start_unloading(unloading_case)
    assert policy._release_planning_capture
    policy.note_planning_capture_held(first.timestamp)
    later = replace(first, timestamp=first.timestamp+max(5., 100*policy.config.dt)+3.)
    update(policy, later, issued_with_preload(later))
    assert policy.release_unloading
    assert policy._release_unload_progress_time == later.timestamp
    assert policy._pending_held_release_plan is None


def test_repeated_raw_clear_does_not_refresh_an_unmoving_unload_deadline(unloading_case):
    policy, first, _ = start_unloading(unloading_case)
    second = replace(first, timestamp=.3)
    update(policy, second, issued_with_preload(second))
    later = replace(second, timestamp=second.timestamp+max(5., 100*policy.config.dt)+.01)
    with pytest.raises(RuntimeError, match="preload unloading stalled"):
        update(policy, later, issued_with_preload(later))
    assert policy.release.progress_time == policy.release._started
    assert policy._release_unload_progress_time == second.timestamp
    assert not policy.primary_cleared and policy.release_unloading


def test_new_real_wrist_progress_is_observed_before_the_unload_stall_gate(unloading_case):
    policy, first, _ = start_unloading(unloading_case)
    second = replace(first, timestamp=.3)
    update(policy, second, issued_with_preload(second))
    later = replace(second, timestamp=second.timestamp+max(5., 100*policy.config.dt)+.01,
                    positions={**second.positions, "right_x": second.positions["right_x"]-.0005})
    update(policy, later, issued_with_preload(later))
    assert policy._release_unload_progress_time == later.timestamp
    assert policy.release_unloading and not policy.primary_cleared


def test_measured_clearance_loss_rejects_without_reopening_the_jaw(unloading_case):
    policy, first, _ = start_unloading(unloading_case)
    unsafe = replace(first, timestamp=.3,
                     positions={**first.positions, "right_x": first.positions["right_x"]+.003})
    with pytest.raises(RuntimeError, match="measured withdrawal clearance invalidated"):
        update(policy, unsafe, issued_with_preload(unsafe))
    assert policy.phase == "release" and not policy.primary_cleared
    assert policy.release_targets == {"grip": first.positions["grip"]}
    assert policy.handle_clearance == pytest.approx(.0015)
    assert not policy.raw_partial_release_clear and not policy.release_path_clear


def test_clear_issued_target_requires_fresh_compound_before_withdrawal(unloading_case):
    policy, first, _ = start_unloading(unloading_case)
    second = observe_quiet_window(policy, first)
    runs = policy.planner.planning_runs
    clear = replace(second, timestamp=second.timestamp+policy.config.dt,
                    positions={**second.positions, "right_x": first.positions["right_x"]-.005})
    issued = issued_with_preload(clear)
    assert_issued_handle_reserve(policy, clear, issued)
    result = update(policy, clear, issued)
    assert policy.planner.planning_runs > runs
    assert policy._release_compound_capture_time == clear.timestamp
    assert policy.primary_cleared and policy.release_path_clear and policy.release_drive_ready
    assert policy.phase == "withdraw" and not policy.release_unloading
    assert policy.carrier_positions and not policy.wholebody_withdrawal_certified
    assert policy.withdrawal_plan_pending
    handle, = [item for item in result[2] if item.name == policy.motion.contact.geometry]
    assert not handle.allowed_frames & set(policy.pull.contact_frames)


def test_quiet_window_still_blocks_replanning_and_transition_when_issued_is_clear(unloading_case):
    policy, first, _ = start_unloading(unloading_case)
    runs = policy.planner.planning_runs
    panel = replace(first.obstacles[0], angular_velocity=np.array([0., .1, 0.]))
    clear = replace(first, timestamp=.3, positions={**first.positions, "right_x": first.positions["right_x"]-.005},
                    obstacles=(panel, first.obstacles[1]))
    issued = issued_with_preload(clear)
    assert_issued_handle_reserve(policy, clear, issued)
    update(policy, clear, issued)
    assert policy.release_drive_ready and policy.release_unloading
    assert not policy.door_stationary and policy.phase == "release"
    assert policy.planner.planning_runs == runs
    assert not policy.release_path_clear and not policy.primary_cleared
    assert policy.release_targets == {"grip": first.positions["grip"]}


def test_final_observed_drive_clearance_can_complete_after_the_unmoving_deadline(unloading_case):
    policy, first, _ = start_unloading(unloading_case)
    first_command = replace(first, timestamp=first.timestamp+policy.config.dt)
    update(policy, first_command, issued_with_preload(first_command))
    deadline = max(5., 100*policy.config.dt)
    late = None
    for step in range(1, 300):
        fresh = replace(first_command, timestamp=first_command.timestamp+step*policy.config.dt)
        if fresh.timestamp-first_command.timestamp > deadline:
            late = fresh
            break
        update(policy, fresh, issued_with_preload(fresh))
    assert late is not None and policy.door_stationary
    assert policy._release_unload_progress_distance == 0.
    issued = issued_with_preload(late, -.002)
    assert_issued_handle_reserve(policy, late, issued)
    update(policy, late, issued)
    assert policy.primary_cleared and policy.phase == "withdraw"
    assert policy.release_path_clear and not policy.release_unloading


def test_failed_final_compound_cannot_resume_jaw_opening_or_publish_release(unloading_case, monkeypatch):
    policy, first, _ = start_unloading(unloading_case)
    second = observe_quiet_window(policy, first)
    monkeypatch.setattr(policy, "_plan_body_transfer", lambda *args, **kwargs: None)
    clear = replace(first, timestamp=second.timestamp+policy.config.dt,
                    positions={**first.positions, "right_x": first.positions["right_x"]-.005})
    issued = issued_with_preload(clear)
    assert_issued_handle_reserve(policy, clear, issued)
    with pytest.raises(RuntimeError, match="preload exit rejected"):
        update(policy, clear, issued)
    assert policy.phase == "release" and not policy.primary_cleared
    assert not policy.release_path_clear and policy.carrier_positions
    assert policy.release_targets == {"grip": first.positions["grip"]}


@pytest.mark.parametrize("toward_handle", [False, True])
def test_unloading_command_preserves_grasp_drive_but_checks_actual_motion_without_exemption(
    unloading_case, toward_handle,
):
    policy, observed = unloading_case
    policy._release_search_positions = observed.positions
    policy.release_unloading = True
    raw = policy.robot.configuration(observed.positions)
    previous = policy.robot.configuration(issued_with_preload(observed))
    delta = .001 if toward_handle else -.001
    reference = policy.robot.configuration({**observed.positions, "right_x": observed.positions["right_x"]+delta})
    candidate = policy.robot.configuration({**issued_with_preload(observed),
                                           "right_x": issued_with_preload(observed)["right_x"]+delta})
    before = policy.robot.pose(policy.pull.frame).homogeneous.copy()
    if toward_handle:
        with pytest.raises(RuntimeError, match="unloading reference rejected"):
            policy.check_release_unload_command(observed, raw, reference, candidate, previous, observed.obstacles)
    else:
        policy.check_release_unload_command(observed, raw, reference, candidate, previous, observed.obstacles)
    np.testing.assert_array_equal(policy.robot.pose(policy.pull.frame).homogeneous, before)


def test_unloading_synchronizes_old_jaw_drive_to_legal_endpoint_but_retains_raw_geometry(unloading_case):
    policy, observed = unloading_case
    modeled = replace(observed, positions={**observed.positions, "grip": .04})
    raw_positions = {**modeled.positions, "grip": .0400003}
    raw = policy.robot.configuration(raw_positions)
    legal = policy.robot.configuration(modeled.positions)
    previous = policy.robot.configuration({**modeled.positions, "grip": .012})
    policy.release_unloading = True
    policy._release_search_positions = raw_positions
    policy.robot.update(raw)
    finger = policy.robot.pose("finger").homogeneous.copy()
    policy.check_release_unload_command(modeled, raw, legal, legal, previous, modeled.obstacles)
    assert raw_positions["grip"] == .0400003 and modeled.positions["grip"] == .04
    np.testing.assert_array_equal(policy.robot.pose("finger").homogeneous, finger)


def test_physical_execution_rejects_missing_previous_issued_reference(controller):
    execution, policy, observed, calls, baseline, _ = controller
    policy.phase = "release"
    execution.command_q = None
    with pytest.raises(RuntimeError, match="requires the previous issued command reference"):
        execution.step(replace(observed, timestamp=execution.config.dt))
    assert len(calls) == baseline and execution.command_q is None


def test_physical_admission_holds_fresh_jaw_during_unloading_without_projecting_another_step(
    controller, monkeypatch,
):
    execution, policy, observed, _, _, _ = controller
    policy.phase = "release"
    policy.primary_cleared = False
    policy.door_stationary = True
    policy.release_unloading = True
    fresh = replace(observed, positions={**observed.positions, "grip": .02})
    monkeypatch.setattr(policy.release, "update", lambda *args: pytest.fail("Jaw must remain held"))
    assert execution.admit_physical_release(fresh, None, {"grip": .04}, .1) == {"grip": .02}
    assert execution.diagnostics["release_opening_status"] == "captured_hold"


def parallel_unload_wall(policy, clearance):
    pose = policy.robot.pose(policy.pull.frame)
    pose.translation -= pose.rotation@np.array([0., 0., .003+.005+clearance])
    return Obstacle("parallel-unload-wall", coal.Box(2., .2, .01), pose)


def translation_trace(policy, obstacle, vector, monkeypatch):
    item = next(item for item in policy.pull_body_geometry
                if policy.robot.model.frames[item.parentFrame].name == policy.pull.frame)
    pose = policy.robot.data.oMi[item.parentJoint]*item.placement
    gaps = []
    distance = model.distance

    def observe(*args):
        result = distance(*args)
        gaps.append(result[0])
        return result

    with monkeypatch.context() as local:
        local.setattr(model, "distance", observe)
        clear = policy.release._translation_clear(item.geometry, pose, obstacle, vector)
    return clear, gaps


def test_long_exit_budget_exhaustion_does_not_reject_a_safe_fixed_local_unload(unloading_case, monkeypatch):
    policy, first, _ = start_unloading(unloading_case)
    wall = parallel_unload_wall(policy, policy.config.safe_distance+.0002)
    long_ray = policy.withdrawal/np.linalg.norm(policy.withdrawal)*.397
    cleared, gaps = translation_trace(policy, wall, long_ray, monkeypatch)
    assert not cleared and len(gaps) == 128
    assert min(gaps) > policy.config.safe_distance, "Budget exhaustion is not a measured margin violation"
    policy.withdrawal = long_ray.copy()
    goal = policy._release_unload_goal_world.homogeneous.copy()
    second = replace(first, timestamp=.3, obstacles=(*first.obstacles, wall))
    runs = policy.planner.planning_runs
    update(policy, second, issued_with_preload(second))
    assert policy.release.path_clear and policy.release_unloading and not policy.release_path_clear
    assert not policy.primary_cleared and not policy.release_drive_ready
    assert policy.planner.planning_runs == runs
    np.testing.assert_array_equal(policy.withdrawal, long_ray)
    np.testing.assert_array_equal(policy._release_unload_goal_world.homogeneous, goal)
    assert policy._release_unload_progress_time == second.timestamp
    third = replace(second, timestamp=second.timestamp+policy.config.dt)
    update(policy, third, issued_with_preload(third))
    assert policy._release_unload_progress_time == second.timestamp
    assert policy.release_targets == {"grip": first.positions["grip"]}


@pytest.mark.parametrize("failure", ["collision", "budget"])
def test_fixed_short_unload_refuses_actual_collision_or_uncertified_intervals(
    unloading_case, monkeypatch, failure,
):
    policy, first, _ = start_unloading(unloading_case)
    goal = policy._release_unload_goal_world.homogeneous.copy()
    remaining = first.world_from_model.rotation.T@(
        policy._release_unload_goal_world.translation-policy._measured_pull_world(first).translation)
    if failure == "budget":
        blocker = parallel_unload_wall(policy, policy.config.safe_distance+1e-6)
        cleared, gaps = translation_trace(policy, blocker, remaining, monkeypatch)
        assert not cleared and len(gaps) == 128 and min(gaps) > policy.config.safe_distance
    else:
        # Current geometry clears this wall; the fixed 4 mm endpoint penetrates it.
        pose = policy.robot.pose(policy.pull.frame)
        pose.translation -= pose.rotation@np.array([.003+.0025+.002, 0., 0.])
        blocker = Obstacle("fixed-unload-endpoint-collision", coal.Box(.004, .1, .1), pose)
        item = next(item for item in policy.pull_body_geometry
                    if policy.robot.model.frames[item.parentFrame].name == policy.pull.frame)
        actual = policy.robot.data.oMi[item.parentJoint]*item.placement
        assert model.distance(item.geometry, actual, blocker.shape, blocker.pose)[0] > policy.config.safe_distance
        endpoint = actual.copy()
        endpoint.translation += remaining
        assert model.distance(item.geometry, endpoint, blocker.shape, blocker.pose)[0] < 0.
    runs = policy.planner.planning_runs
    fresh = replace(first, timestamp=.3, obstacles=(*first.obstacles, blocker))
    with pytest.raises(RuntimeError, match="measured withdrawal clearance invalidated during unloading"):
        update(policy, fresh, issued_with_preload(fresh))
    assert policy.release_unloading and not policy.release_path_clear and not policy.primary_cleared
    assert policy.carrier_positions and policy.planner.planning_runs == runs
    assert policy.release_targets == {"grip": first.positions["grip"]}
    assert policy._release_unload_progress_time is None
    np.testing.assert_array_equal(policy._release_unload_goal_world.homogeneous, goal)


@pytest.mark.parametrize("raw_travel", [0., .001, .004, .005])
def test_remaining_unload_vector_uses_raw_wrist_and_original_world_goal_in_a_rotated_chart(
    unloading_case, monkeypatch, raw_travel,
):
    policy, observed = unloading_case
    root = pin.SE3(pin.rpy.rpyToMatrix(.1, -.2, .3), np.array([2., -1., .5]))
    observed = replace(observed, world_from_model=root)
    policy.waiting_world = root*policy.robot.pose(policy.push.frame)
    policy._stationary(observed, observed.obstacles[0], 1.)
    policy._start_release_unload(observed, policy.robot.pose(policy.pull.frame), observed.obstacles,
                                 angular_room=policy.config.alignment_tolerance_m)
    goal = policy._release_unload_goal_world.homogeneous.copy()
    original_exit = policy.withdrawal.copy()
    raw = {**observed.positions, "right_x": observed.positions["right_x"]-raw_travel}
    policy._release_search_positions = raw
    policy._issued_positions = {**raw, "right_x": raw["right_x"]+.003}
    policy.door_stationary = False
    vectors = []
    original_update = policy.release._update_unloading

    def inspect(state, obstacles, vector):
        assert state.positions is raw
        vectors.append(vector.copy())
        return original_update(state, obstacles, vector)

    monkeypatch.setattr(policy.release, "_update_unloading", inspect)
    current = policy.robot.pose(policy.pull.frame)
    waiting = root.inverse()*policy.waiting_world
    fresh = replace(observed, timestamp=policy.config.dt)
    args = (fresh.obstacles[0], np.array([0., 0., 1.]), fresh.hinge_pose, fresh.hinge_axis,
            1., current, waiting, fresh.obstacles)
    assert policy._continue_release_unload(fresh, *args) is None
    np.testing.assert_allclose(vectors[0], current.rotation@np.array([raw_travel-.004, 0., 0.]), atol=1e-12)
    assert not policy.release_path_clear and not policy.primary_cleared
    assert policy.release_unloading and not policy.wholebody_withdrawal_certified
    timer = policy._release_unload_progress_time
    again = replace(fresh, timestamp=2*policy.config.dt)
    assert policy._continue_release_unload(again, *args) is None
    assert policy._release_unload_progress_time == timer
    np.testing.assert_array_equal(policy.withdrawal, original_exit)
    np.testing.assert_array_equal(policy._release_unload_goal_world.homogeneous, goal)
