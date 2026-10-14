"""A clear local ray cannot renew an uncompleted transfer's progress clock."""

from dataclasses import replace

import pytest
from tests.task import test_serial_release_planning_time as clocks
from tests.task import test_serial_wholebody_withdrawal as bodies

from fastsim_plugin_mission.task.motions import cartesian_frame_plan, door_entry_routes, door_exit_routes
from fastsim_plugin_mission.task.motions.bounded_frame_plan import FramePlanResult

np = pytest.importorskip("numpy")
scene = clocks.scene
release_scene = clocks.release_scene
serial_scene = clocks.serial_scene
releasing_policy = clocks.releasing_policy
shared_carrier_scene = bodies.shared_carrier_scene
body_policy = bodies.body_policy


@pytest.fixture
def clear_local_ray(releasing_policy):
    policy, observed, planning = releasing_policy
    handle = observed.obstacles[1]
    pose = handle.pose.copy()
    pose.translation += np.array([.1, 0., 0.])
    observed = replace(observed, positions={**observed.positions, "grip": .012},
                       obstacles=(observed.obstacles[0], replace(handle, pose=pose)))
    policy.release.start(observed)
    planning["enabled"] = False
    return policy, observed


def test_clear_local_ray_without_a_compound_cannot_renew_the_release_deadline(clear_local_ray):
    policy, observed = clear_local_ray
    for offset in (.1, .2, .3):
        clocks.update(policy, replace(observed, timestamp=observed.timestamp+offset))
        assert policy.release.path_clear and policy.phase == "release"
        assert not policy.release_targets and not policy.primary_cleared
        assert not policy.raw_partial_release_clear and not policy.release_path_clear
        assert policy.release.progress_time == observed.timestamp
    deadline = max(5., 100*policy.config.dt)
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        clocks.update(policy, replace(observed, timestamp=observed.timestamp+deadline+.15))
    assert policy.release.progress_time == observed.timestamp


def test_real_forward_jaw_progress_still_renews_a_clear_ray_deadline(clear_local_ray):
    policy, observed = clear_local_ray
    clocks.update(policy, replace(observed, timestamp=observed.timestamp+.1))
    deadline = max(5., 100*policy.config.dt)
    actual = replace(observed, timestamp=observed.timestamp+deadline+.15,
                     positions={**observed.positions, "grip": observed.positions["grip"]+.0002})
    clocks.update(policy, actual)
    assert policy.phase == "release" and not policy.primary_cleared
    assert policy.release.progress_time == actual.timestamp
    assert policy.release._progress_positions["grip"] == actual.positions["grip"]
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        clocks.update(policy, replace(actual, timestamp=actual.timestamp+deadline+.01))


def test_incremental_release_public_completion_behavior_is_unchanged(clear_local_ray):
    policy, observed = clear_local_ray
    fresh = replace(observed, timestamp=observed.timestamp+.1)
    assert policy.release.update(fresh, fresh.obstacles, policy.withdrawal)
    assert policy.release.path_clear and policy.release.progress_time == fresh.timestamp


@pytest.mark.parametrize("change", [0., .00001, .00003125, -.0002])
def test_clear_ray_noise_or_reverse_jaw_motion_cannot_renew(clear_local_ray, change):
    policy, observed = clear_local_ray
    clocks.update(policy, replace(observed, timestamp=observed.timestamp+.1))
    measured = observed.positions["grip"]+change
    if change == .00003125:
        measured = np.nextafter(measured, observed.positions["grip"])
    late = replace(observed, timestamp=observed.timestamp+max(5., 100*policy.config.dt)+.15,
                   positions={**observed.positions, "grip": measured})
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        clocks.update(policy, late)
    assert policy.release.progress_time == observed.timestamp


def failed_plan(status="cartesian_ik_rejected"):
    return FramePlanResult(False, status, (), 0, float("inf"), float("inf"), 0, 0., 0)


def compound_stage(policy, goals, steady):
    held_frames = set(steady)
    assert held_frames in ({policy.push.frame}, {policy.pull.frame})
    for targets in goals:
        assert set(targets) == {policy.pull.frame, policy.push.frame}
        for frame, target in steady.items():
            np.testing.assert_array_equal(targets[frame].homogeneous, target.homogeneous)
    return "body_exit" if held_frames == {policy.push.frame} else "body_entry"


@pytest.mark.parametrize("stage", ["body_exit", "body_entry"])
def test_compound_records_the_failed_stage_and_exact_candidate_goals(body_policy, monkeypatch, stage):
    policy, observed, route = body_policy
    policy.inside_path_clear = True
    policy.compound_attempts = [{"stage": "old-certificate"}]
    original = cartesian_frame_plan.checked_cartesian_plan

    def plan(*args, **kwargs):
        if compound_stage(policy, args[2], kwargs["steady_targets"]) == stage:
            return failed_plan()
        return original(*args, **kwargs)

    monkeypatch.setattr(cartesian_frame_plan, "checked_cartesian_plan", plan)
    carrier = dict(policy.carrier_positions)
    before = {frame: policy.robot.pose(frame).homogeneous.copy()
              for frame in (policy.pull.frame, policy.push.frame)}
    assert bodies.body_plan(policy, observed) is None
    assert not policy.inside_path_clear and policy.carrier_positions == carrier
    assert policy._compound_exit_candidate is None
    attempts = policy.compound_attempts
    assert [item["stage"] for item in attempts] == (
        ["body_exit", "body_exit"] if stage == "body_exit" else ["body_exit", "body_entry"])
    if stage == "body_exit":
        assert [item["exit_variant"] for item in attempts] == ["original", "sweep_shortened"]
        assert 0. < attempts[-1]["exit_refinement"]["length_fraction"] < 1.
        np.testing.assert_array_equal(attempts[-1]["exit_refinement"]["original_goal_model_se3"],
                                      route[-1].homogeneous)
        np.testing.assert_array_equal(attempts[-1]["goals_model_se3s"][0][policy.push.frame],
                                      attempts[0]["goals_model_se3s"][0][policy.push.frame])
    failed = attempts[-1]
    assert failed["plan_status"] == failed["status"] == "cartesian_ik_rejected"
    assert failed["candidate_index"] == failed["exit_candidate_index"] == 0
    assert failed["sim_time_s"] == observed.timestamp
    assert failed["max_position_residual_m"] is None and failed["max_rotation_residual_rad"] is None
    np.testing.assert_array_equal(attempts[0]["goals_model_se3s"][0][policy.pull.frame], route[-1].homogeneous)
    assert set(failed["goals_model_se3s"][0]) == {policy.pull.frame, policy.push.frame}
    for frame in (policy.pull.frame, policy.push.frame):
        np.testing.assert_array_equal(policy.robot.pose(frame).homogeneous, before[frame])
    # Diagnostic values own their matrices rather than aliasing live targets.
    stored = np.array(attempts[0]["goals_model_se3s"][0][policy.pull.frame])
    route[-1].translation[0] += .01
    np.testing.assert_array_equal(attempts[0]["goals_model_se3s"][0][policy.pull.frame], stored)


def test_successful_compound_records_both_stages_without_freeing_the_carrier(body_policy):
    policy, observed, _ = body_policy
    carrier = dict(policy.carrier_positions)
    assert bodies.body_plan(policy, observed) is not None
    assert policy.inside_path_clear and policy.carrier_positions == carrier
    assert not policy.wholebody_withdrawal_certified
    assert [item["stage"] for item in policy.compound_attempts] == ["body_exit", "body_entry"]
    assert all(item["plan_status"] == item["status"] == "succeeded" for item in policy.compound_attempts)
    for attempt, timed in zip(policy.compound_attempts,
                              (policy._body_withdrawal_path, policy.entry_transfer_path), strict=True):
        assert attempt["timed_sample_count"] == timed.sample_count
        assert attempt["timed_duration_s"] == pytest.approx(timed.sample_count*policy.config.dt)
    assert policy._compound_exit_candidate is None


def test_new_disabled_body_search_clears_the_previous_inside_certificate(body_policy):
    policy, observed, _ = body_policy
    assert bodies.body_plan(policy, observed) is not None
    old = policy.compound_attempts
    policy.config = replace(policy.config, held_joints=policy.carrier_joints)
    assert bodies.body_plan(policy, observed) is None
    assert not policy.inside_path_clear and policy.compound_attempts == []
    assert [item["stage"] for item in old] == ["body_exit", "body_entry"]


def test_compound_trace_preserves_the_four_by_four_numeric_budget(body_policy, monkeypatch):
    policy, observed, route = body_policy
    monkeypatch.setattr(door_entry_routes, "route_clear", lambda *args: True)
    monkeypatch.setattr(door_exit_routes, "parked_tool_clear", lambda *args, **kwargs: True)
    monkeypatch.setattr(policy, "_clear_entry_routes", lambda *args: (route,)*8)
    original = cartesian_frame_plan.checked_cartesian_plan
    counts = {"exit": 0, "entry": 0}

    def plan(*args, **kwargs):
        if compound_stage(policy, args[2], kwargs["steady_targets"]) == "body_entry":
            counts["entry"] += 1
            return failed_plan()
        counts["exit"] += 1
        return original(*args, **kwargs)

    monkeypatch.setattr(cartesian_frame_plan, "checked_cartesian_plan", plan)
    assert bodies.body_plan(policy, observed, exits=(route,)*4) is None
    assert counts == {"exit": 4, "entry": 16}
    assert len(policy.compound_attempts) == 20 and not policy.inside_path_clear
    for index in range(4):
        attempts = policy.compound_attempts[index*5:(index+1)*5]
        assert [item["stage"] for item in attempts] == ["body_exit"]+["body_entry"]*4
        assert [item["candidate_index"] for item in attempts[1:]] == list(range(4))
        assert all(item["exit_candidate_index"] == index for item in attempts)
