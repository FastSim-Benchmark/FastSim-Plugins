"""Failed optional route searches cannot interrupt every small active pull step."""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task import test_serial_entry_rejection_retry as fixtures

from fastsim_plugin_mission.task.motions import door_entry_routes

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
case = fixtures.case


def rejected_routes(policy, monkeypatch, *, active=True, direction=1.):
    policy.motion = replace(policy.motion, active_hand_speed_rad_s=.12 if active else None,
                            door=replace(policy.motion.door, target_angle_rad=direction*1.5))
    calls = []

    def reject(*args, **kwargs):
        calls.append(args)
        return ()

    monkeypatch.setattr(door_entry_routes, "entry_routes", reject)
    return calls


def radius(policy, state):
    surface = state.world_from_model.inverse().act(policy.region_point)
    return max(policy.config.alignment_tolerance_m,
               float(np.linalg.norm(np.cross(state.hinge_axis, surface-state.hinge_pose.translation))))


def moved(policy, state, travel, *, direction=1., elapsed=.2):
    return replace(state, timestamp=state.timestamp+elapsed,
                   measured_angle=state.measured_angle+direction*travel/radius(policy, state))


@pytest.mark.parametrize("direction", [-1., 1.])
@pytest.mark.parametrize("active", [False, True])
def test_only_failed_active_proposals_use_ten_times_the_original_travel(case, monkeypatch, active, direction):
    policy, state = case
    calls = rejected_routes(policy, monkeypatch, active=active, direction=direction)
    fixtures.fixtures.update(policy, state)
    assert len(calls) == policy.plan_attempts == 1
    step = max(policy.config.safe_distance, policy.config.alignment_tolerance_m)
    first = moved(policy, state, 5*step, direction=direction)
    fixtures.fixtures.update(policy, first)
    assert len(calls) == policy.plan_attempts == (1 if active else 2)
    assert policy.phase == "pull" and policy.hold is None
    assert not policy.inside_path_clear and not policy.release_targets and policy.certificate is None
    if active:
        final = moved(policy, state, 10.01*step, direction=direction, elapsed=.4)
        fixtures.fixtures.update(policy, final)
        assert len(calls) == policy.plan_attempts == 2
        assert policy.entry_route_retry_reason == "door_travel"
        assert policy.phase == "pull" and not policy.release_targets


@pytest.mark.parametrize("status", ["not_checked", "numerical_plan_budget", "cartesian_cartesian_ik_rejected"])
def test_other_plan_results_retain_the_original_travel_gate(case, monkeypatch, status):
    policy, state = case
    calls = rejected_routes(policy, monkeypatch)
    fixtures.fixtures.update(policy, state)
    policy.plan_status = status
    step = max(policy.config.safe_distance, policy.config.alignment_tolerance_m)
    fixtures.fixtures.update(policy, moved(policy, state, 1.01*step))
    assert len(calls) == policy.plan_attempts == 2


@pytest.mark.parametrize("direction", [-1., 1.])
def test_unchecked_goal_band_forces_one_search_below_the_wider_spacing(case, monkeypatch, direction):
    policy, state = case
    calls = rejected_routes(policy, monkeypatch, direction=direction)
    fixtures.fixtures.update(policy, state)
    step = max(policy.config.safe_distance, policy.config.alignment_tolerance_m)
    angular_step = 3*step/radius(policy, state)
    policy.motion = replace(policy.motion, door=replace(policy.motion.door,
        target_angle_rad=state.measured_angle+direction*(angular_step+policy.goal_tolerance)))
    entered = replace(state, timestamp=state.timestamp+.2,
        measured_angle=state.measured_angle+direction*(angular_step+.5*policy.goal_tolerance))
    assert abs(entered.measured_angle-state.measured_angle)*radius(policy, state) < 10*step
    fixtures.fixtures.update(policy, entered)
    assert len(calls) == 2 and policy.entry_route_retry_reason == "door_goal_band"
    progress = policy.last_progress
    fixtures.fixtures.update(policy, replace(entered, timestamp=entered.timestamp+.2))
    assert len(calls) == 2 and policy.last_progress == progress
    assert policy.phase == "pull" and not policy.release_targets


@pytest.mark.parametrize("direction", [-1., 1.])
def test_newly_stopped_angle_is_checked_once_without_extending_the_stall_deadline(case, monkeypatch, direction):
    policy, state = case
    calls = rejected_routes(policy, monkeypatch, direction=direction)
    fixtures.fixtures.update(policy, state)
    step = max(policy.config.safe_distance, policy.config.alignment_tolerance_m)
    stopped = moved(policy, state, 5*step, direction=direction)
    fixtures.fixtures.update(policy, stopped)
    assert len(calls) == 1
    progress, stage = policy.last_progress, policy.stage_started
    # A physical joint stop can leave a new reachable handoff angle below the
    # larger proposal spacing. A stopped measurement gets one fresh search.
    fixtures.fixtures.update(policy, replace(stopped, timestamp=stopped.timestamp+.2))
    assert len(calls) == 2 and policy.entry_route_retry_reason == "door_progress_stopped"
    jitter = replace(stopped, timestamp=stopped.timestamp+.4,
        measured_angle=stopped.measured_angle-direction*.01*policy.goal_tolerance)
    fixtures.fixtures.update(policy, jitter)
    fixtures.fixtures.update(policy, replace(jitter, timestamp=jitter.timestamp+.2))
    assert len(calls) == 2
    assert (policy.last_progress, policy.stage_started) == (progress, stage)
    expired = replace(jitter, timestamp=progress+max(5., 100*policy.config.dt)+.01)
    with pytest.raises(RuntimeError, match="serial pull stalled"):
        fixtures.fixtures.update(policy, expired)
    assert len(calls) == 2 and (policy.last_progress, policy.stage_started) == (progress, stage)


@pytest.mark.parametrize("direction", [-1., 1.])
def test_late_stopped_angle_search_cannot_rescue_an_expired_pull(case, monkeypatch, direction):
    policy, state = case
    calls = rejected_routes(policy, monkeypatch, direction=direction)
    fixtures.fixtures.update(policy, state)
    step = max(policy.config.safe_distance, policy.config.alignment_tolerance_m)
    stopped = moved(policy, state, 5*step, direction=direction)
    fixtures.fixtures.update(policy, stopped)
    progress = policy.last_progress
    # Even an apparently clear proposal must not reset the expired stage by
    # transitioning to settle before the ordinary no-progress refusal.
    monkeypatch.setattr(door_entry_routes, "entry_routes",
                        lambda *args, **kwargs: pytest.fail("expired pull must not search"))
    expired = replace(stopped, timestamp=progress+max(5., 100*policy.config.dt)+.01)
    with pytest.raises(RuntimeError, match="serial pull stalled"):
        fixtures.fixtures.update(policy, expired)
    assert len(calls) == 1 and policy.phase == "pull" and policy.last_progress == progress


@pytest.mark.parametrize("change", ["robot", "obstacle", "permission"])
def test_existing_world_recovery_bypasses_the_active_proposal_spacing(case, monkeypatch, change):
    policy, state = case
    calls = rejected_routes(policy, monkeypatch)
    fixtures.fixtures.update(policy, state)
    policy._entry_geometry_retry_active = True
    policy._last_entry_route_observation = fixtures.observe(policy, state)
    changed = replace(state, timestamp=state.timestamp+.2)
    if change == "robot":
        changed = replace(changed, positions={**state.positions, "left_x": state.positions["left_x"]+.003})
    else:
        obstacle = state.obstacles[-1]
        if change == "obstacle":
            pose = obstacle.pose.copy()
            pose.translation[0] += .003
            obstacle = replace(obstacle, pose=pose)
        else:
            obstacle = replace(obstacle, allowed_frames=frozenset({"changed_permission"}))
        changed = replace(changed, obstacles=(*state.obstacles[:-1], obstacle))
    fixtures.fixtures.update(policy, changed)
    assert len(calls) == policy.plan_attempts == 2
    assert policy.entry_route_retry_reason == "measured_world_inputs_changed"
    assert policy.last_progress == state.timestamp


def test_a_clear_proposal_still_requires_a_fresh_held_full_robot_preflight(case, monkeypatch):
    policy, state = case
    calls = rejected_routes(policy, monkeypatch)
    fixtures.fixtures.update(policy, state)
    target = policy.robot.pose(policy.push.frame).copy()
    monkeypatch.setattr(door_entry_routes, "entry_routes", lambda *args, **kwargs: ((target,),))
    monkeypatch.setattr(door_entry_routes, "_route_clear_failure", lambda *args: None)
    step = max(policy.config.safe_distance, policy.config.alignment_tolerance_m)
    found = moved(policy, state, 10.01*step)
    fixtures.fixtures.update(policy, found)
    assert len(calls) == 1 and policy.phase == "settle"
    assert not policy.release_targets and policy.certificate is None
    checked = []

    def stationary(*args, **kwargs):
        policy.door_quiet = policy.door_stationary = True

    def reject_full_robot(*args):
        checked.append(args)
        return False

    policy.planner = SimpleNamespace(planning_runs=0, execution=SimpleNamespace(reset=lambda **kwargs: None))
    monkeypatch.setattr(policy, "_stationary", stationary)
    monkeypatch.setattr(policy, "_plan_entry", reject_full_robot)
    held = replace(found, timestamp=found.timestamp+.2)
    fixtures.fixtures.update(policy, held)
    assert len(checked) == 1 and checked[0][0] is held
    assert policy.phase == "pull" and not policy.release_targets and policy.certificate is None
