"""Only an actually rejected held preflight enables world-geometry recovery."""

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


def no_routes(monkeypatch):
    calls = []

    def rejected(*args, **kwargs):
        calls.append(args)
        return ()

    monkeypatch.setattr(door_entry_routes, "entry_routes", rejected)
    return calls


def start_held(policy, state, monkeypatch):
    policy.phase = "settle"
    policy.started = policy.stage_started = policy.last_progress = state.timestamp
    policy.progress_angle = policy.last_attempt_angle = state.measured_angle
    policy.waiting_world = state.world_from_model*policy.robot.pose(policy.push.frame)
    policy.hold = policy.robot.pose(policy.pull.frame).copy()
    policy.reference_world = state.world_from_model.copy()
    policy.planner = SimpleNamespace(planning_runs=0, execution=SimpleNamespace(reset=lambda **kwargs: None))

    def stationary(*args, **kwargs):
        policy.door_quiet = policy.door_stationary = True

    monkeypatch.setattr(policy, "_stationary", stationary)


def test_initial_pull_ignores_geometry_only_changes_and_never_builds_world_snapshot(case, monkeypatch):
    policy, state = case
    calls = no_routes(monkeypatch)
    monkeypatch.setattr(policy, "_observe_entry_route_inputs",
                        lambda *args: pytest.fail("initial pull must retain the original angle gate"))
    fixtures.fixtures.update(policy, state)
    before = policy.plan_attempts
    changed = replace(state, timestamp=state.timestamp+.2,
                      positions={**state.positions, "left_x": state.positions["left_x"]+.003})
    fixtures.fixtures.update(policy, changed)
    assert policy.plan_attempts == before == len(calls) == 1
    assert not policy._entry_geometry_retry_active and policy._entry_route_observation is None
    assert policy.last_progress == state.timestamp
    moved_door = replace(changed, timestamp=changed.timestamp+.2, measured_angle=state.measured_angle+.5)
    fixtures.fixtures.update(policy, moved_door)
    assert policy.plan_attempts == before+1 and len(calls) == 2
    assert policy.entry_route_retry_reason == "door_travel"


def test_actual_held_zero_clear_search_enables_recovery_with_current_input_and_deadline(case, monkeypatch):
    policy, state = case
    start_held(policy, state, monkeypatch)
    calls = no_routes(monkeypatch)
    fresh = replace(state, timestamp=state.timestamp+.2)
    fixtures.fixtures.update(policy, fresh)
    assert policy.phase == "pull" and policy._entry_geometry_retry_active
    assert policy.plan_status == "no_clear_tool_route" and len(calls) == 1
    assert policy.entry_route_proposal["selected_clear_count"] == 0
    assert policy._last_entry_route_observation is policy._entry_route_observation
    assert (policy.stage_started, policy.last_progress) == (state.timestamp, state.timestamp)
    changed = replace(fresh, timestamp=fresh.timestamp+.2,
                      positions={**state.positions, "left_x": state.positions["left_x"]+.003})
    fixtures.fixtures.update(policy, changed)
    assert len(calls) == 2 and policy.entry_route_retry_reason == "measured_world_inputs_changed"
    assert policy.last_progress == state.timestamp


@pytest.mark.parametrize("failure", ["stale_proposal", "numeric_rejection"])
def test_non_geometric_or_stale_preflight_failure_cannot_enable_recovery(case, monkeypatch, failure):
    policy, state = case
    start_held(policy, state, monkeypatch)
    policy.entry_route_proposal = {"selected_clear_count": 0}

    def reject(*args):
        policy.plan_attempts += 1
        if failure == "numeric_rejection":
            policy.plan_status = "cartesian_cartesian_ik_rejected"
            policy.entry_route_proposal = {"selected_clear_count": 1}
        else:
            policy.plan_status = "no_clear_tool_route"
        return False

    monkeypatch.setattr(policy, "_plan_entry", reject)
    fixtures.fixtures.update(policy, replace(state, timestamp=state.timestamp+.2))
    assert policy.phase == "pull" and not policy._entry_geometry_retry_active


def test_current_selected_clear_route_cannot_be_mistaken_for_zero_clear_failure(case, monkeypatch):
    policy, state = case
    start_held(policy, state, monkeypatch)

    def reject(*args):
        policy.plan_attempts += 1
        policy.entry_route_proposal = {"selected_clear_count": 1}
        policy._last_entry_route_observation = policy._entry_route_observation
        policy.plan_status = "no_clear_tool_route"
        return False

    monkeypatch.setattr(policy, "_plan_entry", reject)
    fixtures.fixtures.update(policy, replace(state, timestamp=state.timestamp+.2))
    assert policy.phase == "pull" and not policy._entry_geometry_retry_active
