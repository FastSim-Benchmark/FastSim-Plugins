"""A partial entry command cannot hide its frozen complete next target.

These deterministic real-model checks use synthetic acknowledged targets;
they are not SDK application receipts or physical tracking evidence.
"""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task import test_serial_entry_hold_reserve_c1 as fixtures

from fastsim_plugin_mission.task.motions.bounded_frame_plan import FramePlanResult
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
parking_prepared = fixtures.parking_prepared
entry_prepared = fixtures.entry_prepared


def full_target(case, *, pull_offset=0., push_offset=.016):
    execution, policy, observed, _, _ = case
    robot = execution.robot
    joints = {frame: robot.model.names[robot.model.frames[robot.model.getFrameId(frame)].parentJoint]
              for frame in (policy.pull.frame, policy.push.frame)}
    positions = dict(observed.positions)
    positions[joints[policy.pull.frame]] += pull_offset
    positions[joints[policy.push.frame]] += push_offset
    return robot.configuration(positions)


def prepare(case, full):
    execution, policy, _, _, _ = case
    policy._entry_geometry_reference_mode = True
    policy._entry_full_reference_q = full
    state, _name = fixtures.prepare(case)
    return execution, policy, state


def test_c1_admits_frozen_full_target_without_reading_mutated_live_path(entry_prepared):
    original = full_target(entry_prepared)
    execution, policy, observed = prepare(entry_prepared, original)
    frozen = execution._prepared_command.policy._entry_full_reference_q
    expected = frozen.copy()
    assert frozen is not original and not frozen.flags.writeable
    # Both the source array and live policy/path may change after C0; C1 owns
    # the prepared complete target, not those mutable scheduling buffers.
    original[:] = full_target(entry_prepared, pull_offset=.003)
    policy._entry_full_reference_q = original
    policy.transfer_path._full_reference_q = original
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    result = fixtures.revalidate(entry_prepared, fresh)
    assert result.phase == "enter" and not result.done
    np.testing.assert_array_equal(frozen, expected)
    assert execution._prepared_command.policy._entry_full_reference_q is frozen


def test_c1_rejects_unsafe_frozen_full_goal_even_when_candidate_and_live_goal_are_safe(entry_prepared):
    execution, policy, observed = prepare(entry_prepared, full_target(entry_prepared, pull_offset=.003))
    policy._entry_full_reference_q = full_target(entry_prepared)
    policy.transfer_path._full_reference_q = policy._entry_full_reference_q
    previous = execution.command_q.copy()
    with pytest.raises(RuntimeError, match="entry full reference rejected: steady_frame_pose"):
        fixtures.revalidate(entry_prepared, replace(observed, timestamp=observed.timestamp+execution.config.dt))
    np.testing.assert_array_equal(execution.command_q, previous)


def test_missing_complete_target_is_explicitly_rejected_not_replaced_by_safe_partial(entry_prepared):
    execution, _, observed = prepare(entry_prepared, None)
    with pytest.raises(RuntimeError, match="entry full reference is missing"):
        fixtures.revalidate(entry_prepared, replace(observed, timestamp=observed.timestamp+execution.config.dt))
    assert execution._prepared_command is None


def test_c1_full_validation_uses_fresh_inactive_geometry_and_preserves_frozen_target(entry_prepared, monkeypatch):
    from fastsim_plugin_mission.task.motions import cartesian_frame_plan as module

    execution, _policy, observed = prepare(entry_prepared, full_target(entry_prepared))
    frozen = execution._prepared_command.policy._entry_full_reference_q.copy()
    validate = module.validate_cartesian_path
    full_checks = []

    def capture(planner, configurations, obstacles, held, **options):
        if np.max(np.abs(configurations[-1]-configurations[0])) > .005:
            full_checks.append((tuple(q.copy() for q in configurations), dict(held)))
        return validate(planner, configurations, obstacles, held, **options)

    monkeypatch.setattr(module, "validate_cartesian_path", capture)
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions={**observed.positions, "grip": observed.positions["grip"]+.00001})
    result = fixtures.revalidate(entry_prepared, fresh)
    assert result.positions["grip"] == fresh.positions["grip"]
    assert len(full_checks) == 1
    for q in full_checks[0][0]:
        assert execution.robot.positions(q)["grip"] == fresh.positions["grip"]
    assert full_checks[0][1]["grip"] == fresh.positions["grip"]
    np.testing.assert_array_equal(execution._prepared_command.policy._entry_full_reference_q, frozen)


def test_serial_partial_restore_preserves_original_goal_and_deadline_but_not_new_observation(
    entry_prepared, monkeypatch,
):
    execution, policy, observed, _, _ = entry_prepared
    robot = execution.robot
    from fastsim_plugin_mission.task.motions import timed_joint_path as module

    monkeypatch.setattr(module, "parameterize_polyline", lambda request: SimpleNamespace(positions=request.waypoints))
    raw, goal = robot.configuration(observed.positions), full_target(entry_prepared)
    result = FramePlanResult(True, "succeeded", (raw, goal), 1, 0., 0., 1, 0., 0)
    limits = {kind: dict.fromkeys(robot.independent, value)
              for kind, value in (("velocity", 1.), ("acceleration", 10.), ("jerk", 100.))}
    path = TimedJointPath(robot, result, limits, execution.config)
    policy.transfer_path = path
    robot.update(goal)
    policy.waypoints = [{frame: robot.pose(frame).copy() for frame in (policy.pull.frame, policy.push.frame)}]
    robot.update(raw)
    policy._entry_full_reference_q = None
    policy._enable_entry_command_transactions()
    policy._follow(observed, observed.obstacles)
    first_token = policy._entry_command_checkpoint
    assert path.index == 0 and not np.array_equal(path.current_q, raw)
    policy._acknowledge_entry_command(first_token)
    first, original_full = path.current_q.copy(), policy._entry_full_reference_q.copy()
    old_progress = policy.last_progress
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions=robot.positions(first))
    policy._release_search_positions = dict(fresh.positions)
    policy._follow(fresh, fresh.obstacles)
    token = policy._entry_command_checkpoint
    assert path.index == 0 and not np.array_equal(path.current_q, first)
    policy.last_time = fresh.timestamp
    policy._restore_unapplied_entry_command(token, fresh.timestamp)
    np.testing.assert_array_equal(path.current_q, first)
    np.testing.assert_array_equal(path.full_reference_q, original_full)
    np.testing.assert_array_equal(policy._entry_full_reference_q, original_full)
    assert policy.last_progress == old_progress and path.index == 0
    assert path._last_timestamp == policy.last_time == fresh.timestamp
    assert policy._entry_deferred_deadline_s == token.deadline_s
    again = replace(fresh, timestamp=fresh.timestamp+execution.config.dt)
    policy._follow(again, again.obstacles)
    repeated = policy._entry_command_checkpoint
    assert repeated.deadline_s == token.deadline_s
    policy._restore_unapplied_entry_command(repeated, again.timestamp)
    assert policy.last_progress == old_progress
