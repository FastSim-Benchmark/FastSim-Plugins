"""Prepared C1 validates pending parking without observing or advancing it."""

from copy import deepcopy
from dataclasses import replace

import pytest
from tests.task import test_serial_prepared_command as retained
from tests.task.test_serial_carrier_command_safety import controller as _controller

from fastsim_plugin_mission.task.motions.bounded_frame_plan import FramePlanResult
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

np = retained.np
pin = retained.pin
coal = retained.coal
Obstacle = retained.Obstacle
scene = retained.scene
release_scene = retained.release_scene
serial_scene = retained.serial_scene
shared_carrier_scene = retained.shared_carrier_scene
controller = _controller


@pytest.fixture
def parking_prepared(controller, monkeypatch):
    execution, policy, observed, calls, baseline, _ = controller
    robot = execution.robot
    state = replace(observed, timestamp=execution.config.dt,
                    positions={**observed.positions, "right_x": .8, "grip": .012})
    q = robot.configuration(state.positions)
    robot.update(q)
    rim = Obstacle("parking_c1_rim", coal.Sphere(.001), pin.SE3(np.eye(3), np.array([5., 5., 0.])))
    state = replace(state, obstacles=(*policy._without_grasp(state.obstacles), rim))
    policy.swept_obstacle_names = (*policy.swept_obstacle_names, rim.name)
    policy.phase, policy.withdrawal_strategy = "withdraw", "whole_body"
    policy.wholebody_withdrawal_certified = policy.primary_cleared = True
    policy.retreat_complete = False
    policy.carrier_positions.clear()
    policy._carrier_measured_positions.clear()
    assert not policy.carrier_positions and not policy._carrier_measured_positions
    policy.reference_world = state.world_from_model.copy()
    policy.hold = robot.pose(policy.pull.frame).copy()
    policy.waiting_world = state.world_from_model*robot.pose(policy.push.frame)
    policy.certified_angle = policy.stationary_angle = state.measured_angle
    policy.last_progress = 0.
    policy.door_stationary = policy.door_quiet = True
    policy._parking_pending = True
    policy._parking_goal_world = state.world_from_model*robot.pose(policy.pull.frame)
    policy._parking_anchor_world = None
    policy._parking_deadline_s = max(5., 100*execution.config.dt)
    policy._parking_window_start_s = 0.
    policy._parking_window_samples = 2
    policy._parking_last_observation_s = state.timestamp
    policy._parking_window_poses = {
        frame: state.world_from_model*robot.pose(frame) for frame in (policy.pull.frame, policy.push.frame)
    }
    policy._parking_reference_world = {
        frame: pose.copy() for frame, pose in policy._parking_window_poses.items()
    }
    policy.region_point = state.world_from_model.act(state.obstacles[0].pose.translation)
    policy._release_search_positions = dict(state.positions)
    # Synthetic acknowledged coordinates exercise this private boundary;
    # these are not native SDK application receipts or physical evidence.
    policy._issued_positions = dict(state.positions)
    policy.release_positions = {"grip": .012}
    plan = FramePlanResult(True, "succeeded", (q.copy(), q.copy()), 1, 0., 0., 1, 0., 1)
    limits = {kind: dict.fromkeys(robot.independent, value)
              for kind, value in (("velocity", 1.), ("acceleration", 10.), ("jerk", 100.))}
    path = TimedJointPath(robot, plan, limits, execution.config)
    path.index = path.sample_count
    path._current_q = path.configurations[-1]
    path.complete = True
    policy.transfer_path = path
    policy.transfer_reference_world = state.world_from_model.copy()
    policy.transfer_command_q = q.copy()
    policy.waypoints = [{policy.pull.frame: robot.pose(policy.pull.frame).copy(),
                         policy.push.frame: robot.pose(policy.push.frame).copy()}]
    execution.command_q = q.copy()
    command = WholeBodyCommand(dict(state.positions), False, state.measured_angle, .1, 0., None, phase="withdraw")
    execution._remember_prepared_command(state, command, q, q, q, state.obstacles, policy._body_holds(state.positions))
    monkeypatch.setattr(policy, "_observe_parking", lambda *args: pytest.fail("C1 must not observe parking"))
    monkeypatch.setattr(policy, "update", lambda *args, **kwargs: pytest.fail("C1 must not advance the policy"))
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("C1 must not solve"))
    monkeypatch.setattr(execution.solver, "reset", lambda **kwargs: pytest.fail("C1 must not reset"))
    return execution, policy, state, calls, baseline


def parking_history(policy):
    path = policy.transfer_path
    return {
        "phase": policy.phase, "last_progress": policy.last_progress, "retreat_complete": policy.retreat_complete,
        "pending": policy._parking_pending, "deadline": policy._parking_deadline_s,
        "samples": policy._parking_window_samples, "start": policy._parking_window_start_s,
        "last_observation": policy._parking_last_observation_s,
        "goal": policy._parking_goal_world.homogeneous.tolist(),
        "window": {frame: pose.homogeneous.tolist() for frame, pose in policy._parking_window_poses.items()},
        "reference": {frame: pose.homogeneous.tolist() for frame, pose in policy._parking_reference_world.items()},
        "issued": dict(policy._issued_positions),
        "path": (path.index, path.complete, path._last_timestamp, path._last_advance, path._waiting_since),
        "nominal": path.current_q.tolist(), "waypoints": len(policy.waypoints),
    }


def test_successful_c1_keeps_pending_window_nominal_and_applied_active_targets(parking_prepared):
    execution, policy, observed, calls, baseline = parking_prepared
    frozen = execution._prepared_revalidation_positions()
    before = parking_history(policy)
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions={**observed.positions, "grip": .01201})
    result = retained.revalidate(execution, fresh)
    assert not result.done and result.phase == "withdraw"
    assert result.positions["grip"] == .01201
    for name in policy.motion.free_joints:
        assert result.positions[name] == frozen[0][name]
    assert parking_history(policy) == before and len(calls) == baseline
    assert execution._prepared_revalidation_positions() == frozen


def test_prepared_parking_world_goal_and_window_are_detached_from_live_mutable_buffers(parking_prepared):
    execution, policy, _, _, _ = parking_prepared
    frozen = execution._prepared_command.policy
    assert frozen._parking_pending
    assert frozen._parking_goal_world is not policy._parking_goal_world
    assert frozen._parking_window_poses is not policy._parking_window_poses
    assert frozen._parking_reference_world is not policy._parking_reference_world
    saved_goal = frozen._parking_goal_world.homogeneous.copy()
    saved_window = {frame: pose.homogeneous.copy() for frame, pose in frozen._parking_window_poses.items()}
    saved_reference = {frame: pose.homogeneous.copy() for frame, pose in frozen._parking_reference_world.items()}
    policy._parking_goal_world.translation[:] += .1
    policy._parking_window_poses[policy.pull.frame].translation[:] += .2
    for frame in (policy.pull.frame, policy.push.frame):
        assert frozen._parking_reference_world[frame] is not policy._parking_reference_world[frame]
        policy._parking_reference_world[frame].translation[:] += .3
    np.testing.assert_array_equal(frozen._parking_goal_world.homogeneous, saved_goal)
    for frame, expected in saved_window.items():
        np.testing.assert_array_equal(frozen._parking_window_poses[frame].homogeneous, expected)
    for frame, expected in saved_reference.items():
        np.testing.assert_array_equal(frozen._parking_reference_world[frame].homogeneous, expected)


def test_preparation_preserves_absence_of_a_terminal_nominal_world_reference(parking_prepared):
    execution, policy, observed, calls, baseline = parking_prepared
    policy._parking_reference_world = None
    prepared = execution._prepared_command
    mappings = execution._prepared_revalidation_positions()
    configurations = tuple(execution.robot.configuration(mapping) for mapping in mappings)
    execution._remember_prepared_command(
        observed, prepared.command, *configurations, observed.obstacles, policy._body_holds(observed.positions),
    )
    assert execution._prepared_command.policy._parking_reference_world is None
    assert policy._parking_reference_world is None and len(calls) == baseline


def test_c1_left_goal_drift_above_original_limit_refuses_without_parking_mutation(parking_prepared):
    execution, policy, observed, calls, baseline = parking_prepared
    before = parking_history(policy)
    old_command = execution.command_q.copy()
    frame = policy.pull.frame
    parent = execution.robot.model.frames[execution.robot.model.getFrameId(frame)].parentJoint
    name = execution.robot.model.names[parent]
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions={**observed.positions, name: observed.positions[name]+.0021})
    with pytest.raises(RuntimeError, match=f"steady_frame_pose:{frame}"):
        retained.revalidate(execution, fresh)
    assert parking_history(policy) == before and len(calls) == baseline
    np.testing.assert_array_equal(execution.command_q, old_command)


def test_c1_pending_full_hand_remaining_arc_refuses_a_fresh_current_clear_obstacle(parking_prepared):
    execution, policy, observed, calls, baseline = parking_prepared
    robot = execution.robot
    robot.update(robot.configuration(observed.positions))
    remaining = execution.motion.door.target_angle_rad-observed.measured_angle
    rotation = pin.exp3(-observed.hinge_axis*remaining*.5)
    inverse_swing = pin.SE3(rotation, observed.hinge_pose.translation-rotation@observed.hinge_pose.translation)
    moved = replace(observed.obstacles[-1], pose=inverse_swing*robot.pose(policy.pull.frame))
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    obstacles=(*observed.obstacles[:-1], moved))
    q = robot.configuration(fresh.positions)
    assert policy.planner.validate_segment(q, q, fresh.obstacles, policy._body_holds(fresh.positions)) is None
    before = parking_history(policy)
    old_command = execution.command_q.copy()
    with pytest.raises(RuntimeError, match="parked_tool_path_uncertified"):
        retained.revalidate(execution, fresh)
    assert parking_history(policy) == before and len(calls) == baseline
    np.testing.assert_array_equal(execution.command_q, old_command)


def test_fresh_model_chart_keeps_original_parking_world_goal_and_window(parking_prepared):
    execution, policy, observed, calls, baseline = parking_prepared
    offset = .0002
    root = observed.world_from_model.copy()
    root.translation[0] += offset
    shifted = {**observed.positions, "carrier_x": observed.positions["carrier_x"]-offset}
    obstacles = []
    for item in observed.obstacles:
        pose = item.pose.copy()
        pose.translation[0] -= offset
        obstacles.append(replace(item, pose=pose))
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions=shifted, world_from_model=root, obstacles=tuple(obstacles))
    # Model mappings represent the same frozen physical targets in the new
    # chart. The original world goal itself must never be recaptured/replaced.
    mappings = execution._prepared_revalidation_positions()
    for mapping in mappings:
        mapping["carrier_x"] -= offset
    before = deepcopy(parking_history(policy))
    result = retained.revalidate(execution, fresh, mappings)
    assert result.positions["carrier_x"] == shifted["carrier_x"]
    assert parking_history(policy) == before and len(calls) == baseline
