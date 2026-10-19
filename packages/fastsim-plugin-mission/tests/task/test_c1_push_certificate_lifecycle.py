"""Released-transfer certificates do not lock a later prepared push to its entry angle.

Real toy geometry and the production preparation/revalidation methods exercise
this boundary. Joint observations are synthetic unit inputs, not SDK evidence.
"""

from dataclasses import replace

import pytest
from tests.task import test_serial_parking_c1 as fixtures

from fastsim_plugin_mission.task.motions import cartesian_frame_plan
from fastsim_plugin_mission.task.motions.door_execution import _DeferredDoorQuietCommand
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

np = fixtures.np
pin = fixtures.pin
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
parking_prepared = fixtures.parking_prepared


def prepare_stage(case, phase, *, angle=None, old_certificate=None, remaining_phase_budget=None):
    execution, policy, observed, calls, baseline = case
    if angle is None:
        angle = execution.motion.door.target_angle_rad*(1. if phase == "finish" else .5)
    panel = replace(observed.obstacles[0], pose=observed.obstacles[0].pose.copy())
    panel.pose.translation[2] = -.053
    state = replace(observed, measured_angle=angle, obstacles=(panel, *observed.obstacles[1:]))
    robot = execution.robot
    q = robot.configuration(state.positions)
    robot.update(q)
    original_certificate = policy.certified_angle
    policy._transition(phase, state.timestamp)
    if remaining_phase_budget is not None:
        policy.last_progress = state.timestamp-max(5., 100*execution.config.dt)+remaining_phase_budget
    policy.retreat_complete = policy.inside_complete = policy.primary_cleared = True
    policy.carrier_positions.clear()
    policy.transfer_path = policy.transfer_command_q = None
    policy.waypoints.clear()
    policy.reference_world = state.world_from_model.copy()
    policy.hold = robot.pose(policy.pull.frame).copy()
    policy.waiting_world = state.world_from_model*robot.pose(policy.push.frame)
    policy.certified_angle = original_certificate if old_certificate is None else old_certificate
    policy.stationary_angle = state.measured_angle
    policy.stationary_since = state.timestamp
    policy._release_search_positions = dict(state.positions)
    policy._issued_positions = dict(state.positions)
    hinge = state.world_from_model.inverse()*state.hinge_pose
    axis = state.world_from_model.rotation.T@state.hinge_axis
    qw, qx, qy, qz = state.secondary_goals[0].quaternion
    normal = (state.world_from_model.rotation.T@pin.Quaternion(qw, qx, qy, qz).matrix())[:, 2]
    panel, = [item for item in state.obstacles if item.name == execution.motion.handoff.push_geometry]
    _, surface = policy._contact(panel, normal, hinge, axis, policy.direction)
    assert policy.contact_frame in policy.admitted_frames
    assert policy.region_distance <= policy.config.alignment_tolerance_m
    state = replace(state, obstacles=(replace(panel, allowed_frames=policy.admitted_frames), *state.obstacles[1:]))
    policy.region_point = state.world_from_model.act(surface)
    execution.command_q = q.copy()
    command = WholeBodyCommand(dict(state.positions), False, state.measured_angle, .1, 0., None, phase=phase)
    execution._remember_prepared_command(
        state, command, q, q, q, state.obstacles, policy._body_holds(state.positions),
    )
    assert len(calls) == baseline
    return execution, policy, state, calls, baseline


def history(policy):
    return {
        "phase": policy.phase, "started": policy.started, "stage_started": policy.stage_started,
        "last_time": policy.last_time, "last_progress": policy.last_progress,
        "progress_angle": policy.progress_angle, "certified_angle": policy.certified_angle,
        "stationary_angle": policy.stationary_angle, "stationary_since": policy.stationary_since,
        "push_start_angle": policy.push_start_angle, "complete": policy.complete,
        "admitted_frames": policy.admitted_frames, "contact_frame": policy.contact_frame,
        "retreat_complete": policy.retreat_complete, "inside_complete": policy.inside_complete,
        "carrier": dict(policy.carrier_positions), "issued": dict(policy._issued_positions),
        "region_point": policy.region_point.tolist(), "hold": policy.hold.homogeneous.tolist(),
        "root": policy.reference_world.homogeneous.tolist(), "planning_runs": policy.planner.planning_runs,
        "parking_window_start": policy._parking_window_start_s,
        "parking_samples": policy._parking_window_samples,
        "parking_last_observation": policy._parking_last_observation_s,
        "release_progress_time": policy.release.progress_time,
        "transfer_path": policy.transfer_path, "transfer_command": policy.transfer_command_q,
    }


def revalidate_unchanged(case, fresh):
    execution, policy, _, calls, baseline = case
    before = history(policy)
    frozen, deadline = execution._prepared_command, execution._prepared_command.phase_deadline_s
    mappings = execution._prepared_revalidation_positions()
    robot = execution.robot
    robot.update(robot.configuration(fresh.positions))
    poses = tuple(pose.homogeneous.copy() for pose in robot.data.oMi)
    try:
        result = fixtures.retained.revalidate(execution, fresh)
        assert execution._prepared_command is frozen
        assert frozen.phase_deadline_s == deadline
        assert execution._prepared_revalidation_positions() == mappings
        return result
    finally:
        assert history(policy) == before and len(calls) == baseline
        for expected, actual in zip(poses, robot.data.oMi, strict=True):
            np.testing.assert_array_equal(expected, actual.homogeneous)


@pytest.mark.parametrize("phase", ["contact", "push", "finish"])
def test_fresh_prepared_post_entry_angle_can_leave_the_old_certificate_without_advancing(
    parking_prepared, monkeypatch, phase,
):
    case = prepare_stage(parking_prepared, phase)
    execution, policy, state, _, _ = case
    frozen = execution._prepared_command
    assert abs(state.measured_angle-frozen.policy.certified_angle) > frozen.angular_room
    checked_paths, parked_checks = [], []
    validate = cartesian_frame_plan.validate_cartesian_path
    parked = SerialDoorHandoff._check_parked_tool

    def checked(planner, configurations, obstacles, held, **options):
        checked_paths.append((configurations, options))
        return validate(planner, configurations, obstacles, held, **options)

    def checked_parking(active, *args, **kwargs):
        parked_checks.append(dict(kwargs["measured_positions"]))
        return parked(active, *args, **kwargs)

    monkeypatch.setattr(cartesian_frame_plan, "validate_cartesian_path", checked)
    monkeypatch.setattr(SerialDoorHandoff, "_check_parked_tool", checked_parking)
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt)
    result = revalidate_unchanged(case, fresh)
    assert result.phase == phase and not result.done and result.measured_angle == state.measured_angle
    assert result.positions == execution._prepared_revalidation_positions()[0]
    assert len(checked_paths) == 3 and len(parked_checks) == 2
    assert all(options["strict_tool_frames"] == policy._strict_tool_frames()
               and callable(options["state_guard"]) for _, options in checked_paths)
    assert checked_paths[0][1]["steady_targets"] and checked_paths[1][1]["steady_targets"]
    assert checked_paths[2][1]["steady_targets"] == {}


@pytest.mark.parametrize("phase", ["settle", "release", "withdraw", "enter", "contact", "push", "finish"])
def test_every_prepared_phase_still_rejects_fresh_angle_outside_its_own_room(parking_prepared, phase):
    case = prepare_stage(parking_prepared, phase)
    execution, _, state, _, _ = case
    room = execution._prepared_command.angular_room
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt,
                    measured_angle=state.measured_angle+2*room)
    with pytest.raises(RuntimeError, match="prepared angle budget"):
        revalidate_unchanged(case, fresh)
    assert execution._prepared_command is None


@pytest.mark.parametrize("phase", ["settle", "release", "withdraw", "enter"])
def test_supported_and_released_transfer_still_rejects_the_original_certificate(parking_prepared, phase):
    case = prepare_stage(parking_prepared, phase)
    execution, _, state, _, _ = case
    assert abs(state.measured_angle-execution._prepared_command.policy.certified_angle) > (
        execution._prepared_command.angular_room)
    with pytest.raises(RuntimeError, match="original certificate"):
        revalidate_unchanged(case, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert execution._prepared_command is None


@pytest.mark.parametrize("phase", ["push", "finish"])
def test_post_entry_overshoot_is_rejected_even_when_the_fresh_prepared_angle_matches(parking_prepared, phase):
    execution, policy, _, _, _ = parking_prepared
    angle = execution.motion.door.target_angle_rad+policy.direction*2*policy.goal_tolerance
    case = prepare_stage(parking_prepared, phase, angle=angle)
    execution, _, state, _, _ = case
    with pytest.raises(RuntimeError, match="serial push overshot"):
        revalidate_unchanged(case, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert execution._prepared_command is None


@pytest.mark.parametrize("phase", ["contact", "push", "finish"])
def test_post_entry_still_requires_a_fresh_inside_admitted_witness(parking_prepared, phase):
    case = prepare_stage(parking_prepared, phase)
    execution, _, state, _, _ = case
    panel = replace(state.obstacles[0], pose=state.obstacles[0].pose.copy())
    panel.pose.translation[2] += .2
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt,
                    obstacles=(panel, *state.obstacles[1:]))
    with pytest.raises((RuntimeError, ValueError), match=r"inside|surface"):
        revalidate_unchanged(case, fresh)
    assert execution._prepared_command is None


@pytest.mark.parametrize("phase", ["release", "withdraw", "enter"])
def test_transfer_quiet_guard_still_uses_fresh_velocity(parking_prepared, phase):
    angle = parking_prepared[2].measured_angle
    case = prepare_stage(parking_prepared, phase, angle=angle, old_certificate=angle)
    execution, _, state, _, _ = case
    panel = replace(state.obstacles[0], angular_velocity=np.array([0., 0., 1.]))
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt,
                    obstacles=(panel, *state.obstacles[1:]))
    prepared = execution._prepared_command
    previous_command = execution.command_q.copy()
    pause = revalidate_unchanged(case, fresh)
    assert isinstance(pause, _DeferredDoorQuietCommand) and pause.prepared is prepared
    assert pause.command.positions == prepared.command.positions
    assert pause.command.phase == phase and not pause.command.done
    assert pause.command.reference_window == prepared.command.reference_window
    assert pause.command.measured_angle == fresh.measured_angle
    assert pause.diagnostics["door_angular_speed_rad_s"] == 1.
    assert pause.diagnostics["door_angular_speed_rad_s"]*pause.diagnostics["quiet_horizon_s"] > (
        pause.diagnostics["quiet_angular_room_rad"])
    np.testing.assert_array_equal(execution.command_q, previous_command)


@pytest.mark.parametrize("phase", ["contact", "push"])
def test_post_entry_keeps_the_original_phase_deadline(parking_prepared, phase):
    case = prepare_stage(parking_prepared, phase, remaining_phase_budget=.1)
    execution, _, state, _, _ = case
    deadline = execution._prepared_command.phase_deadline_s
    assert deadline is not None
    with pytest.raises(RuntimeError, match="original phase progress deadline"):
        revalidate_unchanged(case, replace(state, timestamp=deadline+.001))
