"""Unapplied serial commands retain history and recheck fresh physical evidence."""

from copy import copy
from dataclasses import replace

import pytest
from tests.task import test_serial_exit_safety as fixtures
from tests.task import test_serial_wholebody_withdrawal as transfer
from tests.task.test_serial_carrier_command_safety import controller as _controller

from fastsim_plugin_mission.task.motions.door_execution import _DeferredDoorQuietCommand

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = _controller


@pytest.fixture
def prepared(controller, monkeypatch):
    execution, policy, observed, calls, _, velocities = controller
    robot = execution.robot
    observed = replace(observed, timestamp=execution.config.dt)
    robot.update(robot.configuration(observed.positions))
    policy.phase = "release"
    policy.reference_world = observed.world_from_model.copy()
    policy.waiting_world = observed.world_from_model*robot.pose(policy.push.frame)
    policy.certified_angle = policy.stationary_angle = observed.measured_angle
    policy.door_stationary = True
    policy.release.start(observed)
    qw, qx, qy, qz = observed.secondary_goals[0].quaternion
    normal = (observed.world_from_model.rotation.T@pin.Quaternion(qw, qx, qy, qz).matrix())[:, 2]
    _, surface = policy._contact(observed.obstacles[0], normal, observed.hinge_pose, observed.hinge_axis, 1.)
    policy.region_point = observed.world_from_model.act(surface)
    previous = robot.configuration({**observed.positions, "left_x": observed.positions["left_x"]+.003})
    execution.command_q = previous.copy()
    velocities[0][robot.model.joints[robot.model.getJointId("left_x")].idx_v] = .0002/execution.config.dt
    command = execution.step(observed)
    count = len(calls)
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("retained command must not solve"))
    monkeypatch.setattr(execution.solver, "reset", lambda **kwargs: pytest.fail("retained command must not reset"))
    monkeypatch.setattr(policy, "update",
                        lambda *args, **kwargs: pytest.fail("retained command must not update policy"))
    return execution, policy, observed, command, previous, calls, count


def revalidate(execution, observed, mappings=None):
    mappings = execution._prepared_revalidation_positions() if mappings is None else mappings
    assert mappings is not None
    return execution._revalidate_prepared_command(
        observed, candidate_positions=mappings[0], reference_positions=mappings[1], previous_positions=mappings[2],
    )


def history(policy):
    return (policy.phase, policy.last_time, policy.last_progress, policy.release.progress_time,
            policy.release._last_observed_time, policy.planner.planning_runs, policy.admitted_frames,
            policy.contact_frame, policy.stationary_since, policy.stationary_angle,
            policy._pending_held_release_plan, policy._release_planning_credit_marker)


def test_fresh_retained_command_preserves_real_multijoint_preload_and_all_history(prepared):
    execution, policy, observed, command, previous, calls, count = prepared
    robot = execution.robot
    mappings = execution._prepared_revalidation_positions()
    assert mappings is not None and mappings[0] == command.positions
    assert mappings[2] == robot.positions(previous)
    assert mappings[0]["left_x"] > mappings[2]["left_x"] > mappings[1]["left_x"]
    before = history(policy)
    waiting = policy.waiting_world.homogeneous.copy()
    region = policy.region.source
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions={**observed.positions, "grip": .00001})
    raw = dict(fresh.positions)
    retained = revalidate(execution, fresh)
    assert not retained.done and retained.phase == command.phase
    assert retained.positions["left_x"] == command.positions["left_x"]
    assert retained.positions["grip"] == raw["grip"]
    assert fresh.positions == raw and len(calls) == count and history(policy) == before
    assert policy.region.source is region
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)
    expected = robot.configuration(raw)
    measured = robot.pose(policy.push.frame).homogeneous.copy()
    robot.update(expected)
    np.testing.assert_allclose(robot.pose(policy.push.frame).homogeneous, measured)
    assert execution.diagnostics["prepared_command_source_sim_time_s"] == observed.timestamp
    assert execution.diagnostics["sim_time_s"] == fresh.timestamp


def test_snapshot_maps_are_detached_and_repeated_revalidation_never_ratchets(prepared):
    execution, policy, observed, _, _, calls, count = prepared
    original = execution._prepared_revalidation_positions()
    changed = execution._prepared_revalidation_positions()
    assert original is not None and changed is not None
    changed[0]["left_x"] += .5
    assert execution._prepared_revalidation_positions() == original
    before = history(policy)
    for multiplier in (1, 2, 3):
        revalidate(execution, replace(observed, timestamp=observed.timestamp+multiplier*execution.config.dt))
        assert execution._prepared_revalidation_positions() == original
    assert history(policy) == before and len(calls) == count


@pytest.mark.parametrize("change", ["carrier", "waiting", "angle", "scene"])
def test_fresh_evidence_rejects_a_retained_candidate_without_changing_history(prepared, change):
    execution, policy, observed, _, _, calls, count = prepared
    positions = dict(observed.positions)
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    if change == "carrier":
        positions["carrier_x"] += .0021
        fresh = replace(fresh, positions=positions)
    elif change == "waiting":
        positions["left_x"] += .0021
        fresh = replace(fresh, positions=positions)
    elif change == "angle":
        fresh = replace(fresh, measured_angle=observed.measured_angle+2*execution._prepared_command.angular_room)
    else:
        robot = execution.robot
        robot.update(robot.configuration(positions))
        blocker = Obstacle("fresh-unexempt-tool-blocker", coal.Sphere(.001), robot.pose(policy.push.frame))
        fresh = replace(fresh, obstacles=(*fresh.obstacles, blocker))
    previous_command = execution.command_q.copy()
    before = history(policy)
    with pytest.raises(RuntimeError):
        revalidate(execution, fresh)
    assert history(policy) == before and len(calls) == count
    assert execution._prepared_revalidation_positions() is None
    np.testing.assert_array_equal(execution.command_q, previous_command)


def test_candidate_carrier_bias_cannot_move_the_original_capture_drift_anchor(prepared):
    execution, policy, observed, _, _, _, _ = prepared
    mappings = execution._prepared_revalidation_positions()
    assert mappings is not None
    mappings[0]["carrier_x"] += .0015
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions={**observed.positions, "carrier_x": observed.positions["carrier_x"]+.0025})
    # The measured drift is within tolerance of the candidate bias, but exceeds
    # the original captured carrier reference; candidate FK is not an anchor.
    assert abs(fresh.positions["carrier_x"]-mappings[0]["carrier_x"]) < execution.config.alignment_tolerance_m
    with pytest.raises(RuntimeError, match="shared carrier drift exceeded tolerance"):
        revalidate(execution, fresh, mappings)
    assert policy.carrier_positions["carrier_x"] == observed.positions["carrier_x"]


def test_new_setpoint_increment_must_fit_the_original_servo_budget(prepared):
    execution, _, observed, _, _, _, _ = prepared
    mappings = execution._prepared_revalidation_positions()
    assert mappings is not None
    mappings[0]["left_x"] = mappings[2]["left_x"]+.0021
    with pytest.raises(RuntimeError, match="fresh drive increment rejected: steady_frame_pose"):
        revalidate(execution, replace(observed, timestamp=observed.timestamp+execution.config.dt), mappings)


def test_raw_roundoff_geometry_is_never_replaced_by_the_legal_model(prepared):
    execution, policy, observed, _, _, _, _ = prepared
    robot = execution.robot
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions={**observed.positions, "grip": .040003})
    model, _, adjustments = execution._captured_model_positions(fresh)
    assert model["grip"] == .04 and adjustments["grip"]["measured"] == .040003
    robot.update(robot.configuration(fresh.positions))
    pose = robot.pose("finger")
    direction = pin.rpy.rpyToMatrix(0., 0., fresh.positions["carrier_yaw"])@np.array([0., 1., 0.])
    pose.translation += direction*(.004+.002-1e-6)
    rim = Obstacle("fresh-raw-finger-rim", coal.Sphere(.001), pose)
    fresh = replace(fresh, obstacles=(*fresh.obstacles, rim))
    assert policy.planner.validate_segment(robot.configuration(model), robot.configuration(model), (rim,), {}) is None
    with pytest.raises(RuntimeError, match="strict_tool_scene_clearance:finger:fresh-raw-finger-rim"):
        revalidate(execution, fresh)
    assert fresh.positions["grip"] == .040003


@pytest.mark.parametrize("cleared", [False, True])
def test_original_handle_permission_survives_only_before_primary_clear(prepared, cleared):
    execution, policy, observed, _, _, _, _ = prepared
    frozen = execution._prepared_command
    snapshot = copy(frozen.policy)
    snapshot.primary_cleared = cleared
    execution._prepared_command = replace(frozen, policy=snapshot)
    robot = execution.robot
    robot.update(robot.configuration(observed.positions))
    finger = next(item for item in policy.pull_body_geometry if robot.model.frames[item.parentFrame].name == "finger")
    center = robot.data.oMi[finger.parentJoint]*finger.placement
    center.translation += pin.rpy.rpyToMatrix(0., 0., observed.positions["carrier_yaw"])@np.array([0., .005, 0.])
    handle = replace(observed.obstacles[1], shape=coal.Sphere(.001), pose=center)
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    obstacles=(observed.obstacles[0], handle))
    if cleared:
        with pytest.raises(RuntimeError, match="strict_tool_scene_clearance"):
            revalidate(execution, fresh)
    else:
        command = revalidate(execution, fresh)
        assert command.phase == "release" and not command.done


def test_revalidation_cannot_extend_the_original_unapplied_time_budget(prepared):
    execution, policy, observed, _, _, _, _ = prepared
    before = history(policy)
    revalidate(execution, replace(observed, timestamp=observed.timestamp+1.))
    deadline = max(5., 100*execution.config.dt)
    with pytest.raises(RuntimeError, match="bounded unapplied interval"):
        revalidate(execution, replace(observed, timestamp=observed.timestamp+deadline+.001))
    assert history(policy) == before


@pytest.mark.parametrize("bad", ["missing", "nonfinite", "phase", "time"])
def test_invalid_fresh_transaction_discards_its_snapshot(prepared, bad):
    execution, policy, observed, _, _, _, _ = prepared
    mappings = execution._prepared_revalidation_positions()
    assert mappings is not None
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    if bad == "missing":
        mappings[0].pop("left_x")
    elif bad == "nonfinite":
        fresh = replace(fresh, positions={**fresh.positions, "grip": float("nan")})
    elif bad == "phase":
        policy.phase = "withdraw"
    else:
        fresh = replace(fresh, timestamp=observed.timestamp-.001)
    with pytest.raises((RuntimeError, ValueError)):
        revalidate(execution, fresh, mappings)
    assert execution._prepared_revalidation_positions() is None


def test_next_step_preflight_and_close_invalidate_prepared_commands(prepared, monkeypatch):
    from fastsim_plugin_mission.task.motions.door_execution import DoorRevalidationRequired

    execution, _, observed, _, _, _, _ = prepared
    assert execution._prepared_revalidation_positions() is not None
    monkeypatch.setattr(execution, "_step", lambda state: (_ for _ in ()).throw(DoorRevalidationRequired()))
    with pytest.raises(DoorRevalidationRequired):
        execution.step(observed)
    assert execution._prepared_revalidation_positions() is None
    execution.close()
    with pytest.raises(RuntimeError, match="no retained preparation"):
        execution._revalidate_prepared_command(observed, candidate_positions={}, reference_positions={},
                                               previous_positions={})


@pytest.mark.parametrize("phase", ["withdraw", "enter"])
@pytest.mark.parametrize("moving", [False, True])
def test_timed_retained_command_never_consumes_another_path_sample(controller, monkeypatch, phase, moving):
    execution, policy, observed, calls, count, _ = controller
    robot = execution.robot
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": -.2, "grip": .012})
    robot.update(robot.configuration(observed.positions))
    transfer.timed_wholebody(policy, observed, robot, phase=phase)
    policy.reference_world = observed.world_from_model.copy()
    policy.release_positions = {"grip": .012}
    policy.region_point = observed.world_from_model.act(observed.obstacles[0].pose.translation)
    execution.command_q = robot.configuration(observed.positions)
    command = execution.step(observed)
    index = policy.transfer_path.index
    before = history(policy)
    monkeypatch.setattr(execution.solver, "reset", lambda **kwargs: pytest.fail("retained path must not reset"))
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    prepared = execution._prepared_command
    prior = execution.command_q.copy()
    if moving:
        panel = replace(fresh.obstacles[0], angular_velocity=np.array([0., 0., 1.]))
        fresh = replace(fresh, obstacles=(panel, fresh.obstacles[1]))
        pause = revalidate(execution, fresh)
        assert isinstance(pause, _DeferredDoorQuietCommand) and pause.prepared is prepared
        assert pause.command.positions == command.positions
        assert pause.command.phase == command.phase and not pause.command.done
        assert pause.command.reference_window == command.reference_window
        np.testing.assert_array_equal(execution.command_q, prior)
    else:
        retained = revalidate(execution, fresh)
        assert retained.positions == command.positions
    assert policy.transfer_path.index == index
    assert history(policy) == before and len(calls) == count


def test_original_certificate_is_not_replaced_by_the_prepared_angle(prepared):
    execution, _, observed, _, _, _, _ = prepared
    snapshot = execution._prepared_command
    original = copy(snapshot.policy)
    original.certified_angle = observed.measured_angle-.75*snapshot.angular_room
    execution._prepared_command = replace(snapshot, policy=original)
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    measured_angle=observed.measured_angle+.5*snapshot.angular_room)
    with pytest.raises(RuntimeError, match="original certificate"):
        revalidate(execution, fresh)


def test_old_contact_permission_requires_its_fresh_raw_inside_witness(prepared):
    execution, policy, observed, _, _, _, _ = prepared
    snapshot = execution._prepared_command
    original = copy(snapshot.policy)
    policy.phase = original.phase = "contact"
    execution._prepared_command = replace(snapshot, policy=original)
    assert original.contact_frame in original.admitted_frames
    panel = replace(observed.obstacles[0], pose=observed.obstacles[0].pose.copy())
    panel.pose.translation[2] += .2
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    obstacles=(panel, observed.obstacles[1]))
    before = history(policy)
    with pytest.raises((RuntimeError, ValueError), match=r"inside|surface"):
        revalidate(execution, fresh)
    assert history(policy) == before


def test_done_observation_never_retains_an_executable_snapshot(prepared, monkeypatch):
    execution, _, observed, command, _, _, _ = prepared
    monkeypatch.setattr(execution, "_step", lambda state: replace(command, done=True))
    assert execution.step(observed).done
    assert execution.closed and execution._prepared_revalidation_positions() is None


def test_pending_retry_retains_only_the_original_remaining_phase_budget(prepared):
    execution, policy, observed, _, _, _, _ = prepared
    frozen = execution._prepared_command
    remaining = .1
    policy.release.progress_time = observed.timestamp-max(5., 100*execution.config.dt)+remaining
    execution._remember_prepared_command(
        observed, frozen.command, *(execution.robot.configuration(mapping) for mapping in frozen.positions),
        observed.obstacles, {name: frozen.positions[0][name] for name in frozen.held_names},
    )
    before = history(policy)
    revalidate(execution, replace(observed, timestamp=observed.timestamp+.05))
    with pytest.raises(RuntimeError, match="original phase progress deadline"):
        revalidate(execution, replace(observed, timestamp=observed.timestamp+remaining+.001))
    assert history(policy) == before


def test_redundant_joint_drift_cannot_hide_behind_safe_fixed_tool_poses(controller, monkeypatch):
    execution, policy, observed, _, _, _ = controller
    robot = execution.robot
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": -.2, "grip": .012, "carrier_yaw": 0.})
    robot.update(robot.configuration(observed.positions))
    transfer.timed_wholebody(policy, observed, robot, phase="enter")
    policy.reference_world = observed.world_from_model.copy()
    policy.release_positions = {"grip": .012}
    policy.region_point = observed.world_from_model.act(observed.obstacles[0].pose.translation)
    execution.command_q = robot.configuration(observed.positions)
    execution.step(observed)
    original = {frame: robot.pose(frame).homogeneous.copy() for frame in (policy.pull.frame, policy.push.frame)}
    displacement = execution.config.max_tracking_error_si+.001
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions={**observed.positions, "carrier_x": observed.positions["carrier_x"]+displacement,
                               "left_x": observed.positions["left_x"]-displacement,
                               "right_x": observed.positions["right_x"]-displacement})
    robot.update(robot.configuration(fresh.positions))
    for frame, expected in original.items():
        np.testing.assert_allclose(robot.pose(frame).homogeneous, expected, atol=1e-15)
    assert policy.planner.validate_segment(robot.configuration(fresh.positions),
                                          robot.configuration(fresh.positions), fresh.obstacles, {}) is None
    with pytest.raises(RuntimeError, match="previous drive tracking error"):
        revalidate(execution, fresh)


def test_fresh_release_quiet_gate_does_not_reuse_the_old_stationary_flag(prepared):
    execution, policy, observed, _, _, _, _ = prepared
    assert policy.door_stationary
    panel = replace(observed.obstacles[0], angular_velocity=np.array([0., 0., 1.]))
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    obstacles=(panel, observed.obstacles[1]))
    before = history(policy)
    prepared = execution._prepared_command
    pause = revalidate(execution, fresh)
    assert isinstance(pause, _DeferredDoorQuietCommand) and pause.prepared is prepared
    assert pause.command.positions == prepared.command.positions
    assert pause.command.phase == prepared.command.phase and not pause.command.done
    assert pause.command.reference_window == prepared.command.reference_window
    assert pause.diagnostics["door_angular_speed_rad_s"] == 1.
    assert pause.diagnostics["quiet_horizon_s"]*pause.diagnostics["door_angular_speed_rad_s"] > (
        pause.diagnostics["quiet_angular_room_rad"])
    assert history(policy) == before


def test_fresh_parked_hand_drift_rechecks_the_entire_remaining_door_arc(controller):
    execution, policy, observed, _, _, _ = controller
    robot = execution.robot
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": .8, "grip": .012})
    robot.update(robot.configuration(observed.positions))
    transfer.timed_wholebody(policy, observed, robot, phase="enter")
    policy.reference_world = observed.world_from_model.copy()
    policy.release_positions = {"grip": .012}
    policy.region_point = observed.world_from_model.act(observed.obstacles[0].pose.translation)
    endpoint = robot.pose(policy.pull.frame)
    radial = endpoint.translation-observed.hinge_pose.translation
    radial -= observed.hinge_axis*(observed.hinge_axis@radial)
    endpoint.translation += radial/np.linalg.norm(radial)*.007
    rotation = pin.exp3(-observed.hinge_axis*execution.motion.door.target_angle_rad*.5)
    inverse_swing = pin.SE3(rotation, observed.hinge_pose.translation-rotation@observed.hinge_pose.translation)
    rim = Obstacle("fresh-future-door-rim", coal.Sphere(.001), inverse_swing*endpoint)
    observed = replace(observed, obstacles=(*policy._without_grasp(observed.obstacles), rim))
    policy.swept_obstacle_names = (*policy.swept_obstacle_names, rim.name)
    execution.command_q = robot.configuration(observed.positions)
    execution.step(observed)
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions={**observed.positions, "right_x": observed.positions["right_x"]+.00195})
    assert policy.planner.validate_segment(robot.configuration(fresh.positions),
                                          robot.configuration(fresh.positions), fresh.obstacles, {}) is None
    policy._check_parked_tool(observed, observed.hinge_pose, observed.hinge_axis, observed.obstacles)
    with pytest.raises(RuntimeError, match="measured parked tool is uncertified"):
        policy._check_parked_tool(fresh, fresh.hinge_pose, fresh.hinge_axis, fresh.obstacles)
    before = history(policy)
    with pytest.raises(RuntimeError, match=r"parked_tool|parked tool"):
        revalidate(execution, fresh)
    assert history(policy) == before
