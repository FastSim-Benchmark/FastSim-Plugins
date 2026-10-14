"""Unheld carrier entry retains raw command and measured parking admission."""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task import test_serial_exit_safety as fixtures
from tests.task import test_serial_handoff as stages
from tests.task.test_serial_carrier_command_safety import controller as _controller

from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = _controller


def timed_entry(policy):
    policy.phase = "enter"
    policy.carrier_positions.clear()
    policy.primary_cleared = True
    policy.transfer_path = SimpleNamespace(index=0, sample_count=1, last_tracking_error_m=0.)
    policy.transfer_command_q = None


def test_unheld_carrier_timed_entry_rejects_raw_only_collision(controller, monkeypatch):
    execution, policy, observed, calls, baseline, _ = controller
    timed_entry(policy)
    policy.release_positions = {"grip": .04}
    robot = execution.robot
    changed = replace(observed, timestamp=execution.config.dt,
                      positions={**observed.positions, "right_x": -.2, "grip": .040003})
    raw = robot.configuration(changed.positions)
    bounded = robot.configuration({**changed.positions, "grip": .04})
    execution.command_q = bounded.copy()
    robot.update(raw)
    raw_finger = robot.pose("finger").copy()
    direction = pin.rpy.rpyToMatrix(0., 0., observed.positions["carrier_yaw"]) @ np.array([0., 1., 0.])
    rim_pose = raw_finger.copy()
    rim_pose.translation += direction*(.004-1e-6)
    rim = Obstacle("raw-only-entry-rim", coal.Sphere(.001), rim_pose)
    changed = replace(changed, obstacles=(*policy._without_grasp(observed.obstacles), rim))
    assert policy.planner.validate_segment(bounded, bounded, changed.obstacles, {}) is None
    assert policy.planner.validate_segment(raw, bounded, changed.obstacles, {},
                                          measured_start=True) == "scene_collision"
    validation = policy.planner.validate_segment
    starts, holds = [], []

    def check(start, end, obstacles, held, **kwargs):
        starts.append(robot.positions(start)["grip"])
        holds.append(dict(held))
        return validation(start, end, obstacles, held, **kwargs)

    monkeypatch.setattr(policy.planner, "validate_segment", check)
    prior = execution.command_q.copy()
    with pytest.raises(RuntimeError, match="timed transfer raw measured command rejected: scene_collision"):
        execution.step(changed)
    assert starts == [.04, .040003]
    assert all(not set(policy.carrier_joints) & set(held) for held in holds)
    assert not policy.carrier_positions and len(calls) == baseline
    np.testing.assert_array_equal(execution.command_q, prior)
    np.testing.assert_allclose(robot.pose("finger").homogeneous, raw_finger.homogeneous)


def test_unheld_carrier_timed_entry_accepts_a_checked_base_change(controller, monkeypatch):
    execution, policy, observed, calls, baseline, _ = controller
    timed_entry(policy)
    robot = execution.robot
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": -.2})
    positions = {**observed.positions, "carrier_x": observed.positions["carrier_x"]+.001,
                 "right_x": observed.positions["right_x"]-.001}
    execution.command_q = robot.configuration(positions)
    validation = policy.planner.validate_segment
    final_checks = []

    def check(start, end, obstacles, held, **kwargs):
        final_checks.append((robot.positions(start), robot.positions(end), dict(held), kwargs))
        return validation(start, end, obstacles, held, **kwargs)

    monkeypatch.setattr(policy.planner, "validate_segment", check)
    command = execution.step(observed)
    assert len(final_checks) == 2 and final_checks[-1][3] == {"measured_start": True}
    assert command.positions["carrier_x"] == positions["carrier_x"]
    assert not set(policy.carrier_joints) & set(final_checks[-1][2])
    assert not policy.carrier_positions and len(calls) == baseline
    assert policy.phase == "enter" and policy.planner.planning_runs == 0


def raw_park_case(serial_scene, *, raw_gap_m=.001999):
    backend, motion, observed = serial_scene
    robot = backend._robot
    modeled = replace(observed, timestamp=backend.config.dt, measured_angle=motion.door.target_angle_rad,
                      positions={**observed.positions, "right_x": -.2, "grip": .04})
    raw = {**modeled.positions, "grip": .040003}
    robot.update(robot.configuration(raw))
    pose = robot.pose("finger").copy()
    pose.translation += np.array([0., .003+.001+raw_gap_m, 0.])
    part = Obstacle("raw-park-door-part", coal.Sphere(.001), pose, allowed_frames=frozenset({"finger"}))
    modeled = replace(modeled, obstacles=(*modeled.obstacles, part))
    policy = stages.make_policy(backend.config, motion, robot)
    policy.swept_obstacle_names = (*policy.swept_obstacle_names, part.name)
    return backend, policy, modeled, raw


@pytest.mark.parametrize("phase", ["enter", "withdraw"])
def test_fresh_and_completion_parking_checks_use_raw_aperture_not_model_ulp_clipping(serial_scene, phase):
    _, policy, modeled, raw = raw_park_case(serial_scene)
    stages.start_certified_stage(policy, modeled, phase)
    policy.primary_cleared = True
    policy.retreat_complete = phase == "enter"
    if phase == "withdraw":
        policy.withdrawal_started = True
        policy.waypoints = [{policy.pull.frame: policy.robot.pose(policy.pull.frame),
                             policy.push.frame: policy.robot.pose(policy.push.frame)}]
    # The same nominal 2 mm parking certificate is misleading after upstream
    # ULP clipping: all current geometry passes only for the modeled aperture.
    policy._check_parked_tool(modeled, modeled.hinge_pose, modeled.hinge_axis, modeled.obstacles)
    before = tuple(pose.homogeneous.copy() for pose in policy.robot.data.oMi)
    with pytest.raises(RuntimeError, match="measured parked tool is uncertified"):
        policy.update(modeled, modeled.secondary_goals[0], policy.robot.pose(policy.pull.frame),
                      modeled.hinge_axis, modeled.hinge_pose, .01, measured_positions=raw)
    assert policy.phase == phase and not policy.complete and not policy.entry_revalidated
    assert policy.retreat_complete is (phase == "enter")
    assert modeled.positions["grip"] == .04 and raw["grip"] == .040003
    for expected, actual in zip(before, policy.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(expected, actual.homogeneous)


def test_execution_passes_original_positions_to_policy_while_numeric_positions_remain_bounded(controller, monkeypatch):
    execution, policy, observed, _, _, _ = controller
    timed_entry(policy)
    policy.release_positions = {"grip": .04}
    changed = replace(observed, timestamp=execution.config.dt,
                      positions={**observed.positions, "right_x": -.2, "grip": .040003})
    execution.command_q = execution.robot.configuration({**changed.positions, "grip": .04})
    captures = []

    def observe(modeled, goal, current, *args, measured_positions=None, issued_positions=None):
        captures.append((modeled.positions, measured_positions, issued_positions))
        return current, (), modeled.obstacles

    monkeypatch.setattr(policy, "update", observe)
    execution.step(changed)
    assert captures[0][0]["grip"] == .04
    assert captures[0][1] is changed.positions and captures[0][1]["grip"] == .040003
    assert captures[0][2]["grip"] == .04
    assert captures[0][2]["right_x"] == changed.positions["right_x"]
    assert changed.positions["grip"] == .040003


def test_raw_parking_above_safe_distance_accepts_without_changing_the_numeric_model(serial_scene):
    _, policy, modeled, raw = raw_park_case(serial_scene, raw_gap_m=.002005)
    policy.robot.update(policy.robot.configuration(modeled.positions))
    before = tuple(pose.homogeneous.copy() for pose in policy.robot.data.oMi)
    policy._check_parked_tool(modeled, modeled.hinge_pose, modeled.hinge_axis, modeled.obstacles,
                              measured_positions=raw)
    assert modeled.positions["grip"] == .04 and raw["grip"] == .040003
    for expected, actual in zip(before, policy.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(expected, actual.homogeneous)


def test_nominal_entry_middle_can_be_unsafe_for_future_door_even_with_safe_endpoints(serial_scene):
    backend, motion, observed = serial_scene
    robot = backend._robot
    observed = replace(observed, positions={**observed.positions, "right_x": -.4})
    # Use the real policy's path guard; make_policy isolates this guard for
    # unrelated stage tests whose fake plans contain no actual withdrawal.
    policy = SerialDoorHandoff(backend.config, motion, robot)
    values = tuple(robot.configuration({**observed.positions, "right_x": x}) for x in (-.4, .2, .8))
    robot.update(values[1])
    future_contact = robot.pose(policy.pull.frame).copy()
    rotation = pin.exp3(-observed.hinge_axis*.4)
    inverse_swing = pin.SE3(rotation, observed.hinge_pose.translation-rotation@observed.hinge_pose.translation)
    moving_part = Obstacle("future-middle-only-part", coal.Sphere(.003), inverse_swing*future_contact)
    observed = replace(observed, obstacles=(*observed.obstacles, moving_part))
    policy.swept_obstacle_names = (*policy.swept_obstacle_names, moving_part.name)
    robot.update(values[0])
    before = tuple(pose.homogeneous.copy() for pose in robot.data.oMi)
    assert policy._entry_parked_path_clear((values[0],), observed, observed.hinge_pose,
                                          observed.hinge_axis, observed.obstacles)
    assert policy._entry_parked_path_clear((values[-1],), observed, observed.hinge_pose,
                                          observed.hinge_axis, observed.obstacles)
    assert not policy._entry_parked_path_clear(values, observed, observed.hinge_pose,
                                              observed.hinge_axis, observed.obstacles)
    for expected, actual in zip(before, robot.data.oMi, strict=True):
        np.testing.assert_array_equal(expected, actual.homogeneous)


@pytest.mark.parametrize("count", [0, 4098])
def test_nominal_entry_parking_path_requires_a_bounded_complete_inventory(serial_scene, count):
    backend, motion, observed = serial_scene
    robot = backend._robot
    policy = SerialDoorHandoff(backend.config, motion, robot)
    q = robot.configuration(observed.positions)
    with pytest.raises(ValueError, match="bounded nonempty configuration path"):
        policy._entry_parked_path_clear((q,)*count, observed, observed.hinge_pose,
                                      observed.hinge_axis, observed.obstacles)


@pytest.mark.parametrize("timed", [False, True])
def test_unsafe_command_parking_rejects_before_publishing_a_new_reference(controller, timed):
    execution, policy, observed, calls, baseline, velocities = controller
    policy.carrier_positions.clear()
    policy.primary_cleared = policy.retreat_complete = True
    policy.release_positions = {"grip": .012}
    policy.phase = "enter" if timed else "push"
    robot = execution.robot
    measured = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": .8, "grip": .012})
    actual = robot.configuration(measured.positions)
    candidate = robot.configuration({**measured.positions, "right_x": .2})
    robot.update(candidate)
    future_contact = robot.pose(policy.pull.frame).copy()
    rotation = pin.exp3(-measured.hinge_axis*.4)
    inverse_swing = pin.SE3(rotation, measured.hinge_pose.translation-rotation@measured.hinge_pose.translation)
    moving_part = Obstacle("unsafe-command-future-part", coal.Sphere(.003), inverse_swing*future_contact)
    measured = replace(measured, obstacles=(*policy._without_grasp(measured.obstacles), moving_part))
    policy.swept_obstacle_names = (*policy.swept_obstacle_names, moving_part.name)
    # The command segment clears the current door. Only the remaining future
    # arc makes this candidate parking pose unacceptable.
    assert policy.planner.validate_segment(actual, candidate, measured.obstacles, {}) is None
    policy._check_parked_tool(measured, measured.hinge_pose, measured.hinge_axis, measured.obstacles)
    execution.command_q = actual.copy()
    prior = execution.command_q.copy()
    if timed:
        policy.transfer_path = SimpleNamespace(index=0, sample_count=1, last_tracking_error_m=0.,
                                              configurations=(actual, candidate))
        policy.transfer_command_q = candidate
        # Keep timing/feedback isolated; the raw full-scene segment and parking
        # guards below are the actual production implementations.
        execution._transfer_tracker_path = policy.transfer_path
        execution._transfer_tracker = SimpleNamespace(
            step=lambda *args, **kwargs: candidate, last_command_error_si=0., last_velocity_scale=1.,
            last_tracking_scale=1., last_tracking_error_m=0.,
        )
    else:
        velocities[0][robot.model.joints[robot.model.getJointId("right_x")].idx_v] = -.6/execution.config.dt
    with pytest.raises(RuntimeError, match="measured parked tool is uncertified"):
        execution.step(measured)
    np.testing.assert_array_equal(execution.command_q, prior)
    assert len(calls) == baseline+(not timed)
    assert not policy.complete and policy.phase == ("enter" if timed else "push")


@pytest.mark.parametrize("blocked", [False, True])
def test_unheld_carrier_normal_command_checks_full_scene_middle_before_publication(
    controller, monkeypatch, blocked,
):
    execution, policy, observed, calls, baseline, velocities = controller
    policy.phase = "contact"
    policy.carrier_positions.clear()
    policy.primary_cleared = policy.retreat_complete = True
    policy.release_positions = {"grip": .012}
    robot = execution.robot
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": .8, "grip": .012},
                       obstacles=policy._without_grasp(observed.obstacles))
    actual = robot.configuration(observed.positions)
    candidate = robot.configuration({**observed.positions, "left_x": observed.positions["left_x"]+.1})
    execution.command_q = actual.copy()
    velocities[0][robot.model.joints[robot.model.getJointId("left_x")].idx_v] = .1/execution.config.dt
    if blocked:
        robot.update(pin.interpolate(robot.model, actual, candidate, .5))
        blocker = Obstacle("unheld-static-middle", coal.Sphere(.004), robot.pose(policy.push.frame).copy())
        observed = replace(observed, obstacles=(*observed.obstacles, blocker))
        assert policy.planner.validate_segment(actual, actual, observed.obstacles, {}) is None
        assert policy.planner.validate_segment(candidate, candidate, observed.obstacles, {}) is None
        assert policy.planner.validate_segment(actual, candidate, observed.obstacles, {},
                                              measured_start=True) == "scene_collision"
    else:
        assert policy.planner.validate_segment(actual, candidate, observed.obstacles, {},
                                              measured_start=True) is None
    # Parking the other hand is safe at both ends; the rejection below is the
    # ordinary full-robot static-scene recovery check, not future-door parking.
    policy._check_parked_tool(observed, observed.hinge_pose, observed.hinge_axis, observed.obstacles)
    policy._check_parked_tool(observed, observed.hinge_pose, observed.hinge_axis, observed.obstacles,
                              measured_positions=robot.positions(candidate))
    monkeypatch.setattr(execution._robot_obstacle_window, "select", lambda *args: observed.obstacles[:2])
    validation = policy.planner.validate_segment
    checks = []

    def check(start, end, obstacles, held, **kwargs):
        checks.append((robot.positions(start), robot.positions(end), obstacles, dict(held), kwargs))
        return validation(start, end, obstacles, held, **kwargs)

    monkeypatch.setattr(policy.planner, "validate_segment", check)
    prior = execution.command_q.copy()
    if blocked:
        with pytest.raises(RuntimeError, match="serial raw measured command rejected: scene_collision"):
            execution.step(observed)
        np.testing.assert_array_equal(execution.command_q, prior)
    else:
        command = execution.step(observed)
        assert command.positions["left_x"] == pytest.approx(.3)
    assert len(checks) == 1 and checks[0][4] == {"measured_start": True}
    assert checks[0][0] == observed.positions and checks[0][2] == observed.obstacles
    assert not set(policy.carrier_joints) & set(checks[0][3])
    assert checks[0][3]["grip"] == .012
    assert len(calls) == baseline+1 and policy.planner.planning_runs == 0
    assert not policy.carrier_positions


@pytest.mark.parametrize("error", [.001, .00201])
def test_normal_held_drive_recovery_retains_its_true_reference_with_bounded_raw_start(
    controller, monkeypatch, error,
):
    execution, policy, observed, calls, baseline, _ = controller
    policy.phase = "contact"
    policy.carrier_positions.clear()
    policy.primary_cleared = policy.retreat_complete = True
    measured_grip, drive_grip = .012, .012+error
    policy.release_positions = {"grip": drive_grip}
    robot = execution.robot
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": .8, "grip": measured_grip},
                       obstacles=policy._without_grasp(observed.obstacles))
    execution.command_q = robot.configuration({**observed.positions, "grip": drive_grip})
    validation = policy.planner.validate_segment
    checks = []

    def check(start, end, obstacles, held, **kwargs):
        checks.append((robot.positions(start), robot.positions(end), dict(held), kwargs))
        return validation(start, end, obstacles, held, **kwargs)

    monkeypatch.setattr(policy.planner, "validate_segment", check)
    prior = execution.command_q.copy()
    if error > execution.config.alignment_tolerance_m:
        with pytest.raises(RuntimeError, match="serial raw measured command rejected: held_position_mismatch"):
            execution.step(observed)
        np.testing.assert_array_equal(execution.command_q, prior)
    else:
        command = execution.step(observed)
        assert command.positions["grip"] == drive_grip
    assert len(checks) == 1 and checks[0][3] == {"measured_start": True}
    assert checks[0][0]["grip"] == measured_grip
    assert checks[0][1]["grip"] == checks[0][2]["grip"] == drive_grip
    assert observed.positions["grip"] == measured_grip
    assert len(calls) == baseline+1 and policy.planner.planning_runs == 0
