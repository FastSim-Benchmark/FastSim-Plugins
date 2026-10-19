"""Whole-body withdrawal releases carriers only after complete checked transfer."""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task import test_serial_exit_safety as fixtures
from tests.task import test_serial_handoff as stages
from tests.task.test_serial_carrier_command_safety import controller as _controller

from fastsim_plugin_mission.task.motions import door_entry_routes
from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath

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
def body_policy(shared_carrier_scene, monkeypatch):
    backend, motion, observed = shared_carrier_scene
    observed = replace(observed, positions={**observed.positions, "right_x": -.2, "grip": .012},
                       obstacles=(replace(observed.obstacles[0],
                                          pose=pin.SE3(np.eye(3), np.array([0., 1., -.07]))),
                                  observed.obstacles[1]))
    robot = backend._robot
    robot.update(robot.configuration(observed.positions))
    policy = SerialDoorHandoff(backend.config, motion, robot)
    numerical = SimpleNamespace(step=lambda *args: pytest.fail("Cartesian admission must not solve QP"),
                                reset=lambda **kwargs: pytest.fail("Cartesian admission must not reset QP"))
    policy.planner = BoundedFramePlanner(robot, numerical, backend.config)
    limits = {key: {name: value for name in robot.independent}
              for key, value in (("velocity", 1.), ("acceleration", 10.), ("jerk", 100.))}
    policy.transfer_factory = lambda plan: TimedJointPath(robot, plan, limits, backend.config)
    stages.start_certified_stage(policy, observed, "withdraw")
    policy.primary_cleared = True
    policy.carrier_positions = {name: observed.positions[name] for name in policy.carrier_joints}
    policy.held_positions = {"grip": observed.positions["grip"]}
    policy._release_search_positions = observed.positions
    target = robot.pose(policy.pull.frame).copy()
    target.translation -= robot.pose(policy.pull.frame).rotation @ np.array([.05, 0., 0.])
    route = (target,)
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: (route,))

    def entry_routes(*args):
        target = robot.pose(policy.push.frame).copy()
        target.translation -= target.rotation @ np.array([.005, 0., 0.])
        return ((target,),)

    monkeypatch.setattr(policy, "_clear_entry_routes", entry_routes)
    yield policy, observed, route


def body_plan(policy, observed, *, exits=None):
    return policy._plan_body_transfer(
        observed, observed.obstacles[0], np.array([0., 0., 1.]),
        observed.hinge_pose, observed.hinge_axis, 1.,
        observed.world_from_model.inverse()*policy.waiting_world,
        policy._without_grasp(observed.obstacles), exits=exits,
    )


def test_default_withdrawal_keeps_the_shared_carrier_and_inactive_jaw(body_policy):
    policy, observed, _ = body_policy
    assert policy.withdrawal_strategy == "carrier_held"
    assert not policy.wholebody_withdrawal_certified
    assert policy._transfer_holds(observed) == {**policy.carrier_positions, "grip": .012}
    assert policy._body_holds(observed.positions) == {"grip": .012}
    policy.config = replace(policy.config, held_joints=("carrier_yaw",))
    assert policy._body_holds(observed.positions) == {"grip": .012, "carrier_yaw": .07}
    policy.held_positions["left_x"] = observed.positions["left_x"]
    assert policy._body_holds(observed.positions)["left_x"] == observed.positions["left_x"]


@pytest.mark.parametrize("failed_stage", ["exit", "entry"])
def test_failed_compound_transfer_never_discards_carrier_or_keeps_a_prefix(
    body_policy, monkeypatch, failed_stage,
):
    policy, observed, _ = body_policy
    before = dict(policy.carrier_positions)
    prior_entry = policy.entry_transfer_path
    measured_poses = tuple(pose.homogeneous.copy() for pose in policy.robot.data.oMi)
    if failed_stage == "exit":
        monkeypatch.setattr(policy, "_cartesian_plan", lambda *args, **kwargs: None)
    else:
        monkeypatch.setattr(policy, "_body_entry", lambda *args: None)
    assert body_plan(policy, observed) is None
    assert policy.carrier_positions == before and not policy.wholebody_withdrawal_certified
    assert policy.withdrawal_strategy == "carrier_held"
    assert policy._body_withdrawal_path is None
    assert policy.entry_transfer_path is prior_entry
    for expected, actual in zip(measured_poses, policy.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(actual.homogeneous, expected)


def test_complete_model_and_timed_preview_does_not_yet_free_the_carrier(body_policy):
    policy, observed, _ = body_policy
    before = dict(policy.carrier_positions)
    route = body_plan(policy, observed)
    assert route is not None
    assert isinstance(policy._body_withdrawal_path, TimedJointPath)
    assert isinstance(policy.entry_transfer_path, TimedJointPath)
    assert policy.certificate.success and policy.inside_path_clear
    assert policy.carrier_positions == before and not policy.wholebody_withdrawal_certified
    assert policy.withdrawal_strategy == "carrier_held"
    assert policy._transfer_holds(observed)["carrier_x"] == observed.positions["carrier_x"]


@pytest.mark.parametrize("success", [False, True])
def test_pending_wholebody_withdrawal_requires_a_fresh_complete_certificate(
    body_policy, monkeypatch, success,
):
    policy, observed, route = body_policy
    policy.withdrawal_strategy = "whole_body"
    policy.withdrawal_plan_pending = True
    if success:
        policy.config = replace(policy.config, held_joints=("carrier_yaw",))
        policy.held_positions["carrier_yaw"] = observed.positions["carrier_yaw"]
    policy.waypoints = [{policy.pull.frame: route[-1], policy.push.frame: policy.robot.pose(policy.push.frame)}]
    before = dict(policy.carrier_positions)
    assert set(policy.carrier_joints) <= set(policy._transfer_holds(observed))
    if not success:
        monkeypatch.setattr(policy, "_body_entry", lambda *args: None)
    fresh = replace(observed, timestamp=policy.config.dt)
    if success:
        stages.update(policy, fresh)
        assert policy.wholebody_withdrawal_certified and not policy.carrier_positions
        assert not policy.withdrawal_plan_pending and policy.transfer_command_q is None
        assert policy.transfer_path is policy._body_withdrawal_path
        assert policy._transfer_holds(fresh) == {"grip": .012, "carrier_yaw": .07}
        assert policy._body_holds(fresh.positions) == {"grip": .012, "carrier_yaw": .07}
    else:
        with pytest.raises(RuntimeError, match="whole-body withdrawal rejected"):
            stages.update(policy, fresh)
        assert policy.carrier_positions == before and not policy.wholebody_withdrawal_certified
        assert policy.withdrawal_plan_pending and policy.transfer_command_q is None


def test_fresh_wholebody_replan_regenerates_orientation_after_small_measured_servo_drift(
    body_policy, monkeypatch,
):
    policy, observed, _ = body_policy
    preview = body_plan(policy, observed)
    assert preview is not None and not policy.wholebody_withdrawal_certified
    policy.withdrawal_strategy = "whole_body"
    policy.withdrawal_plan_pending = True
    old_endpoint = preview[-1].copy()
    policy.waypoints = [{policy.pull.frame: old_endpoint,
                         policy.push.frame: policy.robot.pose(policy.push.frame)}]
    old_withdrawal = old_endpoint.translation-policy.robot.pose(policy.pull.frame).translation
    policy.withdrawal = old_withdrawal.copy()
    # This toy's shared yaw reproduces a wrist orientation tracking excursion.
    # It remains inside the captured carrier and waiting-world budgets; the
    # strict translation-only route contract must still reject its old goal.
    fresh = replace(observed, timestamp=policy.config.dt,
                    positions={**observed.positions, "carrier_yaw": observed.positions["carrier_yaw"]+.0001})
    robot = policy.robot
    robot.update(robot.configuration(fresh.positions))
    measured = robot.pose(policy.pull.frame).copy()
    policy._check_carrier(fresh)
    obstacles = policy._without_grasp(fresh.obstacles)
    assert np.linalg.norm(pin.log3(measured.rotation.T@old_endpoint.rotation)) > 1e-8
    with pytest.raises(ValueError, match="fixed-orientation translations only"):
        door_entry_routes.route_clear(robot, policy.pull.frame, policy.pull_body_geometry,
                                      (old_endpoint,), obstacles, policy.config.safe_distance)
    generated = []

    def fresh_routes(*args):
        target = robot.pose(policy.pull.frame).copy()
        target.translation -= target.rotation @ np.array([.03, 0., 0.])
        generated.append(target.copy())
        return ((target,),)

    monkeypatch.setattr(policy, "_exit_routes", fresh_routes)
    original_plan = policy._plan_body_transfer
    plan_keywords = []

    def plan(*args, **kwargs):
        plan_keywords.append(dict(kwargs))
        return original_plan(*args, **kwargs)

    monkeypatch.setattr(policy, "_plan_body_transfer", plan)
    stages.update(policy, fresh)
    assert plan_keywords == [{}] and len(generated) == 1
    np.testing.assert_array_equal(generated[0].rotation, measured.rotation)
    assert policy.wholebody_withdrawal_certified and not policy.carrier_positions
    assert not policy.withdrawal_plan_pending and policy.transfer_command_q is None
    actual_endpoint = policy.waypoints[-1][policy.pull.frame]
    np.testing.assert_array_equal(policy.withdrawal, actual_endpoint.translation-measured.translation)
    assert np.linalg.norm(policy.withdrawal-old_withdrawal) > .01
    assert isinstance(policy.transfer_path, TimedJointPath)
    assert isinstance(policy.entry_transfer_path, TimedJointPath)


@pytest.mark.parametrize("rotating", [False, True])
def test_raw_waiting_tool_pose_refuses_before_any_transfer_playback(body_policy, monkeypatch, rotating):
    policy, observed, _ = body_policy
    policy.wholebody_withdrawal_certified = True
    policy.carrier_positions.clear()
    name = "carrier_yaw" if rotating else "carrier_x"
    tolerance = policy.config.alignment_tolerance_rad if rotating else policy.config.alignment_tolerance_m
    if rotating:
        # Raw yaw changes both the full orientation and the waiting arm's
        # position; neither excursion may be hidden by the numeric capture.
        modeled = replace(observed, timestamp=policy.config.dt)
        raw = {**modeled.positions, name: observed.positions[name]+tolerance+1e-7}
    else:
        modeled = replace(observed, timestamp=policy.config.dt,
                          positions={**observed.positions, name: observed.positions[name]+tolerance-1e-7})
        raw = {**modeled.positions, name: observed.positions[name]+tolerance+1e-7}
    policy.robot.update(policy.robot.configuration(modeled.positions))
    expected = policy.robot.pose(policy.push.frame).homogeneous.copy()
    monkeypatch.setattr(policy, "_follow", lambda *args: pytest.fail("raw hold must reject before playback"))
    with pytest.raises(RuntimeError, match="measured world hold exceeded tolerance"):
        policy.update(modeled, modeled.secondary_goals[0], policy.robot.pose(policy.pull.frame),
                      modeled.hinge_axis, modeled.hinge_pose, .01, measured_positions=raw)
    assert policy._release_search_positions is raw and policy.transfer_command_q is None
    np.testing.assert_array_equal(policy.robot.pose(policy.push.frame).homogeneous, expected)


def test_explicit_locks_on_every_carrier_disable_wholebody_branch_before_planning(body_policy):
    policy, observed, _ = body_policy
    policy.config = replace(policy.config, held_joints=policy.carrier_joints)
    assert body_plan(policy, observed) is None
    assert policy.planner.planning_runs == 0
    assert not policy.wholebody_withdrawal_certified
    assert policy.carrier_positions == {name: observed.positions[name] for name in policy.carrier_joints}


def timed_wholebody(policy, observed, robot, *, phase="withdraw"):
    policy.phase = phase
    policy.withdrawal_strategy = "whole_body"
    policy.wholebody_withdrawal_certified = True
    policy.carrier_positions.clear()
    policy._carrier_measured_positions.clear()
    assert not policy.carrier_positions and not policy._carrier_measured_positions
    policy.primary_cleared = True
    robot.update(robot.configuration(observed.positions))
    policy.waiting_world = observed.world_from_model*robot.pose(policy.push.frame)
    policy.hold = robot.pose(policy.pull.frame).copy()
    policy.retreat_complete = phase == "enter"
    policy._release_search_positions = observed.positions
    policy.transfer_path = SimpleNamespace(index=0, sample_count=1, last_tracking_error_m=0.,
                                          configurations=(robot.configuration(observed.positions),),
                                          current_q=robot.configuration(observed.positions))
    policy.transfer_command_q = None


def fake_feedback(execution, policy, candidate):
    execution._transfer_tracker_path = policy.transfer_path
    execution._transfer_tracker = SimpleNamespace(
        step=lambda *args, **kwargs: candidate.copy(), last_command_error_si=0., last_velocity_scale=1.,
        last_tracking_scale=1., last_tracking_error_m=0., command_q=candidate.copy(),
    )


def test_real_feedback_shortens_an_unsafe_full_command_after_all_transfer_guards(controller, monkeypatch):
    from fastsim_wholebody_qp.model import distance

    from fastsim_plugin_mission.task.motions.cartesian_frame_plan import validate_cartesian_path
    from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker

    execution, policy, observed, calls, baseline, _ = controller
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": -.2, "grip": .012},
                       obstacles=policy._without_grasp(observed.obstacles))
    robot = execution.robot
    timed_wholebody(policy, observed, robot)
    policy.release_positions = {"grip": .012}
    actual = robot.configuration(observed.positions)
    previous = robot.configuration({**observed.positions, "right_x": -.199})
    nominal = robot.configuration({**observed.positions, "right_x": -.198})
    full = robot.configuration({**observed.positions, "right_x": -.197})
    rim_pose = robot.pose(policy.pull.frame).copy()
    rim_pose.translation += rim_pose.rotation @ np.array([.0085, 0., 0.])
    rim = Obstacle("first-feedback-rim", coal.Sphere(.001), rim_pose)
    observed = replace(observed, obstacles=(*observed.obstacles, rim))
    held = policy._body_holds(observed.positions)
    steady = {policy.push.frame: observed.world_from_model.inverse()*policy.waiting_world}
    frames = policy._strict_tool_frames()
    # The nominal path clears the whole tool. Only the retained drive offset
    # turns its full feedback increment into a sub-2mm command geometry.
    assert validate_cartesian_path(policy.planner, (actual, nominal), observed.obstacles, held,
                                   steady_targets=steady, strict_tool_frames=frames) is None
    for start in (previous, actual):
        assert policy.planner.validate_segment(start, full, observed.obstacles, held,
                                              measured_start=start is actual) is None
        failure = validate_cartesian_path(policy.planner, (start, full), observed.obstacles, held,
                                          steady_targets=steady, strict_tool_frames=frames)
        assert failure == "strict_tool_scene_clearance:right:first-feedback-rim"
        assert validate_cartesian_path(policy.planner, (start, nominal), observed.obstacles, held,
                                       steady_targets=steady, strict_tool_frames=frames) is None
    robot.update(actual)
    expected_poses = tuple(item.homogeneous.copy() for item in robot.data.oMi)
    expected_positions = dict(observed.positions)
    execution.command_q = previous.copy()
    policy.transfer_command_q = nominal.copy()
    tracker = FeedbackJointTracker(robot, execution.config, execution._transfer_limits["velocity"],
                                   previous, actual)
    execution._transfer_tracker = tracker
    execution._transfer_tracker_path = policy.transfer_path
    check = policy._transfer_command_failure
    inspected = []

    def admission(*args, **kwargs):
        candidate = args[2]
        np.testing.assert_array_equal(kwargs["reference_q"], nominal)
        np.testing.assert_array_equal(kwargs["previous_command_q"], previous)
        if len(inspected) < 3:
            np.testing.assert_array_equal(tracker.command_q, previous)
            np.testing.assert_array_equal(tracker.reference_q, actual)
        reason = check(*args, **kwargs)
        inspected.append((candidate.copy(), reason))
        return reason

    monkeypatch.setattr(policy, "_transfer_command_failure", admission)
    monkeypatch.setattr(policy.planner.execution, "step", lambda *args: pytest.fail("no numerical solve"))
    monkeypatch.setattr(policy.planner.execution, "reset", lambda **kwargs: pytest.fail("no history reset"))
    command = execution.step(observed)
    assert len(inspected) == 4  # Full, previous, half, and the independent final guard.
    assert "strict_tool_scene_clearance:right:first-feedback-rim" in inspected[0][1]
    assert all(reason is None for _, reason in inspected[1:])
    np.testing.assert_allclose(inspected[0][0], full, rtol=0., atol=1e-15)
    np.testing.assert_array_equal(inspected[1][0], previous)
    np.testing.assert_allclose(inspected[2][0], nominal, rtol=0., atol=1e-15)
    np.testing.assert_array_equal(inspected[3][0], inspected[2][0])
    assert command.positions["right_x"] == pytest.approx(-.198)
    np.testing.assert_array_equal(tracker.command_q, execution.command_q)
    np.testing.assert_array_equal(tracker.reference_q, nominal)
    np.testing.assert_array_equal(policy.transfer_command_q, nominal)
    assert not tracker.command_q.flags.writeable and not tracker.reference_q.flags.writeable
    assert observed.positions == expected_positions and not policy.carrier_positions
    assert len(calls) == baseline and policy.planner.planning_runs == 0
    for expected, actual_pose in zip(expected_poses, robot.data.oMi, strict=True):
        np.testing.assert_array_equal(actual_pose.homogeneous, expected)
    collider = next(item for item in policy.pull_body_geometry
                    if robot.model.frames[item.parentFrame].name == policy.pull.frame)
    for positions, expected_gap in ((full, .0015), (execution.command_q, .0025)):
        robot.update(positions)
        pose = robot.data.oMi[collider.parentJoint]*collider.placement
        assert distance(collider.geometry, pose, rim.shape, rim.pose)[0] == pytest.approx(expected_gap)
    robot.update(actual)


@pytest.mark.parametrize("rotating", [False, True])
@pytest.mark.parametrize("phase", ["withdraw", "enter"])
def test_existing_stationary_servo_preload_preserves_the_original_physical_hold(controller, rotating, phase):
    execution, policy, observed, calls, baseline, _ = controller
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": -.2, "grip": .012})
    robot = execution.robot
    timed_wholebody(policy, observed, robot, phase=phase)
    policy.release_positions = {"grip": .012}
    frame = policy.push.frame if phase == "withdraw" else policy.pull.frame
    arm = "left_x" if phase == "withdraw" else "right_x"
    preload = ({"carrier_yaw": observed.positions["carrier_yaw"]+.03} if rotating else
               {arm: observed.positions[arm]+.004})
    if phase == "enter":
        # Independent carrier and arm offsets compose through actual FK.
        preload.update(carrier_x=observed.positions["carrier_x"]+.001)
        if not rotating:
            preload[arm] = observed.positions[arm]+.003
    previous = robot.configuration({**observed.positions, **preload})
    execution.command_q = previous.copy()
    target = policy.waiting_world if phase == "withdraw" else observed.world_from_model*policy.hold
    original_hold = target.homogeneous.copy()
    actual = robot.configuration(observed.positions)
    robot.update(previous)
    biased = robot.pose(frame).copy()
    robot.update(actual)
    measured = robot.pose(frame).copy()
    assert (np.linalg.norm(biased.translation-measured.translation) > execution.config.alignment_tolerance_m
            or np.linalg.norm(pin.log3(measured.rotation.T@biased.rotation))
            > execution.config.alignment_tolerance_rad)
    policy._check_measured_transfer_hold(observed)
    policy.check_transfer_command(observed, actual, actual, observed.hinge_pose,
                                  observed.hinge_axis, observed.obstacles,
                                  reference_q=actual, previous_command_q=actual)
    # Absolute setpoint FK lies outside the physical world-hold tolerance.
    # A retained, unchanged setpoint is still required to support a loaded servo.
    with pytest.raises(RuntimeError, match=f"command rejected: steady_frame_pose:{frame}"):
        policy.check_transfer_command(observed, actual, previous, observed.hinge_pose,
                                      observed.hinge_axis, observed.obstacles)
    command = execution.step(observed)
    np.testing.assert_array_equal(execution.command_q, previous)
    assert command.positions == robot.positions(previous) and len(calls) == baseline
    assert policy.planner.planning_runs == 0
    retained = policy.waiting_world if phase == "withdraw" else observed.world_from_model*policy.hold
    np.testing.assert_array_equal(retained.homogeneous, original_hold)
    np.testing.assert_allclose((observed.world_from_model*robot.pose(frame)).homogeneous,
                               original_hold)


def test_real_feedback_can_advance_the_pulling_hand_without_dropping_waiting_servo_preload(controller):
    execution, policy, observed, calls, baseline, _ = controller
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": -.2, "grip": .012})
    robot = execution.robot
    timed_wholebody(policy, observed, robot)
    policy.release_positions = {"grip": .012}
    previous = robot.configuration({**observed.positions, "left_x": observed.positions["left_x"]+.004})
    execution.command_q = previous.copy()
    nominal = robot.configuration({**observed.positions, "right_x": observed.positions["right_x"]-.00005})
    policy.transfer_command_q = nominal.copy()
    command = execution.step(observed)
    assert len(calls) == baseline and command.positions["left_x"] == pytest.approx(.204)
    assert command.positions["right_x"] < observed.positions["right_x"]
    np.testing.assert_array_equal(execution._transfer_tracker.reference_q, nominal)
    assert robot.positions(execution._transfer_tracker.command_q)["left_x"] == pytest.approx(.204)


@pytest.mark.parametrize("rotating", [False, True])
@pytest.mark.parametrize("phase", ["withdraw", "enter"])
def test_new_feedback_displacement_has_no_preload_exemption(controller, rotating, phase):
    execution, policy, observed, calls, baseline, _ = controller
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": -.2, "grip": .012})
    robot = execution.robot
    timed_wholebody(policy, observed, robot, phase=phase)
    policy.release_positions = {"grip": .012}
    actual = robot.configuration(observed.positions)
    frame = policy.push.frame if phase == "withdraw" else policy.pull.frame
    arm = "left_x" if phase == "withdraw" else "right_x"
    previous_values = {**observed.positions, arm: observed.positions[arm]+.004}
    if phase == "enter":
        previous_values.update(carrier_x=observed.positions["carrier_x"]+.001,
                               right_x=observed.positions["right_x"]+.003)
    previous = robot.configuration(previous_values)
    execution.command_q = previous.copy()
    candidate_values = {**previous_values, arm: previous_values[arm]+.0021}
    if rotating:
        robot.update(previous)
        target_position = robot.pose(frame).translation.copy()
        angle = observed.positions["carrier_yaw"]+.0201
        # Keep the setpoint's waiting position exactly unchanged, so rejection
        # specifically checks its new rotation rather than a position excursion.
        branch_y = 1. if phase == "withdraw" else 0.
        arm_x = (target_position[1]-branch_y*np.cos(angle))/np.sin(angle)
        candidate_values.update(carrier_yaw=angle,
                                carrier_x=target_position[0]-arm_x*np.cos(angle)+branch_y*np.sin(angle))
        candidate_values[arm] = arm_x
    candidate = robot.configuration(candidate_values)
    assert policy.planner.validate_segment(actual, candidate, observed.obstacles, {"grip": .012}) is None
    policy.transfer_command_q = actual.copy()
    fake_feedback(execution, policy, candidate)
    with pytest.raises(RuntimeError, match=f"command rejected: steady_frame_pose:{frame}"):
        execution.step(observed)
    assert len(calls) == baseline and policy.planner.planning_runs == 0
    np.testing.assert_array_equal(execution.command_q, previous)
    target = policy.waiting_world if phase == "withdraw" else observed.world_from_model*policy.hold
    np.testing.assert_allclose((observed.world_from_model*robot.pose(frame)).homogeneous, target.homogeneous)


@pytest.mark.parametrize("phase", ["withdraw", "enter"])
def test_nominal_world_hold_violation_cannot_be_hidden_by_a_stationary_drive(controller, phase):
    execution, policy, observed, calls, baseline, _ = controller
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": -.2, "grip": .012})
    robot = execution.robot
    timed_wholebody(policy, observed, robot, phase=phase)
    policy.release_positions = {"grip": .012}
    frame = policy.push.frame if phase == "withdraw" else policy.pull.frame
    arm = "left_x" if phase == "withdraw" else "right_x"
    previous = robot.configuration({**observed.positions, "carrier_x": observed.positions["carrier_x"]+.001,
                                    arm: observed.positions[arm]+.003})
    execution.command_q = previous.copy()
    policy.transfer_command_q = robot.configuration({**observed.positions, arm: observed.positions[arm]+.0021})
    fake_feedback(execution, policy, previous)
    with pytest.raises(RuntimeError, match=f"reference rejected: steady_frame_pose:{frame}"):
        execution.step(observed)
    assert len(calls) == baseline and policy.planner.planning_runs == 0
    np.testing.assert_array_equal(execution.command_q, previous)
    target = policy.waiting_world if phase == "withdraw" else observed.world_from_model*policy.hold
    np.testing.assert_allclose((observed.world_from_model*robot.pose(frame)).homogeneous, target.homogeneous)


def test_preloaded_drive_candidate_still_requires_strict_full_scene_clearance(controller):
    execution, policy, observed, calls, baseline, _ = controller
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": -.2, "grip": .012})
    robot = execution.robot
    timed_wholebody(policy, observed, robot)
    policy.release_positions = {"grip": .012}
    actual = robot.configuration(observed.positions)
    previous = robot.configuration({**observed.positions, "left_x": observed.positions["left_x"]+.004})
    candidate = robot.configuration({**observed.positions, "left_x": observed.positions["left_x"]+.0055})
    robot.update(candidate)
    pose = robot.pose(policy.push.frame).copy()
    pose.translation += pose.rotation@np.array([.0055, 0., 0.])
    rim = Obstacle("servo-command-only-rim", coal.Sphere(.001), pose)
    observed = replace(observed, obstacles=(*observed.obstacles, rim))
    assert policy.planner.validate_segment(actual, candidate, observed.obstacles, {"grip": .012}) is None
    policy.check_transfer_command(observed, actual, previous, observed.hinge_pose,
                                  observed.hinge_axis, observed.obstacles,
                                  reference_q=actual, previous_command_q=previous)
    execution.command_q = previous.copy()
    policy.transfer_command_q = actual.copy()
    fake_feedback(execution, policy, candidate)
    with pytest.raises(RuntimeError, match="strict_tool_scene_clearance:left:servo-command-only-rim"):
        execution.step(observed)
    assert len(calls) == baseline
    np.testing.assert_array_equal(execution.command_q, previous)


def test_enter_static_preload_cannot_exempt_a_real_future_door_arc_violation(controller):
    execution, policy, observed, calls, baseline, _ = controller
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": .8, "grip": .012},
                       obstacles=policy._without_grasp(observed.obstacles))
    robot = execution.robot
    timed_wholebody(policy, observed, robot, phase="enter")
    policy.release_positions = {"grip": .012}
    actual = robot.configuration(observed.positions)
    previous = robot.configuration({**observed.positions,
                                    "carrier_x": observed.positions["carrier_x"]+.001,
                                    "right_x": observed.positions["right_x"]+.003})
    robot.update(previous)
    future_pose = robot.pose(policy.pull.frame).copy()
    radial = future_pose.translation-observed.hinge_pose.translation
    radial -= observed.hinge_axis*(observed.hinge_axis@radial)
    future_pose.translation += radial/np.linalg.norm(radial)*.0055
    rotation = pin.exp3(-observed.hinge_axis*.4)
    inverse_swing = pin.SE3(rotation, observed.hinge_pose.translation-rotation@observed.hinge_pose.translation)
    part = Obstacle("static-preload-future-rim", coal.Sphere(.001), inverse_swing*future_pose)
    observed = replace(observed, obstacles=(*observed.obstacles, part))
    policy.swept_obstacle_names = (*policy.swept_obstacle_names, part.name)
    # Actual and nominal parking are safe; the same static two-joint drive
    # offset intersects a future door position despite clearing today's scene.
    assert policy.planner.validate_segment(actual, previous, observed.obstacles, {"grip": .012}) is None
    policy._check_parked_tool(observed, observed.hinge_pose, observed.hinge_axis, observed.obstacles)
    policy.check_transfer_command(observed, actual, actual, observed.hinge_pose,
                                  observed.hinge_axis, observed.obstacles,
                                  reference_q=actual, previous_command_q=actual)
    with pytest.raises(RuntimeError, match="measured parked tool is uncertified"):
        policy._check_parked_tool(observed, observed.hinge_pose, observed.hinge_axis, observed.obstacles,
                                  measured_positions=robot.positions(previous))
    execution.command_q = previous.copy()
    policy.transfer_command_q = actual.copy()
    fake_feedback(execution, policy, previous)
    original_hold = policy.hold.homogeneous.copy()
    with pytest.raises(RuntimeError, match="command rejected: parked_tool_path_uncertified"):
        execution.step(observed)
    assert len(calls) == baseline and policy.planner.planning_runs == 0
    np.testing.assert_array_equal(execution.command_q, previous)
    np.testing.assert_array_equal(policy.hold.homogeneous, original_hold)
    np.testing.assert_allclose(robot.pose(policy.pull.frame).homogeneous, original_hold)


def test_safe_raw_jaw_roundoff_does_not_turn_a_nominal_reference_into_an_illegal_target(controller):
    execution, policy, observed, calls, baseline, _ = controller
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": -.2, "grip": .0400003})
    robot = execution.robot
    timed_wholebody(policy, observed, robot)
    policy.release_positions = {"grip": .04}
    bounded = robot.configuration({**observed.positions, "grip": .04})
    finger = robot.pose("finger").homogeneous.copy()
    policy.transfer_path.current_q = bounded.copy()
    execution.command_q = bounded.copy()
    command = execution.step(observed)
    assert len(calls) == baseline and command.positions["grip"] == .04
    assert observed.positions["grip"] == .0400003
    np.testing.assert_array_equal(execution.command_q, bounded)
    np.testing.assert_array_equal(robot.pose("finger").homogeneous, finger)


@pytest.mark.parametrize("offset", [.0015, .0021])
def test_feedback_command_preserves_waiting_tool_pose_or_refuses_before_publication(
    controller, offset,
):
    execution, policy, observed, calls, baseline, _ = controller
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": -.2, "grip": .012})
    robot = execution.robot
    timed_wholebody(policy, observed, robot)
    policy.release_positions = {"grip": .012}
    actual = robot.configuration(observed.positions)
    execution.command_q = actual.copy()
    command_q = robot.configuration({**observed.positions, "left_x": observed.positions["left_x"]+offset})
    assert policy.planner.validate_segment(actual, command_q, observed.obstacles, {"grip": .012}) is None
    policy.transfer_command_q = actual.copy()
    execution._transfer_tracker_path = policy.transfer_path
    execution._transfer_tracker = SimpleNamespace(
        step=lambda *args, **kwargs: command_q.copy(), last_command_error_si=0., last_velocity_scale=1.,
        last_tracking_scale=1., last_tracking_error_m=0.,
    )
    expected = robot.pose(policy.push.frame).homogeneous.copy()
    if offset > policy.config.alignment_tolerance_m:
        with pytest.raises(RuntimeError, match="whole-body transfer command rejected: steady_frame_pose:left"):
            execution.step(observed)
        np.testing.assert_array_equal(execution.command_q, actual)
    else:
        command = execution.step(observed)
        assert command.positions["left_x"] == pytest.approx(observed.positions["left_x"]+offset)
    assert len(calls) == baseline
    np.testing.assert_array_equal(robot.pose(policy.push.frame).homogeneous, expected)


def test_inactive_jaw_roundoff_keeps_raw_geometry_in_the_strict_command_guard(controller):
    execution, policy, observed, calls, baseline, _ = controller
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": -.2, "grip": .0400003})
    robot = execution.robot
    timed_wholebody(policy, observed, robot)
    policy.release_positions = {"grip": .04}
    raw = robot.configuration(observed.positions)
    bounded = robot.configuration({**observed.positions, "grip": .04})
    robot.update(raw)
    finger = robot.pose("finger").copy()
    rim_pose = finger.copy()
    rim_pose.translation += finger.rotation @ np.array([0., .004+.0019999, 0.])
    rim = Obstacle("raw-strict-tool-rim", coal.Sphere(.001), rim_pose)
    observed = replace(observed, obstacles=(*policy._without_grasp(observed.obstacles), rim))
    # Legacy sampled full-robot collision permits nonpenetrating tracking room;
    # this additional transfer gate retains the full 2 mm tool margin.
    assert policy.planner.validate_segment(raw, bounded, observed.obstacles,
                                          {"grip": .04}, measured_start=True) is None
    policy.check_transfer_command(observed, bounded, bounded, observed.hinge_pose,
                                  observed.hinge_axis, observed.obstacles)
    execution.command_q = bounded.copy()
    with pytest.raises(RuntimeError, match="strict_tool_scene_clearance:finger:raw-strict-tool-rim"):
        execution.step(observed)
    assert len(calls) == baseline and observed.positions["grip"] == .0400003
    np.testing.assert_array_equal(execution.command_q, bounded)
    np.testing.assert_array_equal(robot.pose("finger").homogeneous, finger.homogeneous)


@pytest.mark.parametrize("confirmed", [False, True])
def test_only_host_confirmed_transfer_planning_excludes_a_long_progress_interval(body_policy, confirmed):
    policy, observed, route = body_policy
    policy.last_time = policy.config.dt
    policy.last_progress = .0
    policy._previous_capture_planned = True
    policy.waypoints = [{policy.pull.frame: route[-1], policy.push.frame: policy.robot.pose(policy.push.frame)}]
    policy.withdrawal_started = True
    # A stationary fake reference isolates the phase clock. It makes no model
    # feasibility claim; actual motion/command checks have separate tests above.
    policy.transfer_path = SimpleNamespace(
        current_q=policy.robot.configuration(observed.positions), complete=False,
        advance=lambda actual, *args: actual.copy(),
    )
    policy.best_error = 1e6
    if confirmed:
        policy.note_planning_capture_held(policy.last_time)
    later = replace(observed, timestamp=policy.last_time+max(5., 100*policy.config.dt)+3.)
    policy.best_error = 0.  # Prevent an unchanged pose from manufacturing progress.
    angle, stage_started = policy.certified_angle, policy.stage_started
    if confirmed:
        stages.update(policy, later)
        assert policy.last_progress == pytest.approx(later.timestamp-policy.config.dt)
        assert policy.stage_started == stage_started and policy.certified_angle == angle
        assert policy._pending_held_transfer_plan is None
        with pytest.raises(RuntimeError, match="withdraw stalled"):
            stages.update(policy, replace(later, timestamp=later.timestamp+max(5., 100*policy.config.dt)+3.))
    else:
        with pytest.raises(RuntimeError, match="withdraw stalled"):
            stages.update(policy, later)
        assert policy.last_progress == 0.


def test_transfer_phase_change_does_not_consume_previous_phase_planning_credit(body_policy, monkeypatch):
    policy, observed, _ = body_policy
    policy.last_time = policy.config.dt
    policy.last_progress = 0.
    policy._previous_capture_planned = True
    policy.note_planning_capture_held(policy.last_time)
    policy.phase = "enter"
    # Stop after the real credit/freshness gate so this clock test does not
    # assert an unrelated entry certificate or physical parking condition.
    monkeypatch.setattr(policy, "_contact", lambda *args: (_ for _ in ()).throw(RuntimeError("after clock")))
    with pytest.raises(RuntimeError, match="after clock"):
        stages.update(policy, replace(observed, timestamp=20.))
    assert policy.last_progress == 0. and policy._pending_held_transfer_plan is None
