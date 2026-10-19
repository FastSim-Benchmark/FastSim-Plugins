"""A host-selected entry grid retains fresh admission and original clock bounds.

Toy RobotModel fixtures and production planners exercise these private contracts.
Synthetic observations and acknowledgements are not native SDK evidence.
"""

from dataclasses import replace

import pytest
from tests.task import test_serial_basic_segment_scope as execution_fixtures
from tests.task import test_serial_parking_handshake as parking
from tests.task import test_serial_wholebody_withdrawal as transfer
from tests.task.test_revolute_door_motion import start_door

from fastsim_plugin_mission.task.motions.bounded_frame_plan import FramePlanResult
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath

np = transfer.np
coal = transfer.coal
scene = transfer.scene
release_scene = transfer.release_scene
serial_scene = transfer.serial_scene
shared_carrier_scene = transfer.shared_carrier_scene
body_policy = transfer.body_policy
controller = execution_fixtures.controller
parking_prepared = execution_fixtures.parking_prepared
entry_prepared = execution_fixtures.entry_prepared
entering = execution_fixtures.entering
physical_entry = execution_fixtures.physical_entry
terminal = parking.terminal


def joint_limits(robot):
    return {kind: dict.fromkeys(robot.independent, value)
            for kind, value in (("velocity", 1.), ("acceleration", 10.), ("jerk", 100.))}


def new_entry_path(policy, plan, limits):
    return TimedJointPath._with_reference_period(
        policy.robot, plan, limits, policy.config, reference_period_s=2*policy.config.dt,
    )


def complete_plan(start, end):
    return FramePlanResult(True, "succeeded", (start, end), 1, 0., 0., 1, 0., 0)


@pytest.mark.parametrize("phase", ["pull", "release", "enter"])
def test_explicit_new_plan_purpose_selects_the_period_independently_of_phase(body_policy, phase):
    policy, observed, _ = body_policy
    raw = policy.robot.configuration(observed.positions)
    goal = policy.robot.configuration({**observed.positions, "left_x": observed.positions["left_x"]-.005})
    plan, limits = complete_plan(raw, goal), joint_limits(policy.robot)
    policy.phase = phase
    default = policy._time_plan(plan, purpose="body_entry")
    assert default._reference_period_s == policy.config.dt and not default._requires_activation
    policy._entry_transfer_factory = lambda result: new_entry_path(policy, result, limits)
    entry = policy._time_plan(plan, purpose="body_entry")
    ordinary = policy._time_plan(plan)
    assert entry._reference_period_s == 2*policy.config.dt and entry._requires_activation
    assert entry._activation_time_s is None
    assert ordinary._reference_period_s == policy.config.dt and not ordinary._requires_activation
    assert ordinary is not entry and policy.transfer_path is not entry


def test_invalid_or_incomplete_purpose_cannot_reach_the_entry_factory(body_policy):
    policy, observed, _ = body_policy
    q = policy.robot.configuration(observed.positions)
    plan = complete_plan(q, q)
    policy._entry_transfer_factory = lambda result: pytest.fail("invalid purpose reached timing")
    with pytest.raises(ValueError, match="unknown serial transfer timing purpose"):
        policy._time_plan(plan, purpose="release")
    with pytest.raises(RuntimeError, match="rejected transfer prefix"):
        policy._time_plan(replace(plan, success=False), purpose="body_entry")


def test_withdrawal_transition_activates_the_new_path_once_on_that_capture(terminal):
    policy, original, limits = terminal
    observed = replace(original, timestamp=original.timestamp+policy.config.dt)
    robot = policy.robot
    raw = robot.configuration(observed.positions)
    goal = robot.configuration({**observed.positions, "left_x": observed.positions["left_x"]+.005})
    policy._entry_transfer_factory = lambda result: new_entry_path(policy, result, limits)
    path = policy._time_plan(complete_plan(raw, goal), purpose="body_entry")
    robot.update(goal)
    policy.entry_route = (robot.pose(policy.push.frame).copy(),)
    robot.update(raw)
    policy.hold = robot.pose(policy.pull.frame).copy()
    policy.waiting_world = observed.world_from_model*robot.pose(policy.push.frame)
    policy._release_search_positions = dict(observed.positions)
    policy.entry_transfer_path = path
    policy.entry_revalidated = policy.retreat_complete = policy.withdrawal_started = True
    policy.stationary_since = observed.timestamp-max(.2, 2*policy.config.dt)
    policy.stationary_angle = policy.certified_angle = observed.measured_angle
    policy.waypoints.clear()
    transfer.stages.update(policy, observed)
    assert policy.phase == "enter" and policy.transfer_path is path
    assert path._activation_time_s == observed.timestamp and path.index == 0
    assert path._last_advance is None
    np.testing.assert_array_equal(path.current_q, raw)


def test_compound_entry_duration_and_quiet_horizon_use_the_complete_new_grid(body_policy):
    policy, observed, _ = body_policy
    limits = joint_limits(policy.robot)
    policy._entry_transfer_factory = lambda result: new_entry_path(policy, result, limits)
    assert transfer.body_plan(policy, observed) is not None
    entry, withdrawal = policy.entry_transfer_path, policy._body_withdrawal_path
    fine = TimedJointPath(policy.robot, policy.certificate, limits, policy.config)
    assert entry._reference_period_s == 2*policy.config.dt
    assert withdrawal._reference_period_s == policy.config.dt
    assert entry.sample_count < fine.sample_count
    assert entry._certificate_motion_steps >= fine.sample_count
    assert entry._certificate_motion_steps*policy.config.dt+1e-12 >= entry._reference_duration_s
    successful = [attempt for attempt in policy.compound_attempts
                  if attempt["stage"] == "body_entry" and attempt["status"] == "succeeded"]
    assert successful[-1]["timed_duration_s"] == entry._reference_duration_s
    assert entry._reference_duration_s > entry.sample_count*policy.config.dt
    assert policy.certified_motion_steps == withdrawal.sample_count+entry._certificate_motion_steps
    assert policy.predicted_duration_s == policy.certified_motion_steps*policy.capture_interval_s
    underestimated = (withdrawal.sample_count+entry.sample_count)*policy.capture_interval_s
    assert policy.predicted_duration_s > underestimated
    room = policy.config.alignment_tolerance_rad
    speed = room/((underestimated+policy.predicted_duration_s)/2)
    moving = replace(observed.obstacles[0], angular_velocity=np.array([0., 0., speed]))
    policy.phase = "withdraw"
    policy._stationary(observed, moving, 1., angular_room=room)
    assert policy.quiet_horizon_s >= policy.predicted_duration_s
    assert not policy.door_quiet


@pytest.fixture
def host_execution(shared_carrier_scene):
    backend, motion, observed = shared_carrier_scene
    execution = start_door(backend, motion)
    try:
        yield execution, observed
    finally:
        execution.close()


def test_host_selection_is_private_once_and_precedes_planning(host_execution):
    execution, observed = host_execution
    config, dt = execution.config, execution.config.dt
    assert execution.handoff._entry_transfer_factory is None
    execution._set_entry_reference_period(2*dt)
    assert execution.config is config and execution.config.dt == dt
    # Ordinary timing is normally bound by the first execution step.
    execution.handoff.transfer_factory = execution._timed_transfer
    q = execution.robot.configuration(observed.positions)
    plan = complete_plan(q, q)
    entry = execution.handoff._time_plan(plan, purpose="body_entry")
    ordinary = execution.handoff._time_plan(plan)
    assert entry._reference_period_s == 2*dt and ordinary._reference_period_s == dt
    assert entry._tracking_timeout == ordinary._tracking_timeout == max(5., 100*dt)
    with pytest.raises(RuntimeError, match="selected once before serial planning"):
        execution._set_entry_reference_period(2*dt)


@pytest.mark.parametrize("existing", ["started", "transfer", "entry"])
def test_host_cannot_retime_an_existing_execution_or_plan(host_execution, existing):
    execution, _ = host_execution
    if existing == "started":
        execution.started_at = 0.
    elif existing == "transfer":
        execution.handoff.transfer_path = object()
    else:
        execution.handoff.entry_transfer_path = object()
    with pytest.raises(RuntimeError, match="selected once before serial planning"):
        execution._set_entry_reference_period(2*execution.config.dt)
    assert execution.handoff._entry_transfer_factory is None


@pytest.fixture
def coarse_entry(physical_entry):
    execution, policy, state, guards = physical_entry
    previous = policy.transfer_path
    plan = complete_plan(previous.configurations[0], previous.configurations[-1])
    path = new_entry_path(policy, plan, execution._transfer_limits)
    path._activate(state.timestamp)
    policy.transfer_path = path
    return execution, policy, state, guards


def acknowledge_unit_command(execution):
    # A synthetic successful application commits all three owned unit tokens.
    # This is an explicit test input, not an observed SDK acknowledgment.
    execution._acknowledge_entry_command()


def test_first_c0_holds_until_original_activation_period_and_fresh_c1_never_advances(coarse_entry):
    execution, policy, state, _ = coarse_entry
    path, origin = policy.transfer_path, state.timestamp
    raw = execution.robot.configuration(state.positions)
    first = execution.step(state)
    assert first.phase == "enter" and path.index == 0 and path._last_advance is None
    np.testing.assert_array_equal(path.current_q, raw)
    acknowledge_unit_command(execution)
    due = replace(state, timestamp=origin+path._reference_period_s)
    command = execution.step(due)
    assert command.phase == "enter" and path.index == 1
    assert path._last_advance == due.timestamp and path._activation_time_s == origin
    frozen = execution._prepared_command.policy
    before = (path.index, path._last_advance, path._last_timestamp, path._activation_time_s)
    fresh = replace(due, timestamp=due.timestamp+execution.config.dt)
    with execution_fixtures.actual_basic_calls(policy.planner) as calls:
        assert execution_fixtures.retained.revalidate(execution, fresh).phase == "enter"
    assert calls
    assert before == (path.index, path._last_advance, path._last_timestamp, path._activation_time_s)
    assert frozen.transfer_path._reference_period_s == path._reference_period_s
    assert frozen.transfer_path._activation_time_s == origin


def test_unapplied_entry_restore_preserves_activation_and_real_observation_clock(coarse_entry):
    execution, policy, state, _ = coarse_entry
    path, origin = policy.transfer_path, state.timestamp
    execution.step(replace(state, timestamp=origin+path._reference_period_s))
    token = policy._entry_command_checkpoint
    assert token is not None and path.index == 1
    observed_time = path._last_timestamp
    policy._restore_unapplied_entry_command(token, observed_time+execution.config.dt)
    assert path.index == 0 and path._last_advance is None
    assert path._activation_time_s == origin and path._last_timestamp == observed_time
    with pytest.raises(RuntimeError, match="activation cannot be reset"):
        path._activate(observed_time+execution.config.dt)
    raw = execution.robot.configuration(state.positions)
    with pytest.raises(ValueError, match="timestamps must not go backwards"):
        path.advance(raw, state.obstacles, policy._body_holds(state.positions), policy.planner, origin)


def test_coarse_entry_keeps_the_real_complete_reference_refusal(coarse_entry):
    execution, policy, state, _ = coarse_entry
    robot = execution.robot
    raw = robot.configuration(state.positions)
    positions = dict(state.positions)
    joint = robot.model.frames[robot.model.getFrameId(policy.pull.frame)].parentJoint
    positions[robot.model.names[joint]] += .003
    unsafe = robot.configuration(positions)
    # An explicit two-point unit grid makes the complete next reference unsafe;
    # ordinary Ruckig's first microstep can correctly remain within tolerance.
    raw.setflags(write=False)
    unsafe.setflags(write=False)
    path = policy.transfer_path
    path.configurations, path.sample_count, path._current_q = (raw, unsafe), 1, raw
    due = replace(state, timestamp=state.timestamp+path._reference_period_s)
    with pytest.raises(RuntimeError, match="steady_frame_pose"):
        execution.step(due)
    assert execution.closed


def test_coarse_entry_keeps_the_real_strict_tool_clearance(coarse_entry):
    execution, policy, state, _ = coarse_entry
    robot = execution.robot
    raw = robot.configuration(state.positions)
    robot.update(raw)
    item = next(item for item in policy.push_body_geometry
                if robot.model.frames[item.parentFrame].name == policy.push.frame)
    pose = (robot.data.oMi[item.parentJoint]*item.placement).copy()
    radius = .001
    pose.translation[2] += float(item.geometry.radius)+radius+.5*execution.config.safe_distance
    obstacle = execution_fixtures.retained.Obstacle("entry_period_strict_rim", coal.Sphere(radius), pose)
    state = replace(state, obstacles=(*state.obstacles, obstacle))
    assert policy.planner.validate_segment(raw, raw, state.obstacles, policy._body_holds(state.positions),
                                          measured_start=True) is None
    with pytest.raises(RuntimeError, match="strict_tool_scene_clearance"):
        execution.step(state)
    assert execution.closed
