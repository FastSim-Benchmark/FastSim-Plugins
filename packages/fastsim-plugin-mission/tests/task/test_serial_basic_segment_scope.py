"""A single physical entry worker may reuse only an exact basic segment PASS.

The toy RobotModel, geometry, timed path, feedback and guards are real. Issued
coordinates are synthetic unit inputs, not SDK receipts or native evidence.
Profiling observes the original validator without replacing its trusted method.
"""

import inspect
import sys
from contextlib import contextmanager
from dataclasses import replace

import pytest
from tests.task import test_serial_execution_guard_receipt as fixtures
from tests.task import test_serial_prepared_command as retained

from fastsim_plugin_mission.task.motions import cartesian_frame_plan, serial_handoff
from fastsim_plugin_mission.task.motions.bounded_frame_plan import (
    BoundedFramePlanner,
    FramePlanResult,
    _BasicSegmentScope,
)
from fastsim_plugin_mission.task.motions.door_execution import DoorRevalidationRequired
from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath

np = fixtures.np
coal = fixtures.coal
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
parking_prepared = fixtures.parking_prepared
entry_prepared = fixtures.entry_prepared
entering = fixtures.entering


@contextmanager
def actual_basic_calls(planner):
    """Count the original segment body through public or private adapters."""
    original_profile = sys.getprofile()
    code = BoundedFramePlanner._validate_segment.__code__
    calls = []

    def profile(frame, event, argument):
        if original_profile is not None:
            original_profile(frame, event, argument)
        if event == "call" and frame.f_code is code and frame.f_locals.get("self") is planner:
            values = frame.f_locals
            calls.append((values["start_q"].copy(), values["end_q"].copy(),
                          dict(values["held_positions"]), values["measured_start"]))

    sys.setprofile(profile)
    try:
        yield calls
    finally:
        sys.setprofile(original_profile)


@pytest.fixture
def scoped(entry_prepared):
    execution, policy, state, _, _ = entry_prepared
    raw = execution.robot.configuration(state.positions)
    end = fixtures.fixtures.full_target(entry_prepared, push_offset=.001)
    held = policy._body_holds(state.positions)
    scope = _BasicSegmentScope(policy.planner, state, enabled=True)
    try:
        yield execution, policy, state, raw, end, held, scope
    finally:
        scope.close()


def test_exact_success_reuses_actual_basic_validation_and_restores_start_fk(scoped):
    execution, policy, state, raw, end, held, scope = scoped
    robot = execution.robot
    robot.update(raw)
    expected = tuple(pose.homogeneous.copy() for pose in robot.data.oMi)
    with actual_basic_calls(policy.planner) as calls:
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
        robot.update(end)
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
    assert len(calls) == 1 and calls[0][3] is True
    for before, after in zip(expected, robot.data.oMi, strict=True):
        np.testing.assert_array_equal(before, after.homogeneous)


@pytest.mark.parametrize("mutation", [
    "raw", "partial", "held_value", "held_keys", "measured_start", "root", "scene_pose",
    "permission", "scene_shape", "robot_shape", "placement", "limits", "config", "grid",
    "sample_budget", "self_pairs", "function", "distance",
])
def test_changed_segment_or_collision_context_executes_the_original_validator(scoped, monkeypatch, mutation):
    execution, policy, state, raw, end, held, scope = scoped
    planner, robot = policy.planner, execution.robot
    start, candidate, observed_held, measured = raw.copy(), end.copy(), dict(held), True
    with actual_basic_calls(planner) as calls:
        assert scope.check(start, candidate, state.obstacles, observed_held, measured_start=measured) is None
        if mutation == "raw":
            start[0] += 1e-7
        elif mutation == "partial":
            candidate = .5*(raw+end)
        elif mutation == "held_value":
            observed_held["grip"] += 1e-7
        elif mutation == "held_keys":
            positions = robot.positions(raw)
            name = next(name for name in robot.independent
                        if name not in held and positions[name] == robot.positions(end)[name])
            observed_held[name] = positions[name]
        elif mutation == "measured_start":
            measured = False
        elif mutation == "root":
            state.world_from_model.translation[0] += 1e-7
        elif mutation == "scene_pose":
            state.obstacles[-1].pose.translation[0] += 1e-7
        elif mutation == "permission":
            object.__setattr__(state.obstacles[-1], "allowed_frames", frozenset({policy.push.frame}))
        elif mutation == "scene_shape":
            object.__setattr__(state.obstacles[-1], "shape", coal.Sphere(.002))
        elif mutation in {"robot_shape", "placement"}:
            geometry = robot.geometry.geometryObjects[0]
            if mutation == "robot_shape":
                geometry.geometry = coal.Sphere(.010001)
            else:
                geometry.placement.translation[2] += 1e-7
            robot.geometry.geometryObjects[0] = geometry
        elif mutation == "limits":
            robot.model.lowerPositionLimit[0] -= 1e-7
        elif mutation == "config":
            planner.config = replace(planner.config, safe_distance=planner.config.safe_distance+1e-7)
        elif mutation == "grid":
            planner.collision_joint_step *= .5
        elif mutation == "sample_budget":
            planner.max_collision_samples -= 1
        elif mutation == "self_pairs":
            planner.self_pairs = tuple(reversed(planner.self_pairs))
        elif mutation == "function":
            original = planner._state_status
            monkeypatch.setattr(planner, "_state_status", lambda *a, **k: original(*a, **k))
        else:
            from fastsim_wholebody_qp import model

            original = model.distance
            monkeypatch.setattr(model, "distance", lambda *a, **k: original(*a, **k))
        # A changed context may now be rejected. It must actually be checked.
        scope.check(start, candidate, state.obstacles, observed_held, measured_start=measured)
    assert len(calls) == 2


def test_rejected_basic_segment_never_becomes_a_success_receipt(scoped):
    _, policy, state, raw, end, held, scope = scoped
    rejected = dict(held)
    rejected["grip"] += .0001
    with actual_basic_calls(policy.planner) as calls:
        first = scope.check(raw, end, state.obstacles, rejected, measured_start=True)
        second = scope.check(raw, end, state.obstacles, rejected, measured_start=True)
    assert first == second == "held_position_mismatch" and len(calls) == 2


def test_raw_limit_roundoff_recovery_is_not_the_legal_zero_length_segment(scoped):
    execution, policy, state, raw, _, _, scope = scoped
    robot = execution.robot
    joint = robot.model.joints[robot.model.getJointId("grip")]
    robot.model.upperPositionLimit[joint.idx_q] = state.positions["grip"]-1e-7
    positions, _, roundoff = execution._captured_model_positions(state)
    legal = robot.configuration(positions)
    held = policy._body_holds(positions)
    assert "grip" in roundoff and not np.array_equal(raw, legal)
    with actual_basic_calls(policy.planner) as calls:
        assert scope.check(legal, legal, state.obstacles, held, measured_start=True) is None
        assert scope.check(raw, legal, state.obstacles, held, measured_start=True) is None
    assert len(calls) == 2
    np.testing.assert_array_equal(calls[0][0], legal)
    np.testing.assert_array_equal(calls[1][0], raw)


def test_validator_exception_restores_fk_and_clears_all_earlier_successes(scoped, monkeypatch):
    execution, policy, state, raw, end, held, scope = scoped
    robot, planner = execution.robot, policy.planner
    status = planner._state_status
    original_pose = robot.pose(policy.push.frame).homogeneous.copy()

    def refused(*args, **kwargs):
        robot.update(end)
        raise RuntimeError("synthetic segment exception")

    with actual_basic_calls(planner) as calls:
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
        monkeypatch.setattr(planner, "_state_status", refused)
        with pytest.raises(RuntimeError, match="synthetic segment exception"):
            scope.check(raw, end, state.obstacles, held, measured_start=True)
        np.testing.assert_array_equal(robot.pose(policy.push.frame).homogeneous, original_pose)
        monkeypatch.setattr(planner, "_state_status", status)
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
    assert len(calls) == 3


def test_key_exception_clears_an_old_pass_and_restores_the_valid_start(scoped, monkeypatch):
    execution, policy, state, raw, end, held, scope = scoped
    robot = execution.robot
    robot.update(raw)
    original_pose = robot.pose(policy.push.frame).homogeneous.copy()
    inputs = inspect.getattr_static(_BasicSegmentScope, "_inputs")

    def refused(*args, **kwargs):
        raise RuntimeError("synthetic scope key exception")

    with actual_basic_calls(policy.planner) as calls:
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
        monkeypatch.setattr(_BasicSegmentScope, "_inputs", refused)
        robot.update(end)
        with pytest.raises(RuntimeError, match="synthetic scope key exception"):
            scope.check(raw, end, state.obstacles, held, measured_start=True)
        np.testing.assert_array_equal(robot.pose(policy.push.frame).homogeneous, original_pose)
        monkeypatch.setattr(_BasicSegmentScope, "_inputs", inputs)
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
    assert len(calls) == 2


@pytest.mark.parametrize("invalid", ["shape", "nonfinite"])
def test_invalid_endpoint_retains_original_result_and_clears_prior_pass(scoped, invalid):
    execution, policy, state, raw, end, held, scope = scoped
    bad = end[:-1] if invalid == "shape" else end.copy()
    if invalid == "nonfinite":
        bad[0] = float("nan")
    execution.robot.update(raw)
    original_pose = execution.robot.pose(policy.push.frame).homogeneous.copy()
    with actual_basic_calls(policy.planner) as calls:
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
        execution.robot.update(end)
        assert scope.check(raw, bad, state.obstacles, held, measured_start=True) == "nonfinite_or_invalid_state"
        np.testing.assert_array_equal(execution.robot.pose(policy.push.frame).homogeneous, original_pose)
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
    assert len(calls) == 3


def test_disabled_and_new_capture_scopes_cannot_consume_another_workers_pass(scoped):
    _, policy, state, raw, end, held, scope = scoped
    disabled = _BasicSegmentScope(policy.planner, state, enabled=False)
    fresh = _BasicSegmentScope(policy.planner, replace(state, timestamp=state.timestamp+.1), enabled=True)
    try:
        with actual_basic_calls(policy.planner) as calls:
            assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
            for _ in range(2):
                assert disabled.check(raw, end, state.obstacles, held, measured_start=True) is None
            assert fresh.check(raw, end, state.obstacles, held, measured_start=True) is None
        assert len(calls) == 4
    finally:
        disabled.close()
        fresh.close()


def test_closed_scope_cannot_reuse_or_validate_another_worker(scoped):
    _, policy, state, raw, end, held, scope = scoped
    assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
    scope.close()
    with (actual_basic_calls(policy.planner) as calls,
          pytest.raises(RuntimeError, match="basic segment scope is closed")):
        scope.check(raw, end, state.obstacles, held, measured_start=True)
    assert calls == []


@pytest.fixture
def physical_entry(entering, monkeypatch):
    execution, policy, state, guards = entering
    # The shared fixture normally isolates command assembly with an instance
    # update hook. This case runs the original public Serial update chain.
    monkeypatch.delattr(policy, "update")
    monkeypatch.setattr(SerialDoorHandoff, "_transfer_command_failure",
                        dict(serial_handoff._BASIC_SERIAL_FUNCTIONS)["_transfer_command_failure"])
    policy.started = policy.stage_started = policy.last_progress = state.timestamp-execution.config.dt
    policy.last_time = state.timestamp-execution.config.dt
    policy.progress_angle = state.measured_angle
    policy.direction = 1 if policy.motion.door.target_angle_rad >= state.measured_angle else -1
    policy.stationary_since = state.timestamp-max(.2, 2*execution.config.dt)
    policy.stationary_angle = state.measured_angle
    execution._enable_entry_command_transactions()
    return execution, policy, state, guards


def test_physical_c0_reuses_real_basic_segments_and_fresh_c1_rechecks(physical_entry):
    execution, policy, state, _ = physical_entry
    with actual_basic_calls(policy.planner) as calls:
        command = execution.step(state)
    assert command.phase == "enter" and not command.done
    raw = execution.robot.configuration(state.positions)
    actual_segment = [row for row in calls if row[3] and np.array_equal(row[0], raw)
                      and np.array_equal(row[1], execution.command_q)]
    assert len(actual_segment) == 1
    assert not any("basic_scope" in name for name in vars(execution._prepared_command.policy))
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt)
    with actual_basic_calls(policy.planner) as rechecked:
        assert retained.revalidate(execution, fresh).phase == "enter"
    # Fresh C1 independently admits its complete reference, nominal segment and
    # raw candidate. It must not inherit the successful C0 basic-segment scope.
    assert len(rechecked) >= 3


def test_real_full_reference_refusal_is_not_hidden_by_a_basic_pass(physical_entry, monkeypatch):
    execution, _policy, state, _ = physical_entry
    original = SerialDoorHandoff._entry_full_reference_failure
    seen = []

    def blocked(active, *args, **kwargs):
        failure = original(active, *args, **kwargs)
        seen.append(failure)
        return failure or "synthetic complete reference refusal"

    monkeypatch.setattr(SerialDoorHandoff, "_entry_full_reference_failure", blocked)
    with pytest.raises(RuntimeError, match="synthetic complete reference refusal"):
        execution.step(state)
    assert seen == [None] and execution.closed


def test_unsafe_complete_target_still_fails_its_real_steady_guard(physical_entry):
    execution, policy, state, _ = physical_entry
    robot = execution.robot
    raw = robot.configuration(state.positions)
    joints = {frame: robot.model.names[robot.model.frames[robot.model.getFrameId(frame)].parentJoint]
              for frame in (policy.pull.frame, policy.push.frame)}
    positions = {**state.positions,
                 joints[policy.pull.frame]: state.positions[joints[policy.pull.frame]]+.003,
                 joints[policy.push.frame]: state.positions[joints[policy.push.frame]]+.001}
    goal = robot.configuration(positions)
    plan = FramePlanResult(True, "succeeded", (raw, goal), 1, 0., 0., 1, 0., 0)
    policy.transfer_path = TimedJointPath(robot, plan, execution._transfer_limits, execution.config)
    # A two-point test grid makes the next complete target unsafe immediately;
    # an ordinary Ruckig first microstep could correctly remain within 2 mm.
    raw.setflags(write=False)
    goal.setflags(write=False)
    policy.transfer_path.configurations = (raw, goal)
    policy.transfer_path.sample_count = 1
    policy.transfer_path._current_q = raw
    with (actual_basic_calls(policy.planner) as calls,
          pytest.raises(RuntimeError, match="steady_frame_pose")):
        execution.step(state)
    assert calls and execution.closed
    assert len([row for row in calls if row[3] and np.array_equal(row[0], raw)
                and np.array_equal(row[1], goal)]) == 1


def test_basic_pass_cannot_hide_the_real_strict_tool_clearance(physical_entry):
    execution, policy, state, _ = physical_entry
    robot = execution.robot
    raw = robot.configuration(state.positions)
    robot.update(raw)
    item = next(item for item in policy.push_body_geometry
                if robot.model.frames[item.parentFrame].name == policy.push.frame)
    assert isinstance(item.geometry, coal.Sphere)
    pose = (robot.data.oMi[item.parentJoint]*item.placement).copy()
    radius = .001
    pose.translation[2] += float(item.geometry.radius)+radius+.5*execution.config.safe_distance
    blocker = retained.Obstacle("strict_only_rim", coal.Sphere(radius), pose)
    state = replace(state, obstacles=(*state.obstacles, blocker))
    assert policy.planner.validate_segment(raw, raw, state.obstacles, policy._body_holds(state.positions),
                                          measured_start=True) is None
    with (actual_basic_calls(policy.planner) as calls,
          pytest.raises(RuntimeError, match="strict_tool_scene_clearance")):
        execution.step(state)
    assert calls and execution.closed


@pytest.mark.parametrize("public", ["update", "advance", "step", "validate_segment", "validate_cartesian_path"])
def test_unknown_public_refusal_is_called_instead_of_a_private_fast_path(physical_entry, monkeypatch, public):
    execution, policy, state, _ = physical_entry
    called = []
    error = RuntimeError("synthetic public refusal")

    def reject(*args, **kwargs):
        called.append(True)
        if public in {"validate_segment", "validate_cartesian_path"}:
            return "synthetic_public_refusal"
        raise error

    if public == "update":
        monkeypatch.setattr(policy, "update", reject)
    elif public == "advance":
        monkeypatch.setattr(TimedJointPath, "advance", reject)
    elif public == "step":
        monkeypatch.setattr(FeedbackJointTracker, "step", reject)
    elif public == "validate_segment":
        monkeypatch.setattr(policy.planner, "validate_segment", reject)
    else:
        monkeypatch.setattr(cartesian_frame_plan, "validate_cartesian_path", reject)
    with pytest.raises(RuntimeError, match=r"synthetic.public.refusal"):
        execution.step(state)
    assert called and execution.closed


@pytest.mark.parametrize("outcome", ["exception", "revalidation"])
def test_worker_scope_closes_on_failures_and_command_free_revalidation(physical_entry, monkeypatch, outcome):
    execution, policy, state, _ = physical_entry
    closed = []
    close = _BasicSegmentScope.close

    def inspected(scope):
        try:
            return close(scope)
        finally:
            closed.append(scope)

    monkeypatch.setattr(_BasicSegmentScope, "close", inspected)
    if outcome == "exception":
        def failed(*args, **kwargs):
            raise RuntimeError("synthetic basic guard exception")

        monkeypatch.setattr(policy.planner, "_state_status", failed)
        expected, message = RuntimeError, "synthetic basic guard exception"
    else:
        def recapture(*args, **kwargs):
            raise DoorRevalidationRequired()

        monkeypatch.setattr(policy, "_contact", recapture)
        expected, message = DoorRevalidationRequired, None
    with pytest.raises(expected, match=message):
        execution.step(state)
    assert closed


@pytest.mark.parametrize("function, names", [
    (SerialDoorHandoff.update, ("self", "state", "goal", "current", "axis", "hinge", "delta",
                                "measured_positions", "issued_positions")),
    (TimedJointPath.advance, ("self", "actual_q", "obstacles", "held_positions", "planner", "timestamp",
                             "allow_advance")),
    (FeedbackJointTracker.step, ("self", "reference_q", "actual_q", "held_positions", "planner", "obstacles",
                                "command_guard")),
    (BoundedFramePlanner.validate_segment, ("self", "start_q", "end_q", "obstacles", "held_positions",
                                           "measured_start")),
    (cartesian_frame_plan.validate_cartesian_path, ("planner", "configurations", "obstacles", "held_positions",
                                                   "steady_targets", "strict_tool_frames", "state_guard")),
])
def test_private_scope_does_not_expand_public_method_signatures(function, names):
    assert tuple(inspect.signature(function).parameters) == names
