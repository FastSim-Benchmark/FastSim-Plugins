"""A new compound proof is planning-only; jaw authority remains fresh and separate."""
import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task import test_serial_carrier_command_safety as fixtures
from tests.task import test_serial_prepared_command as retained

from fastsim_plugin_mission.task.motions import release_opening
from fastsim_plugin_mission.task.motions.door_execution import DoorRevalidationRequired

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
prepared = retained.prepared


@pytest.fixture
def renewal(controller, monkeypatch):
    execution, policy, state, calls, baseline, _ = controller
    monkeypatch.delattr(policy, "update")
    execution._enable_entry_command_transactions()
    state = replace(state, timestamp=.4)
    policy.phase = "release"
    policy.started = policy.stage_started = policy.last_progress = 0.
    policy.last_time = .2
    policy.reference_world = state.world_from_model.copy()
    policy.waiting_world = state.world_from_model*execution.robot.pose(policy.push.frame)
    policy.stationary_since, policy.stationary_angle = 0., state.measured_angle
    policy._release_search_positions = dict(state.positions)
    policy._issued_positions = dict(state.positions)
    panel = state.obstacles[0]
    room = policy._door_angular_room(panel, state.hinge_pose, state.hinge_axis)
    policy.certified_angle = state.measured_angle-.6*room
    policy.certificate = SimpleNamespace(success=True, status="old")
    policy.entry_transfer_path = object()
    policy.entry_route = ()
    policy.inside_path_clear = True
    policy.release.start(replace(state, timestamp=0.))
    policy.release_targets = {name: state.positions[name] for name in policy.pull.open_joints}
    return execution, policy, state, room, calls, baseline


def update(case, state=None):
    execution, policy, original, *_ = case
    state = original if state is None else state
    execution.robot.update(execution.robot.configuration(state.positions))
    return policy.update(state, state.secondary_goals[0], execution.robot.pose(policy.pull.frame),
                         state.hinge_axis, state.hinge_pose, .01,
                         measured_positions=state.positions, issued_positions=state.positions)


def test_budget_renewal_runs_before_any_new_jaw_proposal(renewal, monkeypatch):
    execution, policy, state, _room, *_ = renewal
    planned = []

    def plan(captured, panel, normal, hinge, axis, direction, hold, obstacles):
        planned.append((captured, hold, obstacles))
        policy.plan_attempts += 1
        policy.certified_angle = captured.measured_angle
        policy.certificate = SimpleNamespace(success=True, status="new")
        policy._release_compound_capture_time = captured.timestamp
        return True

    monkeypatch.setattr(policy, "_plan_entry", plan)
    monkeypatch.setattr(policy, "_release_exit", lambda *a, **kw: pytest.fail("old opening route reached"))
    before = policy.release.progress_time, policy.release._started, policy.last_progress, policy.hold
    update(renewal)
    assert len(planned) == 1 and planned[0][2] == state.obstacles
    assert policy.certified_angle == state.measured_angle
    assert policy.release_targets == {n: state.positions[n] for n in policy.pull.open_joints}
    assert (policy.release.progress_time, policy.release._started, policy.last_progress, policy.hold) == before
    assert not policy.door_stationary and not policy.door_quiet
    monkeypatch.setattr(release_opening, "ReleaseOpening", lambda *a, **kw: pytest.fail("old window cannot open"))
    assert execution.admit_physical_release(
        state, None, {name: value+.0001 for name, value in policy.release_targets.items()}, policy.config.dt,
    ) == policy.release_targets


def test_fresh_jaw_callback_cannot_spend_the_old_and_predicted_budget_twice(renewal, monkeypatch):
    execution, policy, state, room, *_ = renewal
    policy.certified_angle = state.measured_angle-.75*room
    policy.door_stationary = policy.door_quiet = True
    window = max(.2, 2*policy.config.dt)
    panel = replace(state.obstacles[0], angular_velocity=np.array([0., 0., .5*room/window]))
    fresh = replace(state, obstacles=(panel, *state.obstacles[1:]))
    monkeypatch.setattr(release_opening, "ReleaseOpening",
                        lambda *a, **kw: pytest.fail("insufficient remaining room must hold before sweep"))
    requested = {n: state.positions[n]+.0001 for n in policy.pull.open_joints}
    assert execution.admit_physical_release(fresh, None, requested, policy.config.dt) == {
        n: state.positions[n] for n in requested}


def test_an_already_expired_old_certificate_is_never_replanned(renewal, monkeypatch):
    _execution, policy, state, room, *_ = renewal
    policy.certified_angle = state.measured_angle-1.01*room
    monkeypatch.setattr(policy, "_plan_entry", lambda *a, **kw: pytest.fail("expired certificate cannot renew"))
    with pytest.raises(RuntimeError, match="door moved beyond the checked release clearance"):
        update(renewal)


@pytest.mark.parametrize("error", [False, True])
def test_a_rejected_or_exceptional_compound_restores_the_old_proof_then_fails(renewal, monkeypatch, error):
    _execution, policy, _state, _room, *_ = renewal
    fields = ("certificate", "entry_transfer_path", "entry_route", "transfer_reference_world",
              "certified_angle", "certified_motion_steps", "certified_release_steps", "withdrawal",
              "_release_compound_capture_time", "_body_withdrawal_path", "predicted_duration_s")
    before = {name: getattr(policy, name) for name in fields}

    def rejected(*args):
        policy.plan_attempts += 1
        policy.certificate = SimpleNamespace(success=False)
        policy.entry_transfer_path = object()
        policy.entry_route = (object(),)
        policy.certified_angle = 123.
        policy.withdrawal = np.ones(3)
        policy.certified_motion_steps = 999
        policy.plan_status = "synthetic_rejection"
        if error:
            raise RuntimeError("synthetic_planning_error")
        return False

    monkeypatch.setattr(policy, "_plan_entry", rejected)
    with pytest.raises(RuntimeError, match="synthetic_planning_error" if error else "renewal rejected"):
        update(renewal)
    for name, value in before.items():
        actual = getattr(policy, name)
        if isinstance(value, (int, float)):
            assert actual == value
        elif isinstance(value, np.ndarray):
            np.testing.assert_array_equal(actual, value)
        else:
            assert actual is value


def test_actual_execution_discards_a_successful_planning_capture_before_solving_or_submitting(renewal, monkeypatch):
    execution, policy, state, _room, calls, baseline = renewal
    execution._revalidate_after_planning = True

    def plan(captured, *args):
        policy.plan_attempts += 1
        policy.planner.planning_runs += 1
        policy.certified_angle = captured.measured_angle
        policy._release_compound_capture_time = captured.timestamp
        policy.withdrawal = np.array([.02, 0., 0.])
        return True

    monkeypatch.setattr(policy, "_plan_entry", plan)
    with pytest.raises(DoorRevalidationRequired):
        execution.step(state)
    assert len(calls) == baseline and execution._prepared_command is None
    assert execution.diagnostics["entry_plan_status"] == "release_certificate_renewed"
    assert execution.diagnostics["entry_certified_angle_rad"] == state.measured_angle
    assert execution.diagnostics["release_compound_capture_time_s"] == state.timestamp
    assert policy.release_targets == {n: state.positions[n] for n in policy.pull.open_joints}
    assert policy.release.progress_time == policy.release._started == 0.
    assert policy._release_route_proposal_pending
    assert policy._pending_held_release_plan is not None
    # Existing confirmed-planning credit is consumed once for this real jaw
    # progress marker. Further hold captures cannot repeatedly renew it.
    update(renewal, replace(state, timestamp=.5))
    credited = policy.release.progress_time
    assert credited == pytest.approx(.1)
    assert policy._release_planning_credit_marker is not None
    update(renewal, replace(state, timestamp=.55))
    assert policy.release.progress_time == credited and policy.release._started == 0.
    assert policy._pending_held_release_plan is None


@pytest.mark.parametrize("at_half", [False, True])
def test_half_room_is_only_an_earlier_planning_schedule_boundary(renewal, monkeypatch, at_half):
    _execution, policy, state, room, *_ = renewal
    used = room*.5 if at_half else math.nextafter(room*.5, 0.)
    assert state.measured_angle == 0.  # Exact subtraction isolates the one-ULP scheduling boundary.
    policy.certified_angle = -used
    planned = []

    def plan(captured, *args):
        planned.append(captured)
        policy.plan_attempts += 1
        policy.certified_angle = captured.measured_angle
        return True

    def old_path(*args, **kwargs):
        raise RuntimeError("ordinary_checked_opening_path")

    monkeypatch.setattr(policy, "_plan_entry", plan)
    monkeypatch.setattr(policy, "_release_exit", old_path)
    if at_half:
        update(renewal)
        assert len(planned) == 1
    else:
        with pytest.raises(RuntimeError, match="ordinary_checked_opening_path"):
            update(renewal)
        assert not planned


@pytest.mark.parametrize("over", [False, True])
def test_fresh_jaw_sum_budget_includes_equality_without_an_added_epsilon(renewal, monkeypatch, over):
    execution, policy, state, room, *_ = renewal
    policy.certified_angle = state.measured_angle-room*.5
    policy.door_stationary = policy.door_quiet = True
    panel = replace(state.obstacles[0], angular_velocity=np.array([0., 0., room*.5/max(.2, 2*policy.config.dt)]))
    state = replace(state, obstacles=(panel, *state.obstacles[1:]))
    used, predicted = policy._release_angle_budget(state, panel)
    budget = math.nextafter(used+predicted, 0.) if over else used+predicted
    monkeypatch.setattr(policy, "_door_angular_room", lambda *args: budget)

    def existing_sweep(*args, **kwargs):
        raise RuntimeError("original_sweep_required")

    monkeypatch.setattr(release_opening, "ReleaseOpening", existing_sweep)
    requested = {n: state.positions[n]+.0001 for n in policy.pull.open_joints}
    if over:
        assert execution.admit_physical_release(state, None, requested, policy.config.dt) == {
            n: state.positions[n] for n in requested}
    else:
        with pytest.raises(RuntimeError, match="original_sweep_required"):
            execution.admit_physical_release(state, None, requested, policy.config.dt)


@pytest.mark.parametrize("substate", ["unloading", "reserve"])
def test_budget_repair_never_reanchors_an_active_release_substate(renewal, monkeypatch, substate):
    _execution, policy, state, room, *_ = renewal
    policy.release_unloading = substate == "unloading"
    policy._release_reserve_pending = substate == "reserve"
    policy.certified_angle = state.measured_angle-.75*room
    panel = replace(state.obstacles[0], angular_velocity=np.array([0., 0., .5*room/max(.2, 2*policy.config.dt)]))
    state = replace(state, obstacles=(panel, *state.obstacles[1:]))
    old = policy.certified_angle, policy.hold, policy._release_unload_goal_world, policy.release.progress_time
    monkeypatch.setattr(policy, "_plan_entry", lambda *a, **kw: pytest.fail("no substate reanchoring"))
    with pytest.raises(RuntimeError, match="remaining quiet angle budget exhausted"):
        update(renewal, state)
    assert (policy.certified_angle, policy.hold, policy._release_unload_goal_world, policy.release.progress_time) == old


def test_an_exhausted_original_release_deadline_cannot_be_renewed(renewal, monkeypatch):
    _execution, policy, state, _room, *_ = renewal
    deadline = max(5., 100*policy.config.dt)
    late = replace(state, timestamp=deadline+.01)
    monkeypatch.setattr(policy, "_plan_entry", lambda *a, **kw: pytest.fail("no planning credit after stall"))
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        update(renewal, late)
    assert policy.release.progress_time == 0.


@pytest.mark.parametrize("which", ["measured", "certificate", "speed", "dt"])
def test_nonfinite_budget_is_never_opening_permission(renewal, which):
    _execution, policy, state, _room, *_ = renewal
    panel = state.obstacles[0]
    if which == "measured":
        state = replace(state, measured_angle=math.nan)
    elif which == "certificate":
        policy.certified_angle = math.nan
    elif which == "speed":
        panel = SimpleNamespace(angular_velocity=np.array([math.nan, 0., 0.]))
    else:
        policy.config = SimpleNamespace(dt=math.nan)
    with pytest.raises(ValueError, match="requires finite"):
        policy._release_angle_budget(state, panel)


@pytest.mark.parametrize("spent,predicted,deferred", [(.6, .2, False), (.5, .5, False), (.6, .6, True)])
def test_c1_release_joint_budget_only_defers_without_changing_the_frozen_command(
    prepared, spent, predicted, deferred,
):
    execution, policy, state, command, _previous, calls, count = prepared
    owner = execution._prepared_command
    room = owner.angular_room
    owner.policy.certified_angle = state.measured_angle-spent*room
    velocity = np.array([0., 0., predicted*room/max(.2, 2*execution.config.dt)])
    panel = replace(state.obstacles[0], angular_velocity=velocity)
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt,
                    obstacles=(panel, *state.obstacles[1:]))
    mappings = execution._prepared_revalidation_positions()
    before = retained.history(policy)
    previous_q = execution.command_q.copy()
    result = retained.revalidate(execution, fresh)
    if deferred:
        assert type(result).__name__ == "_DeferredDoorQuietCommand" and result.prepared is owner
        assert result.command.positions == command.positions
    else:
        assert result.positions == command.positions
    assert execution._prepared_command is owner and retained.history(policy) == before and len(calls) == count
    assert execution._prepared_revalidation_positions() == mappings
    np.testing.assert_array_equal(execution.command_q, previous_q)


def test_c1_does_not_defer_an_expired_original_certificate(prepared):
    execution, _policy, state, _command, _previous, _calls, _count = prepared
    owner = execution._prepared_command
    owner.policy.certified_angle = state.measured_angle-1.01*owner.angular_room
    with pytest.raises(RuntimeError, match="beyond its original certificate"):
        retained.revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert execution._prepared_command is None


def test_renewal_executes_real_complete_numerical_and_parked_path_admission(renewal, monkeypatch):
    execution, policy, state, _room, *_ = renewal
    execution.robot.update(execution.robot.configuration(state.positions))
    retreat = execution.robot.pose(policy.pull.frame).copy()
    retreat.translation -= retreat.rotation@np.array([.05, 0., 0.])
    inside = execution.robot.pose(policy.push.frame).copy()
    inside.translation -= inside.rotation@np.array([.005, 0., 0.])
    # Only finite route proposals are fixture-owned; numerical planning, full
    # sampled paths, timing, collision and future parking admission are original.
    monkeypatch.setattr(policy, "_entry_exits", lambda *a: ((retreat,),))
    monkeypatch.setattr(policy, "_clear_entry_routes", lambda *a: ((inside,),))
    panel = state.obstacles[0]
    before = (policy.release._started, policy.release.progress_time, policy.last_progress,
              dict(policy.carrier_positions), policy.hold.homogeneous.copy())
    policy._renew_release_certificate(state, panel, np.array([0., 0., 1.]), state.hinge_pose,
                                      state.hinge_axis, policy.direction, state.obstacles)
    assert policy.certificate.success and policy.certificate.steps > 0
    assert len(policy.entry_transfer_path.configurations) > 1 and policy.inside_path_clear
    assert policy.certified_angle == state.measured_angle and policy.plan_attempts > 0
    assert (policy.release._started, policy.release.progress_time, policy.last_progress,
            dict(policy.carrier_positions)) == before[:4]
    np.testing.assert_array_equal(policy.hold.homogeneous, before[4])
