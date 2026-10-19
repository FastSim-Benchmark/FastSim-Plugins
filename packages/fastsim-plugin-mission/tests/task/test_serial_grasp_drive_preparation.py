"""Retained-grasp preparation uses applied drive authority and original holds.

The RobotModel and path guards are real; issued references in these unit tests
are explicitly synthetic and do not claim a physical SDK application.
"""

from dataclasses import FrozenInstanceError, replace
from itertools import pairwise
from types import SimpleNamespace

import pytest
from tests.task import test_serial_carrier_command_safety as fixtures
from tests.task import test_serial_prepared_command as retained

from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

np = fixtures.np
pin = fixtures.pin
coal = fixtures.coal
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller


@pytest.fixture
def preparing(controller):
    execution, policy, observed, _, _, _ = controller
    policy.phase = "settle"
    policy.started = policy.stage_started = policy.last_progress = observed.timestamp
    policy.waiting_world = observed.world_from_model*execution.robot.pose(policy.push.frame)
    policy.reference_world = observed.world_from_model.copy()
    policy.door_stationary = policy.door_quiet = True
    execution._enable_entry_command_transactions()
    policy._release_search_positions = dict(observed.positions)
    policy._issued_positions = dict(observed.positions)
    execution._planning_velocity_limits = dict.fromkeys(execution.robot.independent, 1.)
    execution._capture_applied_command_reference(observed, observed.positions)
    return execution, policy, observed


def q_with(execution, observed, **changes):
    return execution.robot.configuration({**observed.positions, **changes})


def assert_raw_fk(execution, observed):
    data = execution.robot.model.createData()
    pin.framesForwardKinematics(execution.robot.model, data, execution.robot.configuration(observed.positions))
    for expected, actual in zip(data.oMi, execution.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(actual.homogeneous, expected.homogeneous)


def observe_at(preparing, timestamp, *, positions=None, issued=None, root=None):
    execution, policy, observed = preparing
    fresh = replace(observed, timestamp=timestamp,
                    positions=observed.positions if positions is None else positions,
                    world_from_model=observed.world_from_model if root is None else root)
    policy._release_search_positions = dict(fresh.positions)
    policy._issued_positions = dict(fresh.positions if issued is None else issued)
    execution._capture_applied_command_reference(fresh, policy._issued_positions)
    execution.robot.update(execution.robot.configuration(fresh.positions))
    return policy._observe_grasp_drive(fresh, fresh.obstacles), fresh


def stable_window(preparing, *, issued=None):
    execution, policy, observed = preparing
    span = max(.2, 2*execution.config.dt)
    result = []
    for offset in (0., span/2, span):
        ready, fresh = observe_at(preparing, observed.timestamp+offset, issued=issued)
        result.append(ready)
    assert result == [False, False, True]
    assert policy._grasp_drive_window.samples == 3
    return fresh


def test_physical_optin_has_independent_release_flag_and_detached_applied_capture(preparing):
    execution, policy, observed = preparing
    assert policy._release_drive_preparation_enabled and execution._requires_grasp_drive_reference()
    before = execution.command_q.copy()
    captured = dict(observed.positions)
    execution._capture_applied_command_reference(observed, captured)
    captured["right_x"] += .01
    stamp, root, saved = execution._applied_grasp_drive_reference
    assert stamp == observed.timestamp and saved == observed.positions and not root.flags.writeable
    np.testing.assert_array_equal(execution.command_q, before)
    policy.phase = "pull"
    assert not execution._requires_grasp_drive_reference()
    execution._capture_applied_command_reference(observed, observed.positions)
    assert execution._applied_grasp_drive_reference[2] == observed.positions
    policy.phase = "release"
    with pytest.raises(RuntimeError, match="physical pulling or settling"):
        execution._capture_applied_command_reference(observed, observed.positions)


@pytest.mark.parametrize("invalid", ["missing", "extra", "nan", "bool"])
def test_applied_reference_rejects_incomplete_or_nonfinite_model_coordinates(preparing, invalid):
    execution, _, observed = preparing
    before = execution._applied_grasp_drive_reference
    positions = dict(observed.positions)
    if invalid == "missing":
        positions.pop("grip")
    elif invalid == "extra":
        positions["unknown"] = 0.
    else:
        positions["grip"] = float("nan") if invalid == "nan" else True
    with pytest.raises(ValueError):
        execution._capture_applied_command_reference(observed, positions)
    assert execution._applied_grasp_drive_reference is before


def test_ready_uses_applied_reference_not_unapplied_memory_candidate(preparing):
    execution, policy, observed = preparing
    execution.command_q = q_with(execution, observed, right_x=observed.positions["right_x"]+.001)
    fresh = stable_window(preparing)
    assert policy.grasp_drive_bias_position_m == 0. and policy.grasp_drive_bias_geometry_m == 0.
    ready, fresh = observe_at(preparing, fresh.timestamp+execution.config.dt,
                             issued={**observed.positions, "right_x": observed.positions["right_x"]+.001})
    assert not ready and policy._grasp_drive_window.samples == 1
    assert policy.grasp_drive_bias_position_m == pytest.approx(.001)
    assert policy.grasp_drive_bias_geometry_m == pytest.approx(.001)
    assert not policy.grasp_drive_ready and not policy.release_targets
    assert_raw_fk(execution, fresh)


def test_constant_large_load_bias_can_be_ready_without_claiming_force_unloading(preparing):
    execution, policy, observed = preparing
    original_hold = policy.hold.homogeneous.copy()
    issued = {**observed.positions, "right_x": observed.positions["right_x"]+.0015}
    fresh = stable_window(preparing, issued=issued)
    assert policy.grasp_drive_ready and policy.grasp_drive_bias_position_m > .25*policy.config.alignment_tolerance_m
    assert policy.grasp_drive_bias_observed_s == fresh.timestamp
    assert policy.grasp_drive_ready_observed_s == fresh.timestamp
    assert policy.last_progress == observed.timestamp
    np.testing.assert_array_equal(policy.hold.homogeneous, original_hold)
    assert_raw_fk(execution, fresh)


@pytest.mark.parametrize("motion", ["raw", "issued"])
def test_tiny_current_bias_does_not_replace_world_observation_stability(preparing, motion):
    execution, policy, observed = preparing
    first_issued = {**observed.positions, "right_x": observed.positions["right_x"]-.0004}
    assert not observe_at(preparing, observed.timestamp, issued=first_issued)[0]
    positions = {**observed.positions, "right_x": observed.positions["right_x"]+(.0006 if motion == "raw" else .0002)}
    issued = dict(positions) if motion == "raw" else {
        **positions, "right_x": observed.positions["right_x"]+.0003,
    }
    ready, fresh = observe_at(preparing, observed.timestamp+execution.config.dt, positions=positions, issued=issued)
    assert not ready and policy._grasp_drive_window.samples == 1
    assert policy.grasp_drive_bias_position_m < .25*policy.config.alignment_tolerance_m
    assert policy._grasp_drive_window.started_s == fresh.timestamp
    assert policy.last_progress == observed.timestamp
    assert_raw_fk(execution, fresh)


def test_window_requires_three_distinct_c0_observations_and_original_minimum_span(preparing):
    execution, policy, observed = preparing
    for offset in (0., .01, .02):
        assert not observe_at(preparing, observed.timestamp+offset)[0]
    before = policy._grasp_drive_window
    with pytest.raises(ValueError, match="distinct fresh"):
        observe_at(preparing, observed.timestamp+.02)
    assert policy._grasp_drive_window is before
    ready, _ = observe_at(preparing, observed.timestamp+max(.2, 2*execution.config.dt))
    assert ready and policy._grasp_drive_window.samples == 4
    assert policy.last_progress == observed.timestamp


def test_host_discard_restores_only_private_window_and_derived_permission(preparing):
    execution, policy, observed = preparing
    span = max(.2, 2*execution.config.dt)
    assert not observe_at(preparing, observed.timestamp)[0]
    assert not observe_at(preparing, observed.timestamp+span/2)[0]
    before = policy._grasp_drive_window
    previous_ready_time = policy.grasp_drive_ready_observed_s
    ready, fresh = observe_at(preparing, observed.timestamp+span)
    assert ready
    policy.last_time = fresh.timestamp
    original_hold = policy.hold.homogeneous.copy()
    original_carrier = dict(policy.carrier_positions)
    policy.note_planning_capture_held(fresh.timestamp)
    assert policy._grasp_drive_window is before and policy._grasp_drive_window.samples == 2
    assert not policy.grasp_drive_ready and policy.grasp_drive_ready_observed_s == previous_ready_time
    assert policy.grasp_drive_bias_observed_s == fresh.timestamp
    assert policy.last_time == fresh.timestamp and policy.last_progress == observed.timestamp
    assert policy.carrier_positions == original_carrier
    np.testing.assert_array_equal(policy.hold.homogeneous, original_hold)
    assert observe_at(preparing, fresh.timestamp+execution.config.dt)[0]


def test_window_is_immutable_and_root_rechart_compares_the_same_fixed_world(preparing):
    execution, policy, observed = preparing
    assert not observe_at(preparing, observed.timestamp)[0]
    first = policy._grasp_drive_window
    with pytest.raises(FrozenInstanceError):
        first.samples = 100
    with pytest.raises(TypeError):
        first.raw.poses[0][0] = 100.
    root = observed.world_from_model.copy()
    root.translation[0] += .0004
    positions = {**observed.positions, "carrier_x": observed.positions["carrier_x"]-.0004}
    original_world = observed.world_from_model*policy.hold
    policy._rebase(root)
    span = max(.2, 2*execution.config.dt)
    assert not observe_at(preparing, observed.timestamp+span/2, positions=positions, root=root)[0]
    assert observe_at(preparing, observed.timestamp+span, positions=positions, root=root)[0]
    assert policy._grasp_drive_window.raw is first.raw and policy._grasp_drive_window.issued is first.issued
    np.testing.assert_allclose((root*policy.hold).homogeneous, original_world.homogeneous, atol=1e-14, rtol=0.)
    assert policy.last_progress == observed.timestamp


def test_quiet_loss_resets_only_window_and_missing_applied_reference_is_fatal(preparing):
    execution, policy, observed = preparing
    fresh = stable_window(preparing)
    policy.door_quiet = False
    assert not observe_at(preparing, fresh.timestamp+execution.config.dt)[0]
    assert policy._grasp_drive_window is None and policy.last_progress == observed.timestamp
    policy._issued_positions = None
    with pytest.raises(RuntimeError, match="requires its applied reference"):
        policy._observe_grasp_drive(replace(fresh, timestamp=fresh.timestamp+2*execution.config.dt), fresh.obstacles)
    assert policy._grasp_drive_window is None and not policy.grasp_drive_ready


def test_world_displacement_quarter_boundary_keeps_exact_equality_and_refuses_larger(preparing):
    execution, policy, observed = preparing
    step = 1/1024
    policy.config = replace(policy.config, alignment_tolerance_m=4*step)
    base = {**observed.positions, "carrier_yaw": 0.}
    first = policy._grasp_drive_world(execution.robot.configuration(base), observed.world_from_model)
    equal = policy._grasp_drive_world(execution.robot.configuration({**base, "right_x": base["right_x"]+step}),
                                      observed.world_from_model)
    assert policy._grasp_drive_world_stable(first, equal)
    larger = policy._grasp_drive_world(execution.robot.configuration({
        **base, "right_x": base["right_x"]+step+np.spacing(base["carrier_x"]),
    }), observed.world_from_model)
    assert not policy._grasp_drive_world_stable(first, larger)


def test_nonready_drive_keeps_original_anchors_jaw_and_mechanical_deadline(preparing, monkeypatch):
    execution, policy, observed = preparing
    original_hold = policy.hold.homogeneous.copy()
    original_carrier = dict(policy.carrier_positions)
    previous = {**observed.positions, "right_x": observed.positions["right_x"]+.001}
    monkeypatch.setattr(policy, "update", SerialDoorHandoff.update.__get__(policy))
    monkeypatch.setattr(policy, "_plan_entry", lambda *args: pytest.fail("unready drive must not plan"))
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    execution.robot.update(execution.robot.configuration(fresh.positions))
    policy.update(fresh, fresh.secondary_goals[0], execution.robot.pose(policy.pull.frame),
                  fresh.hinge_axis, fresh.hinge_pose, .01, issued_positions=previous)
    assert policy.phase == "settle" and policy._grasp_drive_preparing
    assert policy.last_progress == observed.timestamp and not policy.release_targets
    assert policy.release._started is None and policy.carrier_positions == original_carrier
    np.testing.assert_array_equal(policy.hold.homogeneous, original_hold)
    late = replace(fresh, timestamp=observed.timestamp+max(5., 100*execution.config.dt)+.01)
    with pytest.raises(RuntimeError, match="grasp drive preparation stalled"):
        policy.update(late, late.secondary_goals[0], execution.robot.pose(policy.pull.frame),
                      late.hinge_axis, late.hinge_pose, .01, issued_positions=previous)
    assert policy.last_progress == observed.timestamp and not policy.release_targets


def test_preparation_preserves_applied_pull_bias_and_other_qp_axes(preparing):
    execution, policy, observed = preparing
    previous = {**observed.positions, "right_x": observed.positions["right_x"]+.001}
    policy._issued_positions = previous
    reference = execution.robot.configuration(observed.positions)
    qp = q_with(execution, observed, right_x=previous["right_x"], left_x=observed.positions["left_x"]+.0001)
    result = execution._prepare_grasp_drive_command(observed, reference, qp, observed.obstacles)
    positions = execution.robot.positions(result)
    assert positions["right_x"] == previous["right_x"]
    assert positions["left_x"] == pytest.approx(observed.positions["left_x"]+.0001)
    assert positions["grip"] == observed.positions["grip"]
    assert all(positions[name] == value for name, value in policy.carrier_positions.items())
    assert execution.diagnostics["grasp_drive_applied_model_positions"] == previous
    assert execution.diagnostics["grasp_drive_candidate_model_positions"] == positions
    np.testing.assert_array_equal(execution.command_q, reference)
    assert_raw_fk(execution, observed)


def test_zero_qp_at_the_original_world_goal_keeps_required_load_bias(preparing):
    execution, policy, observed = preparing
    raw = execution.robot.configuration(observed.positions)
    issued = {**observed.positions, "right_x": observed.positions["right_x"]+.0015}
    policy._issued_positions = issued
    execution._capture_applied_command_reference(observed, issued)
    original_hold = policy.hold.homogeneous.copy()
    candidate = execution._prepare_grasp_drive_command(observed, raw, raw, observed.obstacles)
    position = execution.robot.positions(candidate)["right_x"]
    assert position == issued["right_x"]
    # In the explicitly ideal constant-load plant q=D-b*, retracting .4*b*
    # would move an already correct raw pose .6 mm away from its fixed goal.
    assert position-.0015 == pytest.approx(observed.positions["right_x"])
    old_leaky_drive = issued["right_x"]-min(1., 4*execution.config.dt)*.0015
    assert old_leaky_drive-.0015 != pytest.approx(observed.positions["right_x"], abs=1e-7)
    np.testing.assert_array_equal(policy.hold.homogeneous, original_hold)
    np.testing.assert_array_equal(execution.command_q, raw)
    assert policy.last_progress == observed.timestamp
    assert_raw_fk(execution, observed)


def test_bounded_constant_load_plant_converges_without_leaking_its_required_bias(preparing):
    execution, policy, observed = preparing
    goal, load = observed.positions["right_x"], .0015
    actual = goal-.0008
    applied = actual+load
    original_hold = policy.hold.homogeneous.copy()
    errors = []
    # A deterministic, explicitly synthetic position plant, not a simulator
    # response claim: q=D-b*, with a proportional QP request .4*(goal-q).
    for index in range(24):
        fresh = replace(observed, timestamp=observed.timestamp+index*execution.config.dt,
                        positions={**observed.positions, "right_x": actual})
        issued = {**fresh.positions, "right_x": applied}
        policy._release_search_positions = dict(fresh.positions)
        policy._issued_positions = issued
        execution._capture_applied_command_reference(fresh, issued)
        execution.robot.update(execution.robot.configuration(fresh.positions))
        nominal = q_with(execution, fresh, right_x=actual+.4*(goal-actual))
        candidate = execution._prepare_grasp_drive_command(fresh, nominal, nominal, fresh.obstacles)
        next_applied = execution.robot.positions(candidate)["right_x"]
        assert abs(next_applied-applied) <= .002
        actual, applied = next_applied-load, next_applied
        errors.append(abs(actual-goal))
        assert_raw_fk(execution, fresh)
    assert all(later < earlier for earlier, later in pairwise(errors))
    assert errors[-1] < 1e-8
    assert applied-goal == pytest.approx(load, abs=1e-8)
    assert policy.last_progress == observed.timestamp
    np.testing.assert_array_equal(policy.hold.homogeneous, original_hold)


def test_unapplied_or_rejected_candidate_cannot_accumulate_an_integral_reference(preparing, monkeypatch):
    execution, policy, observed = preparing
    bias, u = .0015, .0002
    issued = {**observed.positions, "right_x": observed.positions["right_x"]+bias}
    policy._issued_positions = issued
    execution._capture_applied_command_reference(observed, issued)
    nominal = q_with(execution, observed, right_x=observed.positions["right_x"]+u)
    first = execution._prepare_grasp_drive_command(observed, nominal, nominal, observed.obstacles)
    # Model the outer assembly's unsent memory value, explicitly not an ACK.
    execution.command_q = first.copy()
    repeated = execution._prepare_grasp_drive_command(observed, nominal, first, observed.obstacles)
    assert execution.robot.positions(repeated)["right_x"] == execution.robot.positions(first)["right_x"]
    error = RuntimeError("synthetic rejected integral proposal")
    with monkeypatch.context() as scoped:
        def reject(*args):
            raise error
        scoped.setattr(policy, "_grasp_drive_failure", reject)
        with pytest.raises(RuntimeError) as captured:
            execution._prepare_grasp_drive_command(observed, nominal, repeated, observed.obstacles)
        assert captured.value is error
    after_rejection = execution._prepare_grasp_drive_command(observed, nominal, repeated, observed.obstacles)
    assert execution.robot.positions(after_rejection)["right_x"] == issued["right_x"]+u
    np.testing.assert_array_equal(execution.command_q, first)
    assert policy._issued_positions == issued and policy.last_progress == observed.timestamp
    assert_raw_fk(execution, observed)


def test_nonzero_qp_restore_is_not_attenuated_when_applied_bias_is_zero(preparing):
    execution, policy, observed = preparing
    u = .0004
    raw = execution.robot.configuration(observed.positions)
    nominal = q_with(execution, observed, right_x=observed.positions["right_x"]+u)
    candidate = execution._prepare_grasp_drive_command(observed, nominal, nominal, observed.obstacles)
    increment = pin.difference(execution.robot.model, raw, candidate)
    joint = execution.robot.model.joints[execution.robot.model.getJointId("right_x")]
    assert increment[joint.idx_v] == pytest.approx(u)
    assert increment[joint.idx_v] != pytest.approx(min(1., 4*execution.config.dt)*u)
    assert policy._grasp_drive_failure(observed, raw, nominal, candidate, raw, observed.obstacles) is None
    assert_raw_fk(execution, observed)


def test_full_qp_restore_integrates_from_applied_bias_without_leaking_it(preparing):
    execution, policy, observed = preparing
    bias, u = .001, -.0003
    policy._issued_positions = {**observed.positions, "right_x": observed.positions["right_x"]+bias}
    previous = execution.robot.configuration(policy._issued_positions)
    nominal = q_with(execution, observed, right_x=observed.positions["right_x"]+u)
    qp = q_with(execution, observed, right_x=policy._issued_positions["right_x"]+u)
    candidate = execution._prepare_grasp_drive_command(observed, nominal, qp, observed.obstacles)
    joint = execution.robot.model.joints[execution.robot.model.getJointId("right_x")]
    increment = float(pin.difference(execution.robot.model, previous, candidate)[joint.idx_v])
    gain = min(1., 4*execution.config.dt)
    assert increment == pytest.approx(u)
    assert increment != pytest.approx(u-gain*bias)
    assert increment != pytest.approx(gain*(u-bias))
    assert policy.last_progress == observed.timestamp
    assert_raw_fk(execution, observed)


def test_velocity_limit_bounds_the_complete_qp_increment_from_applied_reference(preparing):
    execution, policy, observed = preparing
    bias, u = .001, -.0003
    policy._issued_positions = {**observed.positions, "right_x": observed.positions["right_x"]+bias}
    previous = execution.robot.configuration(policy._issued_positions)
    nominal = q_with(execution, observed, right_x=observed.positions["right_x"]+u)
    execution._planning_velocity_limits["right_x"] = .002
    result = execution._prepare_grasp_drive_command(observed, nominal, previous, observed.obstacles)
    joint = execution.robot.model.joints[execution.robot.model.getJointId("right_x")]
    increment = float(pin.difference(execution.robot.model, previous, result)[joint.idx_v])
    assert increment == pytest.approx(-.002*execution.config.dt)
    assert abs(increment) < abs(u)
    assert_raw_fk(execution, observed)


def test_tracking_bound_applies_to_total_increment_and_preserves_true_previous(preparing):
    execution, policy, observed = preparing
    execution.config = replace(execution.config, max_tracking_error_si=.0007)
    policy.config = execution.config
    policy._issued_positions = {**observed.positions, "right_x": observed.positions["right_x"]+.0006}
    previous = execution.robot.configuration(policy._issued_positions)
    nominal = q_with(execution, observed, right_x=observed.positions["right_x"]+.0005)
    result = execution._prepare_grasp_drive_command(observed, nominal, previous, observed.obstacles)
    positions = execution.robot.positions(result)
    assert positions["right_x"] > policy._issued_positions["right_x"]
    assert positions["right_x"]-observed.positions["right_x"] <= execution.config.max_tracking_error_si
    assert positions["right_x"]-observed.positions["right_x"] == pytest.approx(.0007)
    assert policy._issued_positions["right_x"] == observed.positions["right_x"]+.0006
    assert policy.last_progress == observed.timestamp
    assert_raw_fk(execution, observed)


def test_position_projection_keeps_previous_reference_and_original_deadline(preparing, monkeypatch):
    execution, policy, observed = preparing
    # Both raw and the QP nominal are legal; their additive correction can
    # otherwise exceed a scalar bound when the applied preload is near it.
    name = "right_x"
    joint = execution.robot.model.joints[execution.robot.model.getJointId(name)]
    execution.robot.model.upperPositionLimit[joint.idx_q] = observed.positions[name]+.001
    policy._issued_positions = {**observed.positions, name: observed.positions[name]+.0009999}
    previous = execution.robot.configuration(policy._issued_positions)
    nominal = q_with(execution, observed, right_x=observed.positions[name]+.0008)
    before = execution.command_q.copy()
    attempts = []
    real_guard = policy._grasp_drive_failure

    def recorded(*args):
        result = real_guard(*args)
        attempts.append((args[3].copy(), result))
        return result

    monkeypatch.setattr(policy, "_grasp_drive_failure", recorded)
    candidate = execution._prepare_grasp_drive_command(observed, nominal, previous, observed.obstacles)
    assert len(attempts) == 1 and attempts[0][1] is None
    assert previous[joint.idx_q] < candidate[joint.idx_q] < execution.robot.model.upperPositionLimit[joint.idx_q]
    np.testing.assert_array_equal(attempts[0][0], candidate)
    assert policy._issued_positions == execution.robot.positions(previous)
    np.testing.assert_array_equal(execution.command_q, before)
    assert policy.last_progress == observed.timestamp
    assert_raw_fk(execution, observed)


def test_preparation_predicts_fresh_uncommanded_jaw_without_rewriting_body_holds(preparing):
    execution, policy, observed = preparing
    fresh = replace(observed, positions={**observed.positions, "grip": .00001})
    previous = {**fresh.positions, "right_x": fresh.positions["right_x"]+.001}
    execution._capture_applied_command_reference(fresh, previous)
    policy._issued_positions = previous
    reference = execution.robot.configuration(fresh.positions)
    old_qp = q_with(execution, observed, right_x=previous["right_x"])
    result = execution._prepare_grasp_drive_command(fresh, reference, old_qp, fresh.obstacles)
    positions = execution.robot.positions(result)
    assert positions["grip"] == fresh.positions["grip"] != execution.robot.positions(old_qp)["grip"]
    assert all(positions[name] == value for name, value in policy.carrier_positions.items())
    assert positions["left_x"] == execution.robot.positions(old_qp)["left_x"]
    assert positions["right_x"] == previous["right_x"]
    assert_raw_fk(execution, fresh)


def test_helper_failure_snapshot_preserves_original_error_and_unknown_world_authority(preparing, monkeypatch):
    execution, policy, observed = preparing
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    execution._capture_applied_command_reference(fresh, fresh.positions)
    policy.reference_world = None
    error = RuntimeError("synthetic preparation admission failure")
    before = execution.command_q.copy()

    def update(state, _goal, current, *args, **kwargs):
        policy._grasp_drive_preparing = True
        policy._issued_positions = dict(kwargs["issued_positions"])
        return current, (), state.obstacles

    guard_candidates = []

    def reject(_state, raw, nominal, candidate, previous, _obstacles):
        guard_candidates.append(tuple(q.copy() for q in (raw, nominal, candidate, previous)))
        raise error

    monkeypatch.setattr(policy, "update", update)
    monkeypatch.setattr(policy, "_grasp_drive_failure", reject)
    with pytest.raises(RuntimeError) as captured:
        execution.step(fresh)
    snapshot = execution._failed_preflight_diagnostics
    assert captured.value is error and execution.closed
    assert snapshot["grasp_drive_preparation_failed"] is True
    assert snapshot["preflight_failed"] is False and snapshot["serial_policy_failed"] is False
    assert snapshot["grasp_drive_original_hold_world_se3"] is None
    assert snapshot["raw_model_positions"] == fresh.positions
    assert snapshot["issued_model_positions"] == fresh.positions
    assert len(guard_candidates) == 1
    actual, nominal, candidate, previous = guard_candidates[0]
    assert snapshot["grasp_drive_nominal_model_positions"] == execution.robot.positions(nominal)
    assert snapshot["grasp_drive_applied_model_positions"] == execution.robot.positions(previous)
    assert snapshot["grasp_drive_candidate_model_positions"] == execution.robot.positions(candidate)
    np.testing.assert_array_equal(actual, execution.robot.configuration(fresh.positions))
    np.testing.assert_array_equal(execution.command_q, before)
    assert policy.last_progress == observed.timestamp


@pytest.mark.parametrize("zero_safe", [False, True])
def test_rejected_correction_is_bounded_and_does_not_commit_or_renew(preparing, monkeypatch, zero_safe):
    execution, policy, observed = preparing
    previous = q_with(execution, observed, right_x=observed.positions["right_x"]+.001)
    policy._issued_positions = execution.robot.positions(previous)
    raw = execution.robot.configuration(observed.positions)
    nominal = q_with(execution, observed, right_x=observed.positions["right_x"]+.0002)
    before = execution.command_q.copy()
    attempts = []

    def reject(_state, actual, _reference, candidate, issued, _obstacles):
        attempts.append(candidate.copy())
        np.testing.assert_array_equal(actual, raw)
        np.testing.assert_array_equal(issued, previous)
        return None if zero_safe and np.array_equal(candidate, previous) else "synthetic_other_branch_failure"

    monkeypatch.setattr(policy, "_grasp_drive_failure", reject)
    expected = "admission budget exhausted" if zero_safe else "previous command rejected"
    with pytest.raises(RuntimeError, match=expected):
        execution._prepare_grasp_drive_command(observed, nominal, previous, observed.obstacles)
    assert len(attempts) == (10 if zero_safe else 2)
    np.testing.assert_array_equal(attempts[1], previous)
    np.testing.assert_array_equal(execution.command_q, before)
    assert_raw_fk(execution, observed)
    assert policy.last_progress == observed.timestamp and not policy.release_targets


def test_configured_held_pull_axis_cannot_become_a_writable_correction(preparing):
    execution, _policy, observed = preparing
    execution.config = replace(execution.config, held_joints=("right_x",))
    raw = execution.robot.configuration(observed.positions)
    with pytest.raises(RuntimeError, match="no writable pull-chain joints"):
        execution._prepare_grasp_drive_command(observed, raw, raw, observed.obstacles)
    np.testing.assert_array_equal(execution.command_q, raw)


@pytest.mark.parametrize("joint", ["right_x", "left_x"])
def test_original_both_world_holds_reject_an_invalid_nominal_before_drive(preparing, joint):
    execution, policy, observed = preparing
    raw = execution.robot.configuration(observed.positions)
    nominal = q_with(execution, observed, **{joint: observed.positions[joint]+.0021})
    failure = policy._grasp_drive_failure(observed, raw, nominal, raw, raw, observed.obstacles)
    assert failure is not None and failure.startswith("grasp_drive_nominal:")
    assert_raw_fk(execution, observed)


def test_nonfinite_whole_robot_motion_metric_cannot_admit_a_drive(preparing, monkeypatch):
    execution, policy, observed = preparing
    raw = execution.robot.configuration(observed.positions)
    monkeypatch.setattr(policy.planner, "geometry_deviation", lambda *args: float("nan"))
    assert policy._grasp_drive_failure(observed, raw, raw, raw, raw, observed.obstacles) == "grasp_drive_geometry_step"
    assert_raw_fk(execution, observed)


def test_complete_terminal_geometry_can_refuse_an_otherwise_quarter_wrist_increment(preparing):
    execution, policy, observed = preparing
    robot = execution.robot
    frame = robot.model.getFrameId(policy.pull.frame)
    # A real FK lever arm reproduces a terminal body that extends well beyond
    # the wrist point; the wrist alone cannot certify its setpoint bias.
    geometry = SimpleNamespace(geometry=coal.Sphere(.003),
                               parentJoint=robot.model.frames[frame].parentJoint,
                               placement=pin.SE3(np.eye(3), np.array([0., 1., 0.])))
    policy.release.geometry = (geometry,)
    raw = robot.configuration(observed.positions)
    issued = q_with(execution, observed, carrier_yaw=observed.positions["carrier_yaw"]+.002)
    position, rotation, displacement = policy._grasp_drive_bias(raw, issued)
    assert position < .25*policy.config.alignment_tolerance_m
    assert rotation < .25*policy.config.alignment_tolerance_rad
    assert displacement > .25*policy.config.alignment_tolerance_m
    assert not policy._grasp_drive_quarter((position, rotation, displacement))
    assert_raw_fk(execution, observed)


@pytest.mark.parametrize("reject", [False, True])
def test_fresh_c1_rechecks_detached_preparation_without_observing_or_advancing(preparing, monkeypatch, reject):
    execution, policy, observed = preparing
    observed = stable_window(preparing)
    robot = execution.robot
    raw = robot.configuration(observed.positions)
    candidate = q_with(execution, observed, right_x=observed.positions["right_x"]+(.0021 if reject else .0002))
    if not reject:
        candidate = execution._prepare_grasp_drive_command(observed, candidate, candidate, observed.obstacles)
    policy.region_point = observed.world_from_model.act(observed.obstacles[0].pose.translation)
    policy.certified_angle = policy.stationary_angle = observed.measured_angle
    command = WholeBodyCommand(robot.positions(candidate), False, observed.measured_angle, .1, 0., None, phase="settle")
    # C0 has prepared this candidate in memory; no physical SDK receipt is
    # invented. Successful C1 may refresh uncommanded coordinates only.
    execution.command_q = candidate.copy()
    execution._remember_prepared_command(observed, command, candidate, raw, raw,
                                        observed.obstacles, policy._body_holds(observed.positions))
    frozen = execution._prepared_command.policy
    assert frozen._release_drive_preparation_enabled and frozen.hold is not policy.hold
    assert frozen._grasp_drive_window is policy._grasp_drive_window
    frozen_window = frozen._grasp_drive_window
    policy._grasp_drive_window = None
    policy._release_drive_preparation_enabled = False
    policy.hold.translation[0] += .01
    history = retained.history(policy)
    clock = policy.last_progress
    prior_command = execution.command_q.copy()
    monkeypatch.setattr(policy, "_observe_grasp_drive", lambda *args: pytest.fail("C1 must not observe readiness"))
    monkeypatch.setattr(policy, "update", lambda *args, **kwargs: pytest.fail("C1 must not advance policy"))
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("C1 must not solve"))
    monkeypatch.setattr(execution.solver, "reset", lambda **kwargs: pytest.fail("C1 must not reset"))
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions={**observed.positions, "grip": .00001})
    if reject:
        with pytest.raises(RuntimeError, match="retained grasp drive preparation rejected"):
            retained.revalidate(execution, fresh)
    else:
        result = retained.revalidate(execution, fresh)
        assert result.phase == "settle" and result.positions["right_x"] == command.positions["right_x"]
        assert result.positions["grip"] == fresh.positions["grip"]
    assert retained.history(policy) == history and policy.last_progress == clock
    assert policy._grasp_drive_window is None and frozen._grasp_drive_window is frozen_window
    assert frozen_window.samples == 3
    if reject:
        np.testing.assert_array_equal(execution.command_q, prior_command)
    else:
        updated, prior = robot.positions(execution.command_q), robot.positions(prior_command)
        assert all(updated[name] == prior[name] for name in policy.motion.free_joints)
        assert updated["grip"] == fresh.positions["grip"]
    assert_raw_fk(execution, fresh)


def test_first_release_limits_increment_without_requiring_zero_existing_bias(preparing):
    execution, policy, observed = preparing
    raw = execution.robot.configuration(observed.positions)
    previous_positions = {**observed.positions, "right_x": observed.positions["right_x"]+.0015}
    observed = stable_window(preparing, issued=previous_positions)
    previous = execution.robot.configuration(previous_positions)
    policy.phase = "release"
    policy._grasp_drive_release_transition = True
    small = q_with(execution, observed, right_x=previous_positions["right_x"]+.0001)
    assert policy._grasp_drive_failure(observed, raw, raw, small, previous, observed.obstacles) is None
    candidate = q_with(execution, observed, right_x=previous_positions["right_x"]+.0006)
    assert policy._grasp_drive_failure(observed, raw, raw, candidate, previous,
                                       observed.obstacles) == "grasp_drive_transition_bias"
    corrected = execution._prepare_grasp_drive_command(observed, raw, previous, observed.obstacles)
    assert policy._grasp_drive_quarter(policy._grasp_drive_bias(previous, corrected))
    assert execution.robot.positions(corrected)["right_x"] == previous_positions["right_x"]
    assert policy.grasp_drive_ready and policy.last_progress < observed.timestamp
    assert_raw_fk(execution, observed)


def test_full_panel_room_requires_new_complete_preflight_inside_old_contact_room(preparing, monkeypatch):
    execution, policy, observed = preparing
    room = policy._door_angular_room(observed.obstacles[0], observed.hinge_pose, observed.hinge_axis)
    # A larger panel leaves its contact point unchanged but shrinks the angular
    # room at the furthest panel corner. Only that certificate may be renewed.
    panel = replace(observed.obstacles[0], shape=coal.Box(4., .5, .1))
    changed = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                      obstacles=(panel, observed.obstacles[1]))
    full_room = policy._door_angular_room(panel, changed.hinge_pose, changed.hinge_axis)
    assert full_room < room
    policy.certified_angle = changed.measured_angle-1.1*full_room
    policy.stationary_angle = changed.measured_angle
    policy.door_stationary = True
    policy.stationary_since = changed.timestamp-1.
    monkeypatch.setattr(policy, "update", SerialDoorHandoff.update.__get__(policy))
    monkeypatch.setattr(policy, "_stationary", lambda *args, **kwargs: None)
    monkeypatch.setattr(policy, "_observe_grasp_drive", lambda *args: True)
    calls = []

    def complete_plan(*args):
        calls.append(args)
        policy.certified_angle = changed.measured_angle
        return True

    monkeypatch.setattr(policy, "_plan_entry", complete_plan)
    policy.update(changed, changed.secondary_goals[0], execution.robot.pose(policy.pull.frame),
                  changed.hinge_axis, changed.hinge_pose, .01, issued_positions=changed.positions)
    assert len(calls) == 1 and policy.phase == "settle" and not policy.release_targets
    assert policy.last_progress == observed.timestamp
    assert set(policy.frame_targets) == {policy.pull.frame, policy.push.frame}
