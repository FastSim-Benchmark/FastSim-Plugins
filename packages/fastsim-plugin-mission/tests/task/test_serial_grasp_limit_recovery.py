"""Held-grasp limit recovery uses real guards and synthetic ACK authority."""

from dataclasses import replace

import pytest
from fastsim_wholebody_qp import Obstacle
from tests.task import test_serial_grasp_drive_preparation as fixtures

from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
preparing = fixtures.preparing


def outside_capture(case, direction, excursion=8e-5):
    execution, policy, observed = case
    name = "right_x"
    joint = execution.robot.model.joints[execution.robot.model.getJointId(name)]
    bound = observed.positions[name]-direction*excursion
    limits = (execution.robot.model.lowerPositionLimit if direction < 0
              else execution.robot.model.upperPositionLimit)
    limits[joint.idx_q] = bound
    applied = {**observed.positions, name: bound-direction*2e-5}
    policy._issued_positions = dict(applied)
    execution.command_q = execution.robot.configuration(applied)
    execution._capture_applied_command_reference(observed, applied)
    return execution, policy, observed, name, bound, applied


@pytest.mark.parametrize("direction", [-1., 1.], ids=["lower", "upper"])
def test_small_active_excursion_requests_qp_without_granting_readiness(preparing, direction):
    execution, policy, observed, name, bound, applied = outside_capture(preparing, direction)
    prior = policy.last_progress, policy.stage_started, policy.hold.homogeneous.copy()
    command = execution.command_q.copy()
    assert policy._observe_grasp_drive(observed, observed.obstacles) is False
    assert not policy.grasp_drive_ready and policy._grasp_drive_window is None
    assert policy.phase == "settle" and policy.last_progress == prior[0] and policy.stage_started == prior[1]
    assert policy.grasp_drive_ready_observed_s is None
    assert policy._issued_positions == applied
    np.testing.assert_array_equal(execution.command_q, command)
    np.testing.assert_array_equal(policy.hold.homogeneous, prior[2])
    assert name in {row[0] for row in policy._grasp_drive_limit_recovery}
    assert direction*(observed.positions[name]-bound) > 0.
    fixtures.assert_raw_fk(execution, observed)


@pytest.mark.parametrize("direction", [-1., 1.], ids=["lower", "upper"])
def test_legal_qp_endpoint_still_runs_all_original_preparation_guards(preparing, monkeypatch, direction):
    execution, policy, observed, name, bound, applied = outside_capture(preparing, direction)
    assert policy._observe_grasp_drive(observed, observed.obstacles) is False
    nominal = fixtures.q_with(execution, observed, **{name: bound-direction*2e-5})
    before = execution.command_q.copy(), policy.last_progress, policy.hold.homogeneous.copy()
    original = policy._grasp_drive_failure
    checks = []

    def checked(*args):
        result = original(*args)
        checks.append(result)
        return result

    monkeypatch.setattr(policy, "_grasp_drive_failure", checked)
    candidate = execution._prepare_grasp_drive_command(observed, nominal, nominal, observed.obstacles)
    assert checks == [None]
    fixtures.assert_raw_fk(execution, observed)
    assert policy.planner.joint_limit_status(candidate) is None
    assert execution.robot.positions(candidate)[name] != observed.positions[name]
    assert policy.planner.geometry_deviation(execution.robot.configuration(applied), candidate) <= .002
    np.testing.assert_array_equal(execution.command_q, before[0])
    np.testing.assert_array_equal(policy.hold.homogeneous, before[2])
    assert policy.last_progress == before[1] and not policy.release_targets and not policy.grasp_drive_ready


@pytest.mark.parametrize("invalid", [
    "configured_hold", "captured_hold", "carrier", "passive", "too_far", "missing_ack", "illegal_ack",
    "nan", "disabled", "release",
])
def test_recovery_refuses_nonactive_or_unproven_inputs(preparing, invalid):
    excursion = .0021 if invalid == "too_far" else 8e-5
    execution, policy, observed, name, bound, applied = outside_capture(preparing, 1., excursion)
    if invalid == "configured_hold":
        policy.config = replace(policy.config, held_joints=(name,))
    elif invalid == "captured_hold":
        policy.held_positions[name] = applied[name]
    elif invalid == "carrier":
        policy.carrier_positions[name] = applied[name]
    elif invalid == "passive":
        joint = execution.robot.model.joints[execution.robot.model.getJointId(name)]
        execution.robot.model.effortLimit[joint.idx_v] = 0.
    elif invalid == "missing_ack":
        policy._issued_positions = None
    elif invalid == "illegal_ack":
        policy._issued_positions[name] = bound+.00001
    elif invalid == "nan":
        observed = replace(observed, positions={**observed.positions, name: float("nan")})
        policy._release_search_positions = dict(observed.positions)
    elif invalid == "disabled":
        policy._release_drive_preparation_enabled = False
    elif invalid == "release":
        policy.phase = "release"
    previous = execution.command_q.copy()
    with pytest.raises((RuntimeError, ValueError)):
        policy._observe_grasp_drive(observed, observed.obstacles)
    assert not policy._grasp_drive_limit_recovery and not policy.grasp_drive_ready
    assert policy.last_progress == observed.timestamp and not policy.release_targets
    np.testing.assert_array_equal(execution.command_q, previous)


def test_confirmed_discard_cannot_restore_a_window_invalidated_by_limit_recovery(preparing):
    execution, policy, _observed = preparing
    fresh = fixtures.stable_window(preparing)
    assert policy.grasp_drive_ready
    deadlines = policy.last_progress, policy.stage_started
    execution, policy, _, name, bound, applied = outside_capture(preparing, 1.)
    fresh = replace(fresh, timestamp=fresh.timestamp+execution.config.dt)
    policy._release_search_positions = dict(fresh.positions)
    execution._capture_applied_command_reference(fresh, applied)
    assert policy._observe_grasp_drive(fresh, fresh.obstacles) is False
    assert policy._grasp_drive_window is None and not policy.grasp_drive_ready
    assert policy._grasp_drive_window_checkpoint is None
    policy.last_time = fresh.timestamp  # The host confirms this same control capture was discarded.
    policy.note_planning_capture_held(fresh.timestamp)
    assert policy._grasp_drive_window is None and not policy.grasp_drive_ready
    assert policy.grasp_drive_ready_observed_s is None
    assert policy._grasp_drive_limit_recovery_observed_s == fresh.timestamp
    assert (policy.last_progress, policy.stage_started) == deadlines
    with pytest.raises(ValueError, match="distinct fresh"):
        policy._observe_grasp_drive(fresh, fresh.obstacles)
    # Only new measured in-limit observations may restart the window.
    legal_positions = {**fresh.positions, name: bound-.0001}
    ready = []
    samples = []
    for offset in (execution.config.dt, .1+execution.config.dt, .2+execution.config.dt):
        result, _ = fixtures.observe_at(preparing, fresh.timestamp+offset,
                                       positions=legal_positions, issued=applied)
        ready.append(result)
        samples.append(policy._grasp_drive_window.samples)
    assert ready == [False, False, True]
    assert samples == [1, 2, 3]
    assert not policy._grasp_drive_limit_recovery and policy._grasp_drive_window.samples == 3
    assert (policy.last_progress, policy.stage_started) == deadlines


@pytest.mark.parametrize("failure", ["world_hold", "collision"])
def test_recovery_classification_never_skips_later_world_or_scene_rejection(preparing, failure):
    execution, policy, observed, name, bound, _ = outside_capture(preparing, 1.)
    assert not policy._observe_grasp_drive(observed, observed.obstacles)
    nominal = fixtures.q_with(execution, observed, **{name: bound-.00002})
    if failure == "world_hold":
        policy.hold.translation[0] += .003
    else:
        blocker = Obstacle("recovery_blocker", fixtures.coal.Sphere(.004),
                           execution.robot.pose(policy.push.frame).copy())
        observed = replace(observed, obstacles=(*observed.obstacles, blocker))
    previous = execution.command_q.copy()
    with pytest.raises(RuntimeError, match="grasp drive previous command rejected"):
        execution._prepare_grasp_drive_command(observed, nominal, nominal, observed.obstacles)
    np.testing.assert_array_equal(execution.command_q, previous)
    assert policy.last_progress == observed.timestamp and not policy.grasp_drive_ready
    fixtures.assert_raw_fk(execution, observed)


def test_recovered_pending_command_revalidates_without_claiming_a_new_measurement(preparing, monkeypatch):
    execution, policy, observed, name, bound, applied = outside_capture(preparing, 1.)
    assert not policy._observe_grasp_drive(observed, observed.obstacles)
    nominal = fixtures.q_with(execution, observed, **{name: bound-.00002})
    previous = execution.robot.configuration(applied)
    candidate = execution._prepare_grasp_drive_command(observed, nominal, nominal, observed.obstacles)
    policy.region_point = observed.world_from_model.act(observed.obstacles[0].pose.translation)
    policy.certified_angle = policy.stationary_angle = observed.measured_angle
    command = WholeBodyCommand(execution.robot.positions(candidate), False, observed.measured_angle,
                               .1, 0., None, phase="settle")
    execution.command_q = candidate.copy()  # Prepared memory, not a synthetic ACK.
    execution._remember_prepared_command(observed, command, candidate, nominal, previous,
                                        observed.obstacles, policy._body_holds(observed.positions))
    recovery = policy._grasp_drive_limit_recovery
    monkeypatch.setattr(policy, "_observe_grasp_drive", lambda *args: pytest.fail("C1 cannot observe"))
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("C1 cannot solve"))
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    retained = fixtures.retained.revalidate(execution, fresh)
    assert retained.positions[name] == command.positions[name] and retained.phase == "settle"
    assert policy._grasp_drive_limit_recovery == recovery and not policy.grasp_drive_ready
    assert policy._grasp_drive_window is None and policy.last_progress == observed.timestamp
    fixtures.assert_raw_fk(execution, fresh)


def test_original_settle_deadline_is_checked_before_limit_recovery(preparing):
    execution, policy, observed, _, _, applied = outside_capture(preparing, 1.)
    state = replace(observed, timestamp=observed.timestamp+max(5., 100*execution.config.dt)+execution.config.dt)
    policy.direction = 1 if policy.motion.door.target_angle_rad >= observed.measured_angle else -1
    policy.progress_angle = observed.measured_angle
    root = state.world_from_model
    current = execution.robot.pose(policy.pull.frame).copy()
    with pytest.raises(RuntimeError, match="grasp drive preparation stalled"):
        policy._update(state, state.secondary_goals[0], current, root.rotation.T@state.hinge_axis,
                       root.inverse()*state.hinge_pose, policy.motion.door.target_angle_rad-state.measured_angle,
                       measured_positions=state.positions, issued_positions=applied)
    assert policy.last_progress == observed.timestamp and not policy.release_targets
    assert policy.phase == "settle" and not policy.grasp_drive_ready
