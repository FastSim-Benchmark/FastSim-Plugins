"""Serial pull may compensate retained deflection without changing other stages."""

import math
from dataclasses import replace

import pytest
from tests.task import test_serial_prepared_command as fixtures

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller


@pytest.fixture
def serial_pull(controller):
    execution, policy, observed, calls, baseline, _ = controller
    execution.config = replace(execution.config, dt=.1)
    policy.phase = "pull"
    policy.carrier_positions.clear()
    robot = execution.robot
    robot.update(robot.configuration(observed.positions))
    policy.waiting_world = observed.world_from_model*robot.pose(policy.push.frame)
    qw, qx, qy, qz = observed.secondary_goals[0].quaternion
    normal = (observed.world_from_model.rotation.T@pin.Quaternion(qw, qx, qy, qz).matrix())[:, 2]
    _, surface = policy._contact(observed.obstacles[0], normal, observed.hinge_pose, observed.hinge_axis, 1.)
    policy.region_point = observed.world_from_model.act(surface)
    observed = replace(observed, timestamp=1.)
    assert execution.serial_handoff and execution.rigid_grasp_tracking and not execution.single_grasp_tracking
    assert execution.goal.lookahead == .015
    return execution, policy, observed, calls, baseline


@pytest.mark.parametrize("direction", [-1., 1.])
def test_serial_compensation_uses_filtered_retained_deflection_and_one_nominal_bound(serial_pull, direction):
    execution, _, _, _, _ = serial_pull
    execution.goal.direction = direction
    rotation = pin.rpy.rpyToMatrix(.7, -.4, .9)
    hinge = pin.SE3(rotation, np.array([1.3, -.6, .4]))
    axis = rotation[:, 2]
    reference = hinge.act(np.array([.3, 0., .2]))
    tip = hinge.act(np.array([.3*math.cos(.012), direction*.3*math.sin(.012), .2]))
    execution._update_grasp_progress_lead(hinge, axis, reference, tip, True)
    assert execution._single_compliance_lead == pytest.approx(.012*-math.expm1(-4*execution.config.dt))
    assert 0. < execution._single_compliance_lead < .012
    assert execution.diagnostics["serial_pull_grasp_deflection_rad"] == pytest.approx(direction*.012)
    for _ in range(50):
        far = hinge.act(np.array([.3*math.cos(.2), direction*.3*math.sin(.2), .2]))
        execution._update_grasp_progress_lead(hinge, axis, reference, far, True)
        assert 0. <= execution._single_compliance_lead <= execution.goal.lookahead
    previous = execution._single_compliance_lead
    execution._update_grasp_progress_lead(hinge, axis, reference, tip, False)
    assert execution._single_compliance_lead == pytest.approx(previous*math.exp(-4*execution.config.dt))
    reverse = hinge.act(np.array([.3*math.cos(.2), -direction*.3*math.sin(.2), .2]))
    execution._update_grasp_progress_lead(hinge, axis, reference, reverse, True)
    assert execution._single_compliance_lead < previous
    assert execution.goal.lookahead == .015
    assert not any(name.startswith("single_") for name in execution.diagnostics)


@pytest.mark.parametrize("direction", [-1., 1.])
@pytest.mark.parametrize("rate,expected", [(0., .023), (.04, .013), (.4, 0.), (-.04, .023)])
def test_serial_measured_forward_rate_brakes_without_boosting_reverse(serial_pull, direction, rate, expected):
    execution, _, _, _, _ = serial_pull
    execution.goal.direction = direction
    execution._single_compliance_lead = .008
    execution.diagnostics = {"measured_angle_rate_rad_s": direction*rate}
    hinge, axis = pin.SE3.Identity(), np.array([0., 0., 1.])
    point = np.array([0., .15, 0.])
    lead = execution._opening_lookahead(hinge, axis, point, point)
    assert lead == pytest.approx(expected)
    assert execution.diagnostics["serial_pull_rate_braking_rad"] == pytest.approx(
        min(.023, max(0., rate)/4.))
    assert execution.goal.lookahead == .015


@pytest.mark.parametrize("phase", ["settle", "release", "withdraw", "enter", "contact", "push", "finish"])
def test_serial_other_phases_cannot_use_pull_compensation_or_braking(serial_pull, phase):
    execution, policy, _, _, _ = serial_pull
    policy.phase = phase
    execution._single_compliance_lead = .015
    execution.diagnostics = {"measured_angle_rate_rad_s": execution.goal.direction*100.}
    assert not execution._pull_grasp_lead_active()
    point = np.array([0., .15, 0.])
    assert execution._opening_lookahead(pin.SE3.Identity(), np.array([0., 0., 1.]), point, point) == .015
    assert "serial_pull_rate_braking_rad" not in execution.diagnostics


def test_serial_pull_keeps_existing_geometry_and_joint_rate_caps(serial_pull):
    execution, _, _, _, _ = serial_pull
    execution._single_compliance_lead = .015
    execution.diagnostics = {"measured_angle_rate_rad_s": 0.}
    point, axis = np.array([0., .15, 0.]), np.array([0., 0., 1.])
    execution.config = replace(execution.config, alignment_tolerance_m=1e-6)
    curvature = math.acos(1.-execution.config.alignment_tolerance_m/.15)
    assert execution._opening_lookahead(pin.SE3.Identity(), axis, point, point) == pytest.approx(curvature)
    execution.config = replace(execution.config, alignment_tolerance_m=.002, dt=1e-6)
    rate_limited = execution._opening_lookahead(pin.SE3.Identity(), axis, point, point)
    assert 0. < rate_limited < .015
    assert execution.goal.lookahead == .015


def test_unknown_grasp_cannot_enable_compensation_when_only_retained_flag_is_true(serial_pull, monkeypatch):
    execution, _, observed, _, _ = serial_pull
    execution._single_compliance_lead = .005
    calls = []
    original = execution._update_grasp_progress_lead

    def update(*args):
        calls.append(args[-1])
        original(*args)

    monkeypatch.setattr(execution, "_update_grasp_progress_lead", update)
    monkeypatch.setattr(execution._contact_witness, "observe", lambda *_: {"established": False, "retained": True})
    execution.step(observed)
    assert calls == [False]
    assert execution._single_compliance_lead == pytest.approx(.005*math.exp(-4*execution.config.dt))


def test_pull_to_settle_hold_covers_the_already_computed_enhanced_arc_target(serial_pull, monkeypatch):
    execution, policy, observed, calls, baseline = serial_pull
    execution._single_compliance_lead = .014
    execution.robot.update(execution.robot.configuration(observed.positions))
    hold = execution.robot.pose(policy.pull.frame).copy()
    leads = []
    original = execution._opening_lookahead

    def lookahead(*args):
        assert policy.phase == "pull"
        value = original(*args)
        leads.append(value)
        return value

    def settle(state, _goal, _current, *_args, **_kwargs):
        policy.phase = "settle"
        policy.carrier_positions = {name: state.positions[name] for name in policy.carrier_joints}
        policy.frame_targets = {policy.pull.frame: hold}
        return hold, (), state.obstacles

    monkeypatch.setattr(execution, "_opening_lookahead", lookahead)
    monkeypatch.setattr(policy, "update", settle)
    command = execution.step(observed)
    assert leads and execution._single_compliance_lead > 0. and command.phase == "settle"
    assert len(calls) == baseline+1
    np.testing.assert_array_equal(calls[-1].frame_targets[policy.pull.frame].homogeneous, hold.homogeneous)
    assert not execution._pull_grasp_lead_active()


def test_stale_fresh_revalidation_does_not_recompute_compensation_or_move_any_history(serial_pull, monkeypatch):
    execution, policy, observed, _, _ = serial_pull
    execution._single_compliance_lead = .008
    execution.step(observed)
    mappings = execution._prepared_revalidation_positions()
    assert mappings is not None
    before = (execution._single_compliance_lead, execution._single_angle_bias,
              execution._last_timestamp, execution._last_angle, fixtures.history(policy))

    def forbidden(*_args, **_kwargs):
        pytest.fail("Retained command validation cannot update a pull reference or controller history")

    monkeypatch.setattr(execution, "_update_grasp_progress_lead", forbidden)
    monkeypatch.setattr(execution, "_opening_lookahead", forbidden)
    monkeypatch.setattr(execution.solver, "step", forbidden)
    monkeypatch.setattr(execution.solver, "reset", forbidden)
    monkeypatch.setattr(policy, "update", forbidden)
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    command = execution._revalidate_prepared_command(fresh, candidate_positions=mappings[0],
        reference_positions=mappings[1], previous_positions=mappings[2])
    assert command.positions == mappings[0]
    assert before == (execution._single_compliance_lead, execution._single_angle_bias,
                      execution._last_timestamp, execution._last_angle, fixtures.history(policy))
    assert execution.goal.lookahead == .015 and execution._single_angle_bias == 0.
