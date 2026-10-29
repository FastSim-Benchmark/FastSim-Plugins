"""Opt-in active-hand references preserve measured progress and legacy defaults."""

from dataclasses import replace
from types import SimpleNamespace as NS

import pytest
from tests.task import test_owned_captured_hold_execution as owned
from tests.task.test_revolute_door_motion import document, secondary_document

from fastsim_plugin_mission.runtime.plan_codec import _materialized_task
from fastsim_plugin_mission.task.config.admission import admit_task
from fastsim_plugin_mission.task.config.codec import task_from_dict, task_to_dict
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import decode_motion, encode_motion
from fastsim_plugin_mission.task.motions.door_execution import RevoluteDoorExecution
from fastsim_plugin_mission.task.result import Ok

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
qp = pytest.importorskip("fastsim_wholebody_qp")
scene = owned.scene
release_scene = owned.release_scene
serial_scene = owned.serial_scene
shared_carrier_scene = owned.shared_carrier_scene
owned_controller = owned.owned_controller


def active_document():
    value = document()
    secondary = secondary_document(tool_frame="left")
    secondary["target"]["pose"].update(frame="object_link", object="door", link="panel")
    value.update(secondary_ee=secondary, active_hand_speed_rad_s=.12, handoff={
        "pull_effector": "pull", "push_effector": "push", "push_geometry": "panel",
        "order": "release_then_enter",
    })
    return value


def test_authoring_roundtrip_and_legacy_omission():
    value = active_document()
    motion = decode_motion(value, "$.motion")
    assert motion.active_hand_speed_rad_s == .12
    assert decode_motion(encode_motion(motion), "$.motion") == motion
    legacy = decode_motion(document(), "$.motion")
    assert legacy.active_hand_speed_rad_s is None
    assert "active_hand_speed_rad_s" not in encode_motion(legacy)
    assert decode_motion({**active_document(), "active_hand_speed_rad_s": .5}, "$").active_hand_speed_rad_s == .5


@pytest.mark.parametrize("speed", [None, True, "0.12", 0, -.1, .500001, float("nan"), float("inf")])
def test_invalid_requested_speed_rejects(speed):
    with pytest.raises(ConfigurationError, match="active_hand_speed_rad_s"):
        decode_motion({**active_document(), "active_hand_speed_rad_s": speed}, "$.motion")


@pytest.mark.parametrize("order", [None, "support_then_release"])
def test_unsupported_contact_policy_rejects(order):
    value = active_document()
    if order is None:
        del value["handoff"]
    else:
        value["handoff"]["order"] = order
    with pytest.raises(ConfigurationError, match="release_then_enter"):
        decode_motion(value, "$.motion")


def test_locked_plan_materialization_preserves_reference_speed():
    value = active_document()
    del value["name"]
    task = task_from_dict({"format_version": 1, "name": "active-door", "actions": [{
        "name": "open", "type": "custom", "robot": "robot", "motions": {"move": value},
    }], "policy": {"retry": {"max_attempts": 1}, "snapshot": {"enabled": False}}})
    assert isinstance(task, Ok)
    admitted = admit_task(task.value)
    assert isinstance(admitted, Ok)
    lookup = {(item.action_name, item.motion_name, item.ee): item for item in admitted.value.pose_sets}
    materialized = _materialized_task(task.value, lookup)
    encoded = task_to_dict(materialized)
    assert isinstance(encoded, Ok)
    restored = task_from_dict(encoded.value)
    assert isinstance(restored, Ok)
    assert restored.value.actions[0].motion_list[0].active_hand_speed_rad_s == .12


@pytest.fixture
def reference():
    execution = object.__new__(RevoluteDoorExecution)
    execution.motion = NS(active_hand_speed_rad_s=.12, ee="pull", door=NS(target_angle_rad=.8))
    execution.handoff = NS(phase="pull", stage_started=None, push=NS(frame="push"))
    execution.goal = NS(direction=1., tolerance=.005)
    execution.config = NS(dt=.1)
    execution.started_at = 0.
    execution.diagnostics = {"measured_angle_rate_rad_s": .04, "capture_interval_s": .2}
    execution._opening_reference_cap = lambda *args: .1
    execution.robot = NS(pose=lambda _: pin.SE3(np.eye(3), np.array([1., 0., .5])))
    return execution


def target_values():
    pose = pin.SE3(pin.rpy.rpyToMatrix(.1, .2, .3), np.array([1.2, .2, .4]))
    idle = pin.SE3(np.eye(3), np.array([-.5, .1, .2]))
    point = qp.PointTarget("push", np.array([1., 0., .2]), local_point=np.array([.02, .01, 0.]))
    return {"pull": pose, "idle": idle}, (point,)


def test_pull_twist_is_at_target_origin_and_preserves_geometry(reference):
    frames, points = target_values()
    hinge = pin.SE3(np.eye(3), np.array([.1, -.2, .3]))
    axis = np.array([0., 0., 1.])
    output, output_points = reference._active_hand_targets(NS(timestamp=2., measured_angle=.2),
                                                          hinge, axis, frames, points)
    target = output["pull"]
    assert isinstance(target, qp.PoseTarget)
    np.testing.assert_allclose(target.twist, np.r_[np.cross(.12*axis, frames["pull"].translation-hinge.translation),
                                                  .12*axis])
    assert output["idle"] is frames["idle"] and output_points is points
    assert not isinstance(frames["pull"], qp.PoseTarget)
    assert reference.diagnostics["active_hand_reference"]["measured_angular_rate_rad_s"] == .04


@pytest.mark.parametrize("direction", [-1., 1.])
def test_achieved_tangent_diagnostic_uses_QP_velocity_at_actual_point(reference, direction):
    reference.goal.direction = direction
    reference.motion.door.target_angle_rad = direction*.8
    frames, points = target_values()
    hinge, axis = pin.SE3.Identity(), np.array([0., 0., 1.])
    reference._active_hand_targets(NS(timestamp=2., measured_angle=.2), hinge, axis, frames, points)
    reference.robot.model = NS(getFrameId=lambda _: 0)
    reference.robot.point_jacobian = lambda frame, point: np.eye(3)
    numerical = np.array([0., direction*.04, .2])
    reference._active_hand_result_diagnostics(hinge, axis, numerical)
    diagnostic = reference.diagnostics["active_hand_reference"]
    assert diagnostic["numerical_tangential_angular_rate_rad_s"] == pytest.approx(direction*.04)
    assert diagnostic["numerical_to_requested_rate_ratio"] == pytest.approx(1./3.)
    np.testing.assert_array_equal(diagnostic["numerical_point_velocity_model_m_s"], numerical)


def test_achieved_tangent_diagnostic_handles_stationary_and_degenerate_reference(reference):
    reference.diagnostics["active_hand_reference"] = {
        "phase": "pull", "current_point_model_m": [0., 0., .5],
        "frame": "pull", "feedforward_angular_rate_rad_s": 0.,
    }
    reference.robot.model = NS(getFrameId=lambda _: 0)
    reference.robot.point_jacobian = lambda frame, point: np.eye(3)
    reference._active_hand_result_diagnostics(pin.SE3.Identity(), np.array([0., 0., 1.]), np.zeros(3))
    assert reference.diagnostics["active_hand_reference"]["numerical_tangential_angular_rate_rad_s"] is None
    assert reference.diagnostics["active_hand_reference"]["numerical_to_requested_rate_ratio"] is None


def test_frozen_capture_chart_rotates_derivative_without_origin_shift(reference):
    frames, points = target_values()
    hinge = pin.SE3(np.eye(3), np.array([.1, -.2, .3]))
    axis = np.array([0., 0., 1.])
    observed = NS(timestamp=2., measured_angle=.2)
    original, _ = reference._active_hand_targets(observed, hinge, axis, frames, points)
    chart = pin.SE3(pin.rpy.rpyToMatrix(.4, -.5, .7), np.array([5., -3., 2.]))
    transformed = {frame: chart*pose for frame, pose in frames.items()}
    output, _ = reference._active_hand_targets(observed, chart*hinge, chart.rotation@axis, transformed, points)
    np.testing.assert_allclose(output["pull"].twist[:3], chart.rotation@original["pull"].twist[:3])
    np.testing.assert_allclose(output["pull"].twist[3:], chart.rotation@original["pull"].twist[3:])


def test_push_phase_entry_ramp_and_existing_point_target(reference):
    frames, points = target_values()
    reference.handoff.phase = "push"
    reference.handoff.stage_started = 20.
    hinge, axis = pin.SE3.Identity(), np.array([0., 0., 1.])
    same_frames, fresh = reference._active_hand_targets(NS(timestamp=20., measured_angle=.2),
                                                       hinge, axis, frames, points)
    assert same_frames is frames
    np.testing.assert_array_equal(fresh[0].velocity, np.zeros(3))
    _, fresh = reference._active_hand_targets(NS(timestamp=20.5, measured_angle=.2), hinge, axis, frames, points)
    np.testing.assert_allclose(fresh[0].velocity, np.cross(.06*axis, points[0].point))
    np.testing.assert_array_equal(points[0].velocity, np.zeros(3))
    np.testing.assert_array_equal(fresh[0].local_point, points[0].local_point)
    assert fresh[0].weight == points[0].weight


@pytest.mark.parametrize("phase", ["settle", "release", "withdraw", "enter", "contact", "finish"])
def test_inactive_final_phase_suppresses_before_geometry_queries(reference, phase):
    reference.handoff.phase = phase
    reference._opening_reference_cap = lambda *args: pytest.fail("inactive phase queried motion capability")
    frames, points = target_values()
    output, tasks = reference._active_hand_targets(NS(timestamp=2., measured_angle=.2), pin.SE3.Identity(),
                                                 np.array([0., 0., 1.]), frames, points)
    assert output is frames and tasks is points
    assert reference.diagnostics["active_hand_reference"]["suppression"] == f"phase_{phase}"


@pytest.mark.parametrize("direction", [-1., 1.])
def test_ideal_measured_point_tracking_enters_goal_band_in_finite_steps(reference, direction):
    reference.goal.direction = direction
    reference.motion.door.target_angle_rad = direction*.8
    reference.handoff.phase = "push"
    frames, points = target_values()
    angle = 0.
    for step in range(150):
        reference._active_hand_targets(NS(timestamp=2.+step*.1, measured_angle=angle),
                                       pin.SE3.Identity(), np.array([0., 0., 1.]), frames, points)
        diagnostic = reference.diagnostics["active_hand_reference"]
        angle += diagnostic["feedforward_angular_rate_rad_s"]*.1
        if abs(reference.motion.door.target_angle_rad-angle) <= reference.goal.tolerance:
            break
    else:
        pytest.fail("point-reference flow never entered the measured goal band")
    reference.handoff.phase = "finish"
    reference._active_hand_targets(NS(timestamp=20., measured_angle=angle), pin.SE3.Identity(),
                                   np.array([0., 0., 1.]), frames, points)
    assert reference.diagnostics["active_hand_reference"]["feedforward_angular_rate_rad_s"] == 0.


def test_geometry_cap_is_independent_of_nominal_lead_and_rate_braking(reference):
    del reference._opening_reference_cap
    reference.config = NS(dt=.1, alignment_tolerance_m=.002)
    reference.solver_config = NS(joint_motion={}, default_motion=NS(speed_limit=.3))
    reference._held_positions = {}
    reference.robot = NS(independent=("joint",), point_jacobian=lambda *_: np.array([[0.], [1.], [0.]]),
                         model=NS(nv=1, getFrameId=lambda _: 0, getJointId=lambda _: 0,
                                  joints=[NS(idx_v=0)], velocityLimit=np.array([.4])))
    cap = reference._opening_reference_cap(pin.SE3.Identity(), np.array([0., 0., 1.]),
                                          np.array([1., 0., 0.]), np.array([1., 0., 0.]))
    assert cap == pytest.approx(.03)
    reference._held_positions = {"joint": 0.}
    with pytest.raises(RuntimeError, match="no modeled tangential"):
        reference._opening_reference_cap(pin.SE3.Identity(), np.array([0., 0., 1.]),
                                         np.array([1., 0., 0.]), np.array([1., 0., 0.]))


def test_disabled_mode_preserves_original_numeric_values(reference):
    reference.motion.active_hand_speed_rad_s = None
    frames, points = target_values()
    output, tasks = reference._active_hand_targets(None, None, None, frames, points)
    assert output is frames and tasks is points


def test_multiple_push_targets_reject(reference):
    reference.handoff.phase = "push"
    frames, points = target_values()
    with pytest.raises(RuntimeError, match="exactly one"):
        reference._active_hand_targets(NS(timestamp=2., measured_angle=.2), pin.SE3.Identity(),
                                       np.array([0., 0., 1.]), frames, (*points, replace(points[0])))


@pytest.mark.parametrize("final_phase", ["pull", "settle", "finish"])
def test_execution_assembles_after_policy_transition_and_restores_capture_fk(
    owned_controller, monkeypatch, final_phase,
):
    execution, policy, observed, velocity, _, _ = owned_controller
    execution.motion = replace(execution.motion, active_hand_speed_rad_s=.12)
    policy.motion = execution.motion
    state = replace(observed, timestamp=1.5)
    robot = execution.robot
    captured_q = robot.configuration(state.positions)
    robot.update(captured_q)
    captured_pose = robot.pose(execution.motion.ee).copy()
    trial_q = robot.configuration({**state.positions, "left_x": state.positions["left_x"]+.04})

    def policy_update(*args, **kwargs):
        if final_phase != "pull":
            policy._transition(final_phase, state.timestamp)
        robot.update(trial_q)
        return captured_pose, (), state.obstacles

    monkeypatch.setattr(policy, "update", policy_update)
    monkeypatch.setattr(execution, "_opening_lookahead", lambda *args: pytest.fail("old nominal lookahead"))
    if final_phase == "pull":
        original = execution._active_hand_targets

        def final_targets(*args):
            np.testing.assert_allclose(robot.pose(execution.motion.ee).homogeneous, captured_pose.homogeneous)
            return original(*args)

        monkeypatch.setattr(execution, "_active_hand_targets", final_targets)
    problems = []

    def solve(problem):
        problems.append(problem)
        return NS(velocity=velocity.copy(), status="solved", minimum_distance=.1, closest_pair=None)

    monkeypatch.setattr(execution.solver, "step", solve)
    execution.step(state)
    assert len(problems) == 1
    target = problems[0].frame_targets[execution.motion.ee]
    assert isinstance(target, qp.PoseTarget) == (final_phase == "pull")
    assert execution.diagnostics["active_hand_reference"]["phase"] == final_phase
    if final_phase != "pull":
        assert execution.diagnostics["active_hand_reference"]["feedforward_angular_rate_rad_s"] == 0.
    else:
        assert np.linalg.norm(target.twist[3:]) > 0


@pytest.mark.parametrize("helper", ["_opening_reference_cap", "_active_hand_targets", "_active_hand_phase_diagnostics"])
def test_replaced_reference_helper_invalidates_basic_authority(owned_controller, monkeypatch, helper):
    execution, _, _, _, _, _ = owned_controller
    assert execution._owned_hold_basic_authority()
    original = getattr(execution, helper)
    monkeypatch.setattr(execution, helper, lambda *args, **kwargs: original(*args, **kwargs))
    assert not execution._owned_hold_basic_authority()
