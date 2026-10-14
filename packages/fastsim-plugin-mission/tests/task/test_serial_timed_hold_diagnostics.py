"""Only the final timed guard's actual rejection supplies holding evidence."""

import json
from copy import deepcopy
from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task import test_serial_nominal_hold_reserve as fixtures

from fastsim_plugin_mission.task.motions import cartesian_frame_plan as cartesian
from fastsim_plugin_mission.task.motions.bounded_frame_plan import FramePlanResult

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
body_policy = fixtures.body_policy


def timed_case(policy, observed, monkeypatch, *, frame_kind="push", kind="position", offset=.00075,
               probe_rejection=False):
    """Use real FK/checks and frozen toy knots; never invoke an IK or QP solve."""
    robot = policy.robot
    start = robot.configuration(observed.positions)
    robot.update(start)
    frame = getattr(policy, frame_kind).frame
    target = robot.pose(frame).copy()
    values = dict(observed.positions)
    if kind == "position":
        joint = robot.model.frames[robot.model.getFrameId(frame)].parentJoint
        values[robot.model.names[joint]] += offset
    else:
        policy.config = replace(policy.config, alignment_tolerance_m=.01)
        policy.planner.config = policy.config
        values["carrier_yaw"] += offset
    end = robot.configuration(values)
    half = pin.integrate(robot.model, start, pin.difference(robot.model, start, end)*.1)
    steady = {frame: target}
    timed = SimpleNamespace(configurations=(start, half, end), sample_count=2)
    checks = []

    def complete(planner, q, goals, obstacles, held, **options):
        assert cartesian.validate_cartesian_path(planner, (q,), obstacles, held, **options) is None
        if probe_rejection:
            # A discarded chord probe may fail without making the original
            # complete path fail or creating final-timed rejection evidence.
            checks.append(options["state_guard"](end.copy()))
            robot.update(start)
        return FramePlanResult(True, "succeeded", (start.copy(),), 0, 0., 0., 1, 0., 1)

    monkeypatch.setattr(cartesian, "checked_cartesian_plan", complete)
    monkeypatch.setattr(policy, "_time_plan", lambda result: timed)
    return start, end, target, steady, timed, checks


def invoke(policy, observed, start, steady, attempt, *, obstacles=(), parked=False):
    return policy._cartesian_plan(
        start, (steady,), obstacles, policy._body_holds(observed.positions), steady,
        state=observed if parked else None, hinge=observed.hinge_pose, axis=observed.hinge_axis, attempt=attempt,
    )


@pytest.mark.parametrize("frame_kind", ["pull", "push"])
@pytest.mark.parametrize("kind", ["position", "rotation"])
def test_actual_final_timed_callback_records_q_residuals_target_and_quarter_limits(
    body_policy, monkeypatch, frame_kind, kind,
):
    policy, observed, _ = body_policy
    offset = .00075 if kind == "position" else .003
    start, end, target, steady, _, _ = timed_case(
        policy, observed, monkeypatch, frame_kind=frame_kind, kind=kind, offset=offset,
    )
    policy.robot.update(end)
    actual = policy.robot.pose(getattr(policy, frame_kind).frame).copy()
    position = float(np.linalg.norm(actual.translation-target.translation))
    rotation = float(np.linalg.norm(pin.log3(target.rotation.T@actual.rotation)))
    policy.robot.update(start)
    attempt = {}
    assert invoke(policy, observed, start, steady, attempt) is None
    frame = getattr(policy, frame_kind).frame
    assert attempt["status"] == f"timed_nominal_steady_frame_pose:{frame}"
    failure = attempt["timed_state_guard_failure"]
    assert failure == {
        "source": "timed_state_guard", "callback_index_zero_based": 2,
        "candidate_model_q": end.tolist(), "frame": frame,
        "position_residual_m": position, "rotation_residual_rad": rotation,
        "position_residual_finite": True, "rotation_residual_finite": True,
        "quarter_position_limit_m": .25*policy.config.alignment_tolerance_m,
        "quarter_rotation_limit_rad": .25*policy.config.alignment_tolerance_rad,
        "target_model_se3": target.homogeneous.tolist(),
    }
    assert not {"sample_index", "segment_index", "timed_configuration_index"} & failure.keys()
    saved = deepcopy(failure)
    end[:] = start
    target.translation[:] = 999.
    assert failure == saved
    fixtures.assert_fk(policy, observed)


def test_discarded_original_probe_failure_is_not_final_timed_evidence(body_policy, monkeypatch):
    policy, observed, _ = body_policy
    start, _, _, steady, timed, checks = timed_case(policy, observed, monkeypatch, probe_rejection=True)
    timed.configurations = (start,)
    timed.sample_count = 0
    attempt = {}
    assert invoke(policy, observed, start, steady, attempt) is not None
    assert checks == [f"nominal_steady_frame_pose:{policy.push.frame}"]
    assert attempt["status"] == "succeeded" and "timed_state_guard_failure" not in attempt
    fixtures.assert_fk(policy, observed)


def test_quarter_boundary_acceptance_does_not_create_failure_metadata(body_policy, monkeypatch):
    policy, observed, _ = body_policy
    start, end, target, steady, _, _ = timed_case(policy, observed, monkeypatch, offset=.0005)
    policy.robot.update(end)
    error = float(np.linalg.norm(policy.robot.pose(policy.push.frame).translation-target.translation))
    policy.config = replace(policy.config, alignment_tolerance_m=4*error)
    policy.planner.config = policy.config
    policy.robot.update(start)
    attempt = {}
    assert invoke(policy, observed, start, steady, attempt) is not None
    assert "timed_state_guard_failure" not in attempt
    fixtures.assert_fk(policy, observed)


def test_geometry_rejection_before_timed_callback_does_not_invent_q(body_policy, monkeypatch):
    policy, observed, _ = body_policy
    start, end, _, steady, _, _ = timed_case(policy, observed, monkeypatch)
    policy.robot.update(end)
    block = Obstacle("timed_block", coal.Sphere(.005), policy.robot.pose(policy.push.frame).copy())
    policy.robot.update(start)

    def complete(planner, q, goals, obstacles, held, **options):
        return FramePlanResult(True, "succeeded", (start.copy(),), 0, 0., 0., 1, 0., 1)

    monkeypatch.setattr(cartesian, "checked_cartesian_plan", complete)
    attempt = {}
    assert invoke(policy, observed, start, steady, attempt, obstacles=(block,)) is None
    assert "clearance" in attempt["status"] or "collision" in attempt["status"]
    assert "timed_state_guard_failure" not in attempt
    fixtures.assert_fk(policy, observed)


def test_non_holding_state_guard_failure_is_not_relabelled(body_policy, monkeypatch):
    from fastsim_plugin_mission.task.motions import door_exit_routes

    policy, observed, _ = body_policy
    start, _, _, steady, timed, _ = timed_case(policy, observed, monkeypatch, offset=0.)
    timed.configurations = (start,)
    timed.sample_count = 0
    calls = []

    def parked(*args, **kwargs):
        calls.append(True)
        return len(calls) == 1

    monkeypatch.setattr(door_exit_routes, "parked_tool_clear", parked)
    attempt = {}
    assert invoke(policy, observed, start, steady, attempt, parked=True, obstacles=observed.obstacles) is None
    assert attempt["status"] == "timed_parked_tool_path_uncertified"
    assert "timed_state_guard_failure" not in attempt and len(calls) == 2
    fixtures.assert_fk(policy, observed)


def test_nonfinite_diagnostic_residuals_remain_portable_without_changing_rejection(body_policy, monkeypatch):
    policy, observed, _ = body_policy
    start, _, _, steady, _, _ = timed_case(policy, observed, monkeypatch)
    original_check = cartesian.validate_cartesian_path
    calls = []

    def final_check(planner, configurations, obstacles, held, **options):
        calls.append(True)
        if len(calls) == 1:
            return original_check(planner, configurations, obstacles, held, **options)
        # Isolate diagnostic serialization from geometry. The original guard
        # rejects nonfinite residuals; this does not certify a path or motion.
        with monkeypatch.context() as isolated:
            isolated.setattr(np.linalg, "norm", lambda value: float("inf"))
            try:
                return options["state_guard"](configurations[-1].copy())
            finally:
                policy.robot.update(start)

    monkeypatch.setattr(cartesian, "validate_cartesian_path", final_check)
    attempt = {}
    assert invoke(policy, observed, start, steady, attempt) is None
    assert attempt["status"] == f"timed_nominal_steady_frame_pose:{policy.push.frame}"
    failure = attempt["timed_state_guard_failure"]
    assert failure["position_residual_m"] is failure["rotation_residual_rad"] is None
    assert failure["position_residual_finite"] is failure["rotation_residual_finite"] is False
    json.dumps(attempt, allow_nan=False)
    fixtures.assert_fk(policy, observed)
