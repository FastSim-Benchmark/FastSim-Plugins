from dataclasses import replace

import pytest

from fastsim_plugin_mission.task.actions.authoring import compile_action
from fastsim_plugin_mission.task.motions import decode_motion, encode_motion
from fastsim_plugin_mission.task.motions.transition import (
    JointTransition,
    intermediate_request,
    plan_joint_transition,
    retime_transition,
)
from fastsim_plugin_mission.task.unisolver.arm.types import (
    JointPlanRequest,
    JointTrajectory,
    MotionPlanResult,
    PlanStatus,
    PosturePlan,
)
from fastsim_plugin_mission.task.unisolver.core.models import FrameId, JointState


def fixture(*, direct=True, timeout=30):
    start = JointState("r", FrameId("captured:1"), ("arm", "finger", "yaw"), (0.0, -0.02, 7.0), revision=12)
    goal = replace(start, position=(1.0, -0.02, 7.0))
    final = JointPlanRequest(start, goal, allow_boundary_collision="start", posture=PosturePlan(
        (goal,), (), ("finger", "yaw"), 1e-5, contact_scope="attached_object",
    ))
    settings = JointTransition(({"arm": 0.2}, {"arm": 0.4}), try_direct=direct, timeout_s=timeout)
    intermediates = tuple(intermediate_request(
        final, v, to_solver=lambda row: row, physical_positions=start.position,
        held_joints=frozenset(("finger", "yaw")),
    ) for v in settings.via)
    return final, intermediates, settings


def success(request, *, dt=0.1):
    return MotionPlanResult(PlanStatus.SUCCESS, JointTrajectory(
        request.start_state.frame_id, request.start_state.joint_names,
        (request.start_state.position, request.goal_state.position), dt=dt,
    ))


def test_search_rejects_dead_end_before_selecting_second_complete_route():
    final, intermediates, settings = fixture()
    requests = []

    def solve(request):
        requests.append(request)
        if request.start_state.position[0] in (0.0, 0.2) and request.goal_state.position[0] == 1:
            return MotionPlanResult(PlanStatus.INFEASIBLE)
        return success(request, dt=0.2 if request.start_state.position[0] == 0.4 else 0.1)

    result = plan_joint_transition(final, intermediates, settings, solve=solve, cancelled=lambda: False)
    assert result.success
    assert result.diagnostics["transition"]["selected_via"] == 1
    assert len(requests) == 5
    assert [r.allow_boundary_collision for r in requests] == ["start", "start", "none", "start", "none"]
    assert all(r.collision_policy is final.collision_policy and r.robot_root is final.robot_root for r in requests)
    assert result.trajectory.position == ((0.0, -0.02, 7.0), (0.4, -0.02, 7.0))
    assert result.trajectory.dt == 0.1
    assert result.trajectory.velocity is None


@pytest.mark.parametrize("status", [PlanStatus.INFEASIBLE, PlanStatus.TIMEOUT, PlanStatus.ERROR, PlanStatus.CANCELLED])
def test_failures_never_return_partial_trajectory(status):
    final, intermediates, settings = fixture(direct=False)
    calls = []

    def solve(request):
        calls.append(request)
        return success(request) if request.goal_state.position[0] < 1 else MotionPlanResult(status)

    result = plan_joint_transition(final, intermediates, settings, solve=solve, cancelled=lambda: False)
    assert result.status is status
    assert result.trajectory is None
    assert len(calls) == (2 if status in {PlanStatus.ERROR, PlanStatus.CANCELLED} else 4)


def test_direct_success_needs_one_solve_and_preserves_result():
    final, intermediates, settings = fixture()
    calls = []

    def solve(request):
        calls.append(request)
        return success(request)

    result = plan_joint_transition(final, intermediates, settings, solve=solve, cancelled=lambda: False)
    assert len(calls) == 1
    assert result.trajectory.position == (final.start_state.position, final.goal_state.position)
    assert result.diagnostics["transition"]["selected_via"] is None


def test_single_budget_rejects_late_success_and_never_starts_departure():
    final, intermediates, settings = fixture(direct=False, timeout=1)
    now = [0.0]
    calls = []

    def solve(request):
        calls.append(request)
        assert request.options.timeout_s == 1
        now[0] = 2.0
        return success(request)

    result = plan_joint_transition(final, intermediates, settings, solve=solve,
                                   cancelled=lambda: False, clock=lambda: now[0])
    assert result.status is PlanStatus.TIMEOUT
    assert len(calls) == 1
    assert result.trajectory is None


@pytest.mark.parametrize("during", [False, True])
def test_cancellation_stops_all_remaining_candidates(during):
    final, intermediates, settings = fixture(direct=False)
    cancelled = [not during]
    calls = []

    def solve(request):
        calls.append(request)
        cancelled[0] = True
        return success(request)

    result = plan_joint_transition(final, intermediates, settings, solve=solve, cancelled=lambda: cancelled[0])
    assert result.status is PlanStatus.CANCELLED
    assert len(calls) == int(during)
    assert result.trajectory is None


@pytest.mark.parametrize("defect", ["layout", "frame", "start", "endpoint", "hold", "untimed"])
def test_invalid_solver_output_is_not_repaired(defect):
    final, intermediates, settings = fixture(direct=False)

    def solve(request):
        result = success(request)
        trajectory = result.trajectory
        if defect == "layout":
            trajectory = replace(trajectory, joint_names=("wrong", "finger", "yaw"))
        elif defect == "frame":
            trajectory = replace(trajectory, frame_id=FrameId("other"))
        elif defect == "start":
            trajectory = replace(trajectory, position=((9.0, -0.02, 7.0), trajectory.position[-1]))
        elif defect == "endpoint":
            trajectory = replace(trajectory, position=(trajectory.position[0], (9.0, -0.02, 7.0)))
        elif defect == "hold":
            trajectory = replace(trajectory, position=(
                trajectory.position[0], (0.1, 0.0, 7.0), trajectory.position[-1],
            ))
        elif defect == "untimed":
            trajectory = replace(trajectory, dt=None)
        return replace(result, trajectory=trajectory)

    with pytest.raises(ValueError):
        plan_joint_transition(final, intermediates, settings, solve=solve, cancelled=lambda: False)


@pytest.mark.parametrize("values", [{"finger": -0.02}, {"unknown": 0.0}, {"yaw": 0.0}])
def test_unknown_or_held_axes_rejected_even_if_the_value_matches(values):
    final, _, _ = fixture()
    with pytest.raises(ValueError, match="unknown or hold_current"):
        intermediate_request(final, values, to_solver=lambda row: row, physical_positions=final.start_state.position,
                             held_joints=frozenset(("finger", "yaw")))


def test_coordinate_conversion_preserves_physical_winding_and_omitted_axes():
    final, _, _ = fixture()
    seen = []

    def convert(row):
        seen.append(row)
        return (*row[:2], row[2] - 6.0)

    intermediate = intermediate_request(final, {"arm": 0.2}, to_solver=convert,
                                        physical_positions=final.start_state.position,
                                        held_joints=frozenset(("finger", "yaw")))
    assert seen == [(0.2, -0.02, 7.0)]
    assert intermediate.goal_state.position == (0.2, -0.02, 1.0)


def raw():
    return {"name": "bridge", "kind": "joints", "robot": "r", "solver_profile": "arm",
            "joints": {"arm": 1.0}, "transition": {"via": [{"arm": 0.2}, {"arm": 0.4}]}}


def test_motion_and_action_roundtrip_are_lossless():
    motion = decode_motion(raw(), "$")
    assert decode_motion(encode_motion(motion), "$") == motion
    body = {k: v for k, v in raw().items() if k not in {"kind", "name"}}
    action = compile_action({"type": "move_to_joint_state", **body}, name="bridge", path="$")
    assert action.motion_list[0].transition == motion.transition
    assert motion.requires_goalset_planning


@pytest.mark.parametrize("quantity,limit,expected", [
    ("velocity", 0.1, 10.0), ("acceleration", 0.01, 10.0), ("jerk", 0.002, 10.0),
])
def test_joined_grid_retiming_preserves_edges_and_enforces_each_derivative(quantity, limit, expected):
    path = JointTrajectory(FrameId("capture"), ("j",), ((0.0,), (1.0,), (1.0,), (1.0,), (1.0,), (0.0,)), dt=0.1)
    limits = {q: {"j": 1000.0} for q in ("velocity", "acceleration", "jerk")}
    limits[quantity]["j"] = limit
    result = retime_transition(path, limits, 0.2)
    assert result.position == path.position
    assert result.dt == pytest.approx(expected)
    assert result.velocity is result.acceleration is result.jerk is None


def test_retiming_never_exceeds_command_rate_or_speeds_up_a_native_path():
    path = JointTrajectory(FrameId("capture"), ("j",), ((0.0,), (0.0,)), dt=0.1)
    limits = {q: {"j": 1.0} for q in ("velocity", "acceleration", "jerk")}
    assert retime_transition(path, limits, 0.2).dt == 0.2
    assert retime_transition(path, limits, 0.05).dt == 0.1


@pytest.mark.parametrize("transition", [
    {"via": []}, {"via": [{}]}, {"via": [{"arm": float("nan")}]}, {"via": [{"arm": True}]},
    {"via": [{"arm": 0.2}] * 17}, {"via": [{"arm": 0.2}], "try_direct": 1},
    {"via": [{"arm": 0.2}], "timeout_s": 0}, {"via": [{"arm": 0.2}], "timeout_s": 301},
    {"via": [{"arm": 0.2}], "typo": True},
])
def test_transition_config_rejects_invalid_values(transition):
    with pytest.raises(ValueError):
        decode_motion({**raw(), "transition": transition}, "$")


@pytest.mark.parametrize("override", [
    {"solver_profile": None}, {"allow_boundary_collision": "end"},
    {"hold_axis": {"axis": [0, 0, 1]}}, {"completion": "all_frames_applied"},
])
def test_unsupported_motion_combinations_are_rejected(override):
    with pytest.raises(ValueError):
        decode_motion({**raw(), **override}, "$")
