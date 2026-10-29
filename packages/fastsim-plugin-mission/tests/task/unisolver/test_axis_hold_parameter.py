"""Per-call axis options survive the adapter and unsupported backends reject them."""

from dataclasses import replace
from threading import RLock
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.unisolver import ToolAxisHold
from fastsim_plugin_mission.task.unisolver.arm.types import (
    JointPlanRequest,
    MotionPlanResult,
    PlanStatus,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import CuroboBackend
from fastsim_plugin_mission.task.unisolver.backends.curobo.bindings import CuroboBindings
from fastsim_plugin_mission.task.unisolver.backends.lula.backend import LulaBackend
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.core.models import JointState, Pose, RobotRootState


@pytest.mark.parametrize("kind", ["pose", "joints"])
@pytest.mark.parametrize("boundary", ["none", "start", "end", "both"])
def test_adapter_forwards_one_motion_parameter_and_omits_it_on_next_call(kind, boundary):
    backend = CuroboBackend.__new__(CuroboBackend)
    backend._fixed_model = False
    backend._profile_ee = None
    backend._lock = RLock()
    backend._source_world = None
    state = JointState("robot", FrameId.world(), ("joint",), (0.0,))
    root = RobotRootState.identity("robot", state.frame_id)
    backend._request_root = lambda *args: root
    backend._world_filter_root = lambda *args: None
    backend._joint_state = lambda value, *args, **kwargs: value
    backend._sync_motion_attachment = lambda *args: None
    backend._goal_tool_pose = lambda *args: "native_goal"
    outcome = MotionPlanResult(PlanStatus.INFEASIBLE)
    backend._motion_result = lambda _start, result, elapsed: outcome
    calls = []

    def record(**kwargs):
        calls.append(kwargs)
        return "planned"

    solver = SimpleNamespace(
        kinematics=SimpleNamespace(joint_names=("joint",), tool_frames=("ee", "attached_object")),
        plan_pose=record,
        plan_cspace=record,
    )
    bindings = CuroboBindings(
        torch=None,
        world_config_cls=None,
        collision_checker_mesh=None,
        pose_cls=None,
        joint_state_cls=None,
        motion_planner_cls=type(solver),
        axis_hold_cls=ToolAxisHold,
        boundary_collision_supported=True,
    )
    backend._ensure_motion = lambda *args, **kwargs: (bindings, solver)
    hold = ToolAxisHold((0.2, 0.3, 0.4), 0.02)
    if kind == "joints":
        request = JointPlanRequest(state, state, hold_axis=hold, allow_boundary_collision=boundary)
        operation = backend.plan_to_joints
    else:
        request = PosePlanRequest(state, (Pose(state.frame_id, (0, 0, 0), (1, 0, 0, 0)),),
                                  hold_axis=hold, allow_boundary_collision=boundary)
        operation = backend.plan_to_pose
    assert operation(request) is outcome
    forwarded = calls[0]["hold_axis"]
    assert tuple(forwarded) == ("ee",)
    assert forwarded["ee"].axis == pytest.approx(hold.axis)
    assert forwarded["ee"].tolerance_rad == 0.02
    assert calls[0].get("allow_boundary_collision", "none") == boundary
    assert operation(replace(request, hold_axis=None, allow_boundary_collision="none")) is outcome
    assert "hold_axis" not in calls[1]
    assert "allow_boundary_collision" not in calls[1]
    if boundary != "none":
        with pytest.raises(ConfigurationError, match="per-motion boundary contact"):
            backend._boundary_options(request, replace(bindings, boundary_collision_supported=False))
    with pytest.raises(ConfigurationError, match="per-motion AxisHold"):
        backend._axis_hold_options(request, replace(bindings, axis_hold_cls=None), solver)
    solver.kinematics.tool_frames = ("left", "right")
    with pytest.raises(ConfigurationError, match="one explicit"):
        backend._axis_hold_options(request, bindings, solver)


def test_lula_rejects_axis_request_before_touching_native_solver():
    backend = LulaBackend.__new__(LulaBackend)
    state = JointState("robot", FrameId.world(), ("joint",), (0.0,))
    request = PosePlanRequest(
        state,
        (Pose(state.frame_id, (0, 0, 0), (1, 0, 0, 0)),),
        hold_axis=ToolAxisHold((0, 0, 1)),
    )
    result = backend.plan_to_pose(request)
    assert not result.success


def test_lula_rejects_boundary_contact_before_touching_native_solver():
    backend = LulaBackend.__new__(LulaBackend)
    state = JointState("robot", FrameId.world(), ("joint",), (0.0,))
    request = PosePlanRequest(
        state, (Pose(state.frame_id, (0, 0, 0), (1, 0, 0, 0)),), allow_boundary_collision="end",
    )
    assert not backend.plan_to_pose(request).success
