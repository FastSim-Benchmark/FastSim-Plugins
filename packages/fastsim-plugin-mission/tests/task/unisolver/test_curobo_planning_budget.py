"""The native MotionPlanner adapter must forward and report request time budgets."""
from threading import RLock
from types import SimpleNamespace

import pytest
import torch

from fastsim_plugin_mission.task.unisolver.arm.types import MotionPlanOptions, MotionPlanResult, PlanStatus
from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import CuroboBackend


@pytest.mark.parametrize('kind', ['pose', 'joints', 'posture'])
@pytest.mark.parametrize('expired', [False, True])
def test_native_budget_forwarding_and_timeout_mapping(monkeypatch, kind, expired):
    from fastsim_plugin_mission.task.unisolver.backends.curobo import backend as module
    now = [0.0]
    monkeypatch.setattr(module, 'time', SimpleNamespace(perf_counter=lambda: now[0]))
    backend = CuroboBackend.__new__(CuroboBackend)
    backend._fixed_model = False
    backend._lock = RLock()
    backend._source_world = None
    backend._request_root = lambda *a: None
    backend._world_filter_root = lambda *a: None
    state = SimpleNamespace(position=torch.zeros((1, 1)))
    backend._joint_state = lambda *a, **kw: state
    backend._sync_motion_attachment = lambda *a: None
    backend._axis_hold_options = lambda *a: {}
    backend._boundary_options = lambda *a: {}
    backend._goal_tool_pose = lambda *a: object()
    native_result = object()
    calls = []
    def solve(*args, **kwargs):
        calls.append(kwargs)
        now[0] = 1.25
        if expired:
            raise TimeoutError('native planning deadline exceeded')
        return native_result
    solver = SimpleNamespace(kinematics=SimpleNamespace(joint_names=('j',), tool_frames=('tool',)),
                             plan_pose=solve, plan_cspace=solve, plan_posture=solve)
    bindings = SimpleNamespace(motion_planner_cls=object, joint_state_cls=SimpleNamespace(
        from_position=lambda *a, **kw: state))
    backend._ensure_motion = lambda *a, **kw: (bindings, solver)
    preserved = MotionPlanResult(status=PlanStatus.INFEASIBLE)
    def convert(start, result, elapsed):
        assert result is native_result
        assert elapsed == 1.25
        return preserved
    backend._motion_result = convert
    posture = SimpleNamespace(goals=(state,), free_joints=(), held_joints=(), tolerance=.01,
                              max_initial_penetration=.002) if kind == 'posture' else None
    request = SimpleNamespace(start_state=state, goal_state=state, goals=(object(),),
                              robot_root=None, collision_policy=None, posture=posture,
                              allow_boundary_collision='none', options=MotionPlanOptions(timeout_s=1.0))
    result = (backend.plan_to_pose(request) if kind == 'pose' else backend.plan_to_joints(request))
    assert calls[0]['timeout_s'] == 1.0
    if expired:
        assert result.status is PlanStatus.TIMEOUT
        assert result.trajectory is None
        assert result.planning_time_s == 1.25
    else:
        assert result is preserved


def test_alternative_bundles_share_remaining_budget(monkeypatch):
    from fastsim_plugin_mission.task.unisolver.arm.types import EndEffectorGoal, PosePlanRequest
    from fastsim_plugin_mission.task.unisolver.backends.curobo import backend as module
    from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
    from fastsim_plugin_mission.task.unisolver.core.models import JointState, Pose
    now = [0.0]
    monkeypatch.setattr(module, 'time', SimpleNamespace(perf_counter=lambda: now[0]))
    monkeypatch.setattr(module, 'resolve_pose_goals', lambda *args: None)
    pose = Pose(FrameId.world(), (0, 0, 0), (1, 0, 0, 0))
    goals = tuple(EndEffectorGoal({'left': pose, 'right': pose}) for _ in range(3))
    state = JointState(robot_id='robot', frame_id=FrameId.world(), joint_names=('j',), position=(0,))
    request = PosePlanRequest(state, goals, options=MotionPlanOptions(timeout_s=1))
    calls = []
    def child(req):
        calls.append(req.options.timeout_s)
        now[0] += .6
        return MotionPlanResult(status=PlanStatus.INFEASIBLE)
    backend = SimpleNamespace(_lock=RLock(), _profile_ee='left', tool_frames=('left', 'right'),
                              plan_to_pose=child)
    result = CuroboBackend.plan_to_pose(backend, request)
    assert calls == pytest.approx([1, .4])
    assert result.status is PlanStatus.TIMEOUT
