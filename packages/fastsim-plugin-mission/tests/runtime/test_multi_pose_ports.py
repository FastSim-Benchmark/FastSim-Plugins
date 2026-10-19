from dataclasses import replace

import pytest
from fastsim_plugin_mission_test_support.fakes import FakeSimulator, FakeSolver

from fastsim_plugin_mission.task import (
    ActionConfig,
    ActionType,
    ExecutionStatus,
    MotionExecutionCommand,
    MotionKind,
    MultiEEPoseSolveRequest,
    MultiPoseMotion,
    Ok,
    PoseConfig,
    PoseEntry,
    PoseFrame,
    PoseSource,
    PoseTarget,
    PoseTrans,
    RetryPolicy,
    SnapshotPolicy,
    TaskConfig,
    TaskExecutionEngine,
    TaskPlanningSnapshot,
    TaskPolicy,
    TaskSolverProfile,
)
from fastsim_plugin_mission.task.config.admission import admit_task
from fastsim_plugin_mission.task.runtime.cancellation import CancellationToken
from fastsim_plugin_mission.task.solver.planner import OwnedUniSolverPlanner
from fastsim_plugin_mission.task.unisolver import (
    ArmPlanningContext,
    Capability,
    CollisionWorld,
    EndEffectorGoal,
    FrameId,
    JointTrajectory,
    MotionPlanResult,
    PlanStatus,
    RobotAttachmentState,
    RobotRootState,
)
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk
from fastsim_plugin_mission.task.unisolver.core import SolverDescriptor


def _target(ee, frame=PoseFrame.WORLD):
    return PoseTarget(
        name=f"world_to_{ee}",
        pose=PoseConfig(
            source=PoseSource.INLINE,
            frame=frame,
            data=(PoseEntry(ee, (0.1 if ee == "left" else -0.1, 0.0, 0.3), (1.0, 0.0, 0.0, 0.0)),),
        ),
    )


def _motion():
    return MultiPoseMotion(
        "move", MotionKind.MULTI_POSE, "robot", {ee: _target(ee) for ee in ("left", "right")}, "default",
    )


def _task(motion=None):
    return TaskConfig(
        format_version=1,
        name="dual",
        actions=(ActionConfig("move", ActionType.CUSTOM, "robot", (_motion() if motion is None else motion,)),),
        policy=TaskPolicy(retry=RetryPolicy(max_attempts=1), snapshot=SnapshotPolicy(enabled=False)),
    )


class _Snapshots:
    def __init__(self):
        self.revisions = []

    def planning_snapshot(self, revision):
        self.revisions.append(revision)
        frame = FrameId.world()
        return Ok(TaskPlanningSnapshot(
            source_revision=revision,
            sequence=revision,
            arm_contexts={
                ("robot", "arm"): ArmPlanningContext(
                    revision,
                    CollisionWorld.empty(frame, revision=revision),
                    RobotRootState.identity("robot", frame, revision=revision),
                    RobotAttachmentState.empty("robot", revision=revision),
                ),
            },
        ))


class _Session:
    def __init__(self, *, multi=True, status=PlanStatus.SUCCESS, token=None):
        self.multi = multi
        self.status = status
        self.token = token
        self.contexts = []
        self.requests = []

    def descriptor(self, key):
        capabilities = {Capability.ARM_MOTION_PLANNING}
        if self.multi:
            capabilities.add(Capability.ARM_MULTI_EE_MOTION_PLANNING)
        return SolverOk(SolverDescriptor("dual", "1", frozenset(capabilities)))

    def apply_arm_context(self, key, context):
        self.contexts.append(context)
        return SolverOk(None)

    def plan_to_pose(self, key, request):
        self.requests.append(request)
        if self.token is not None:
            self.token.cancel()
        trajectory = None
        if self.status is PlanStatus.SUCCESS:
            trajectory = JointTrajectory(
                request.start_state.frame_id, request.start_state.joint_names,
                (request.start_state.position, (0.25, -0.25)), dt=0.1,
            )
        return SolverOk(MotionPlanResult(self.status, trajectory))


def _planner(session):
    snapshots = _Snapshots()
    planner = OwnedUniSolverPlanner(session, {"default": TaskSolverProfile("default", arm_solver_key="arm")}, snapshots)
    return planner, snapshots


@pytest.mark.parametrize("admitted", [False, True])
def test_multi_pose_submits_one_complete_bundle_and_one_command(admitted):
    session = _Session()
    planner, snapshots = _planner(session)
    simulator = FakeSimulator(resolver=lambda request: pytest.fail("must not resolve hands independently"))
    task = _task()
    if admitted:
        result = admit_task(task)
        assert isinstance(result, Ok)
        task = result.value
    result = TaskExecutionEngine(task, planner, simulator).run()
    assert isinstance(result, Ok) and result.value.status is ExecutionStatus.SUCCEEDED
    assert snapshots.revisions == [0]
    assert len(session.contexts) == len(session.requests) == len(simulator.commands) == 1
    request = session.requests[0]
    assert len(request.goals) == 1 and isinstance(request.goals[0], EndEffectorGoal)
    assert set(request.goals[0].poses) == {"left", "right"}
    assert request.start_state.joint_names == ("j1", "j2")
    command = simulator.commands[0]
    assert command.resolved_target is None and set(command.resolved_targets) == {"left", "right"}
    assert dict(command.trajectory.points[-1].joints) == {"j1": 0.25, "j2": -0.25}


@pytest.mark.parametrize("frame,trans", [(PoseFrame.EE, ()), (PoseFrame.ROBOT, ()), (
    PoseFrame.WORLD, (PoseTrans("left_to_tip", position=(0.0, 0.0, 0.0), quaternion=(1.0, 0.0, 0.0, 0.0)),),
)])
def test_dynamic_multi_pose_requires_live_capture_without_planning_or_control(frame, trans):
    motion = _motion()
    motion = replace(motion, targets={**motion.targets, "left": replace(_target("left", frame), trans=trans)})
    session = _Session()
    planner, snapshots = _planner(session)
    simulator = FakeSimulator()
    result = TaskExecutionEngine(_task(motion), planner, simulator).run()
    assert isinstance(result, Ok) and result.value.status is ExecutionStatus.FAILED
    assert result.value.actions[0].motions[0].error_code == "MULTI_EE_CAPTURE_REQUIRED"
    assert not snapshots.revisions and not session.requests and not simulator.commands


@pytest.mark.parametrize("status", [PlanStatus.INFEASIBLE, PlanStatus.ERROR])
def test_failed_bundle_never_submits_partial_motion(status):
    session = _Session(status=status)
    planner, _ = _planner(session)
    simulator = FakeSimulator()
    result = TaskExecutionEngine(_task(), planner, simulator).run()
    assert isinstance(result, Ok) and result.value.status is ExecutionStatus.FAILED
    assert len(session.requests) == 1 and not simulator.commands


def test_cancellation_after_joint_solve_prevents_submission():
    token = CancellationToken()
    session = _Session(token=token)
    planner, _ = _planner(session)
    simulator = FakeSimulator()
    result = TaskExecutionEngine(_task(), planner, simulator).run(token)
    assert isinstance(result, Ok) and result.value.status is ExecutionStatus.CANCELLED
    assert len(session.requests) == 1 and not simulator.commands


def test_legacy_solver_and_single_ee_backend_fail_explicitly():
    simulator = FakeSimulator()
    result = TaskExecutionEngine(_task(), FakeSolver(), simulator).run()
    assert isinstance(result, Ok) and result.value.status is ExecutionStatus.FAILED
    assert result.value.actions[0].motions[0].error_code == "MULTI_EE_SOLVER_PORT_REQUIRED"
    session = _Session(multi=False)
    planner, snapshots = _planner(session)
    result = TaskExecutionEngine(_task(), planner, simulator).run()
    assert isinstance(result, Ok) and result.value.status is ExecutionStatus.FAILED
    assert not snapshots.revisions and not session.requests and not simulator.commands


def test_multi_pose_ports_freeze_exact_target_inventory():
    motion = _motion()
    state = FakeSimulator().state
    values = {ee: target.pose.data[0] for ee, target in motion.targets.items()}
    request = MultiEEPoseSolveRequest("robot", "arm", motion, "default", values, state)
    values.pop("left")
    assert set(request.targets) == {"left", "right"}
    with pytest.raises(TypeError):
        request.targets["left"] = request.targets["right"]
    with pytest.raises(ValueError, match="exactly match"):
        replace(request, targets=values)
    with pytest.raises(ValueError, match="resolved_targets"):
        MotionExecutionCommand(motion, FakeSolver._trajectory({"j1": 0.0}), state.revision)
