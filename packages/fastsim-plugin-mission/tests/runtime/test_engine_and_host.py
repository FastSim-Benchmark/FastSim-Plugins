from __future__ import annotations

from threading import Event

import pytest
from fastsim_plugin_mission_test_support.fakes import FakeSimulator, FakeSolver

from fastsim_plugin_mission.task import Err, Ok
from fastsim_plugin_mission.task.actions import validate_task
from fastsim_plugin_mission.task.config import (
    ActionConfig,
    ActionType,
    RetryPolicy,
    SnapshotPolicy,
    TaskConfig,
    TaskPolicy,
)
from fastsim_plugin_mission.task.motions import (
    JointMotion,
    MotionKind,
    NavigationMotion,
    NavigationPose,
    PoseMotion,
)
from fastsim_plugin_mission.task.ports import (
    MotionResult,
    MotionStatus,
    PhysicalTrajectoryProvenance,
    RetryHint,
    SolveResult,
    TimedTrajectory,
    TimedTrajectoryPoint,
)
from fastsim_plugin_mission.task.pose import (
    PoseConfig,
    PoseEntry,
    PoseFrame,
    PoseSource,
    PoseTarget,
    PoseTrans,
)
from fastsim_plugin_mission.task.runtime import (
    EngineState,
    ExecutionStatus,
    FailureOrigin,
    HostState,
    TaskExecutionEngine,
    TaskExecutionHost,
    TraceEventKind,
)

NO_SNAPSHOT_POLICY = TaskPolicy(
    retry=RetryPolicy(max_attempts=1),
    snapshot=SnapshotPolicy(enabled=False),
)


def pose(*candidate_names: str) -> PoseConfig:
    return PoseConfig(
        source=PoseSource.INLINE,
        frame=PoseFrame.WORLD,
        data=tuple(
            PoseEntry(
                name=name,
                position=(float(index), 0.0, 0.0),
                quaternion=(1.0, 0.0, 0.0, 0.0),
            )
            for index, name in enumerate(candidate_names)
        ),
    )


def c(name: str, *candidates: str) -> PoseMotion:
    return PoseMotion(
        name=name,
        kind=MotionKind.POSE,
        robot="robot",
        target=PoseTarget(
            name="world_to_ee",
            pose=pose(*(candidates or ("candidate",)),),
        ),
        solver_profile="default", ee="arm"
    )


def e(name: str) -> JointMotion:
    return JointMotion(
        name=name,
        kind=MotionKind.JOINTS,
        robot="robot",
        joints={"finger": 0.0},
    )


def task_with_all_motion_kinds() -> TaskConfig:
    return TaskConfig(
        format_version=1,
        name="all_motion_kinds",
        actions=(
            ActionConfig(
                name="move_action",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(c("move"),),
            ),
            ActionConfig(
                name="navigate_action",
                type=ActionType.NAVIGATE,
                robot="robot",
                motion_list=(
                    NavigationMotion(
                        name="navigate",
                        kind=MotionKind.NAVIGATION,
                        pose=NavigationPose(x=1.0, y=2.0, yaw=0.5),
                        solver_profile="default", robot="robot"
                    ),
                ),
            ),
            ActionConfig(
                name="joint_action",
                type=ActionType.MOVE_TO_JOINT_STATE,
                robot="robot",
                motion_list=(
                    JointMotion(
                        name="move",
                        kind=MotionKind.JOINTS,
                        robot="robot",
                        joints={"j1": 0.5, "j2": -0.5},
                        solver_profile="default",
                    ),
                ),
            ),
            ActionConfig(
                name="grasp_action",
                type=ActionType.GRASP,
                robot="robot",
                motion_list=(e("close"),),
            ),
        ),
        policy=NO_SNAPSHOT_POLICY,
    )


def trajectory() -> TimedTrajectory:
    return TimedTrajectory(
        points=(TimedTrajectoryPoint(time_from_start=1.0, joints={"j1": 0.0}),)
    )


def projected_trajectory() -> TimedTrajectory:
    return TimedTrajectory(
        points=(TimedTrajectoryPoint(time_from_start=1.0, joints={"j1": 0.0}),),
        provenance=PhysicalTrajectoryProvenance(
            request_id="request-1",
            robot_instance_id="robot",
            observation_id=1,
            generation=0,
            world_revision=0,
            simulation_epoch=0,
            timestamp_s=0.0,
            controller_epoch=0,
            planning_sequence=0,
            planning_environment_digest="a" * 64,
            model_id="physical-model",
            model_revision=0,
            model_sha256="b" * 64,
            projection_digest="c" * 64,
            solver_model_id="solver-model",
            solver_model_sha256="d" * 64,
            solver_input_digest="e" * 64,
            restore_context_digest="f" * 64,
            reference_link="base_link",
            carrier_joint_ids=("base_x", "base_y", "base_yaw"),
            captured_carrier_position=(1.0, 2.0, 3.0),
            world_frame="world",
            native_root_position=(0.0, 0.0, 0.0),
            native_root_quaternion=(1.0, 0.0, 0.0, 0.0),
        ),
    )


class MalformedProjectedAdmissionSimulator(FakeSimulator):
    def __init__(self, admission_result: object) -> None:
        super().__init__()
        self.admission_result = admission_result

    def submit_projected_motion(self, _command: object) -> object:
        return self.admission_result


def test_generic_engine_executes_all_motion_kinds_in_order() -> None:
    task = task_with_all_motion_kinds()
    validate_task(task)
    solver = FakeSolver()
    simulator = FakeSimulator()
    engine = TaskExecutionEngine(task, solver, simulator)

    result = engine.run()
    assert isinstance(result, Ok)
    result = result.value

    assert result.status is ExecutionStatus.SUCCEEDED
    assert engine.state is EngineState.SUCCEEDED
    assert [command.motion.name for command in simulator.commands] == [
        "move",
        "navigate",
        "move",
        "close",
    ]
    assert [command.state_revision for command in simulator.commands] == [0, 1, 2, 3]
    assert len(solver.ee_requests) == 1
    assert len(solver.joint_requests) == 2
    assert solver.ee_requests[0].solver_profile == "default"
    assert [request.solver_profile for request in solver.joint_requests] == [
        "default",
        "default",
    ]
    assert dict(solver.joint_requests[0].joint_targets) == {
        "base_x": 1.0,
        "base_y": 2.0,
        "base_yaw": 0.5,
    }
    assert simulator.commands[-1].trajectory is None
    assert all(action.status is ExecutionStatus.SUCCEEDED for action in result.actions)
    assert result.trace[0].kind is TraceEventKind.TASK_STARTED
    assert result.trace[-1].kind is TraceEventKind.TASK_SUCCEEDED


def test_solver_free_pose_submits_resolved_target_directly() -> None:
    motion = PoseMotion(
        name="move",
        kind=MotionKind.POSE,
        robot="robot",
        target=PoseTarget(name="world_to_ee", pose=pose("direct")), ee="arm"
    )
    task = TaskConfig(
        format_version=1,
        name="direct_pose",
        actions=(
            ActionConfig(
                name="move_action",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(motion,),
            ),
        ),
        policy=NO_SNAPSHOT_POLICY,
    )
    simulator = FakeSimulator()

    result = TaskExecutionEngine(task, None, simulator).run()

    assert isinstance(result, Ok)
    assert result.value.succeeded
    assert simulator.commands[0].trajectory is None
    assert simulator.commands[0].resolved_target is not None
    assert simulator.commands[0].resolved_target.name == "direct"


def test_retained_sync_runtime_rejects_nonempty_target_chain_without_capture() -> None:
    motion = PoseMotion(
        name="move",
        kind=MotionKind.POSE,
        robot="robot",
        target=PoseTarget(
            name="world_to_object",
            pose=pose("direct"),
            trans=(
                PoseTrans(
                    "object_to_ee",
                    position=(0.1, 0.0, 0.0),
                    quaternion=(1.0, 0.0, 0.0, 0.0),
                ),
            ),
        ), ee="arm"
    )
    task = TaskConfig(
        format_version=1,
        name="target_chain_requires_capture",
        actions=(
            ActionConfig(
                name="move_action",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(motion,),
            ),
        ),
        policy=NO_SNAPSHOT_POLICY,
    )

    result = TaskExecutionEngine(task, None, FakeSimulator()).run()

    assert isinstance(result, Ok)
    record = result.value.actions[0].motions[0]
    assert record.status is ExecutionStatus.FAILED
    assert record.error_code == "POSE_TARGET_TRANS_UNSUPPORTED"
    assert record.failure_origin is FailureOrigin.CONFIGURATION


def test_solver_free_navigation_submits_without_joint_solve() -> None:
    motion = NavigationMotion(
        name="navigate",
        kind=MotionKind.NAVIGATION,
        pose=NavigationPose(x=1.0, y=2.0, yaw=0.5), robot="robot"
    )
    task = TaskConfig(
        format_version=1,
        name="direct_navigation",
        actions=(
            ActionConfig(
                name="navigate_action",
                type=ActionType.NAVIGATE,
                robot="robot",
                motion_list=(motion,),
            ),
        ),
        policy=NO_SNAPSHOT_POLICY,
    )
    simulator = FakeSimulator()

    result = TaskExecutionEngine(task, None, simulator).run()

    assert isinstance(result, Ok)
    assert result.value.succeeded
    assert simulator.commands[0].trajectory is None
    assert [event.sequence for event in result.value.trace] == list(
        range(1, len(result.value.trace) + 1)
    )


def test_selected_solver_profile_requires_solver_port() -> None:
    task = TaskConfig(
        format_version=1,
        name="missing_solver_port",
        actions=(
            ActionConfig(
                name="move_action",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(c("move"),),
            ),
        ),
        policy=NO_SNAPSHOT_POLICY,
    )
    simulator = FakeSimulator()

    result = TaskExecutionEngine(task, None, simulator).run()

    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.FAILED
    assert result.value.error_code == "SOLVER_PORT_REQUIRED"
    assert simulator.commands == []


@pytest.mark.parametrize("admission_result", (Err(object()), Ok(object())))
def test_projected_admission_rejects_malformed_result_payloads(
    admission_result: object,
) -> None:
    source = task_with_all_motion_kinds()
    task = TaskConfig(
        format_version=1,
        name="malformed_projected_admission",
        actions=(source.actions[2],),
        policy=NO_SNAPSHOT_POLICY,
    )
    simulator = MalformedProjectedAdmissionSimulator(admission_result)
    solver = FakeSolver(
        joint_results=(SolveResult.succeeded(projected_trajectory()),),
    )

    result = TaskExecutionEngine(task, solver, simulator).run()

    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.FAILED
    assert result.value.error_code == "PROJECTED_MOTION_ADMISSION_INVALID"
    assert simulator.commands == []


def test_action_fails_as_soon_as_any_motion_report_fails() -> None:
    click = TaskConfig(
        format_version=1,
        name="click_failure",
        actions=(
            ActionConfig(
                name="click_action",
                type=ActionType.CLICK,
                robot="robot",
                motion_list=(e("prepare"), c("approach"), c("press"), c("retreat")),
            ),
        ),
        policy=NO_SNAPSHOT_POLICY,
    )
    simulator = FakeSimulator(
        results=(
            MotionResult.succeeded(1),
            MotionResult(
                status=MotionStatus.FAILED,
                error_code="COLLISION",
                message="approach collided",
                retry_hint=RetryHint.RETRY,
                state_revision=2,
            ),
        )
    )
    result = TaskExecutionEngine(click, FakeSolver(), simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.status is ExecutionStatus.FAILED
    assert result.error_code == "COLLISION"
    assert [command.motion.name for command in simulator.commands] == [
        "prepare",
        "approach",
    ]
    assert result.actions[0].motions[-1].message == "approach collided"


def test_no_solution_tries_next_pose_candidate_without_simulator_restore() -> None:
    move = TaskConfig(
        format_version=1,
        name="candidate_fallback",
        actions=(
            ActionConfig(
                name="move_action",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(c("move", "candidate_a", "candidate_b"),),
            ),
        ),
        policy=NO_SNAPSHOT_POLICY,
    )
    solver = FakeSolver(
        ee_results=(SolveResult.no_solution("first misses"), SolveResult.succeeded(trajectory()))
    )
    simulator = FakeSimulator()
    result = TaskExecutionEngine(move, solver, simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.succeeded
    assert [request.target.name for request in solver.ee_requests] == [
        "candidate_a",
        "candidate_b",
    ]
    assert len(simulator.commands) == 1
    assert simulator.restored == []
    assert result.actions[0].motions[0].candidate_name == "candidate_b"
    assert any(
        event.kind is TraceEventKind.SOLVER_CANDIDATE_REJECTED
        for event in result.trace
    )


def test_navigate_missing_virtual_joint_capability_fails_before_submission() -> None:
    task = task_with_all_motion_kinds()
    navigate_only = TaskConfig(
        format_version=1,
        name="unsupported_nav",
        actions=(task.actions[1],),
        policy=NO_SNAPSHOT_POLICY,
    )
    solver = FakeSolver(supported_virtual_joints=frozenset())
    simulator = FakeSimulator()
    result = TaskExecutionEngine(navigate_only, solver, simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.status is ExecutionStatus.FAILED
    assert result.error_code == "UNSUPPORTED"
    assert simulator.commands == []


def test_capability_preflight_rejects_unknown_move_joint_target() -> None:
    task = TaskConfig(
        format_version=1,
        name="unknown_joint",
        actions=(
            ActionConfig(
                name="joint_action",
                type=ActionType.MOVE_TO_JOINT_STATE,
                robot="robot",
                motion_list=(
                    JointMotion(
                        name="move",
                        kind=MotionKind.JOINTS,
                        robot="robot",
                        joints={"unknown_joint": 0.0},
                    ),
                ),
            ),
        ),
        policy=NO_SNAPSHOT_POLICY,
    )
    simulator = FakeSimulator()
    result = TaskExecutionEngine(task, FakeSolver(), simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.status is ExecutionStatus.FAILED
    assert result.error_code == "CONFIGURATION_ERROR"
    assert "no captured control group covering ['unknown_joint']" in result.message
    assert simulator.commands == []


class PollUntilCancelledSimulator(FakeSimulator):
    def __init__(self) -> None:
        super().__init__()
        self.submitted = Event()

    def submit_motion(self, command):
        handle = super().submit_motion(command)
        self.submitted.set()
        return handle

    def wait_motion(self, handle, timeout=None):
        if not self.cancelled:
            raise TimeoutError("still running")
        return super().wait_motion(handle, timeout)


def test_host_cancels_active_simulator_motion_and_joins_worker() -> None:
    task = TaskConfig(
        format_version=1,
        name="cancel_active",
        actions=(
            ActionConfig(
                name="move_action",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(c("move"),),
            ),
        ),
        policy=NO_SNAPSHOT_POLICY,
    )
    simulator = PollUntilCancelledSimulator()
    started = TaskExecutionHost(
        TaskExecutionEngine(task, FakeSolver(), simulator, wait_poll_seconds=0.001)
    ).start()
    assert isinstance(started, Ok)
    host = started.value
    assert simulator.submitted.wait(1.0)
    host.cancel()
    waited = host.wait(1.0)
    assert isinstance(waited, Ok)
    result = waited.value
    assert result.status is ExecutionStatus.CANCELLED
    assert host.state is HostState.CANCELLED
    assert not host.is_alive
    assert len(simulator.cancelled) == 1
    assert any(
        event.kind is TraceEventKind.MOTION_CANCEL_REQUESTED for event in result.trace
    )


def test_host_can_be_cancelled_before_start_and_started_only_once() -> None:
    simulator = FakeSimulator()
    engine = TaskExecutionEngine(task_with_all_motion_kinds(), FakeSolver(), simulator)
    host = TaskExecutionHost(engine)
    host.cancel()
    started = host.start()
    assert isinstance(started, Ok)
    started_again = host.start()
    assert isinstance(started_again, Err)
    assert started_again.error.code == "HOST_ALREADY_STARTED"
    waited = host.wait(1.0)
    assert isinstance(waited, Ok)
    result = waited.value
    assert result.status is ExecutionStatus.CANCELLED
    assert simulator.commands == []


def test_engine_is_single_use() -> None:
    engine = TaskExecutionEngine(
        task_with_all_motion_kinds(), FakeSolver(), FakeSimulator()
    )
    first = engine.run()
    assert isinstance(first, Ok)
    assert first.value.succeeded
    second = engine.run()
    assert isinstance(second, Err)
    assert second.error.code == "ENGINE_ALREADY_RUN"
