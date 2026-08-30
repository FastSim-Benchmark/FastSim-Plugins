from __future__ import annotations

from fastsim_plugin_mission_test_support.fakes import FakeSimulator, FakeSolver

from fastsim_plugin_mission.task import Ok
from fastsim_plugin_mission.task.config import (
    ActionConfig,
    ActionType,
    RetryPolicy,
    SnapshotPolicy,
    TaskConfig,
    TaskPolicy,
)
from fastsim_plugin_mission.task.motions import (
    AttachmentConfig,
    AttachmentOperation,
    JointMotion,
    MotionKind,
    PoseMotion,
)
from fastsim_plugin_mission.task.ports import (
    MotionResult,
    MotionStatus,
    RetryHint,
    SolveResult,
    TimedTrajectory,
    TimedTrajectoryPoint,
)
from fastsim_plugin_mission.task.pose import PoseConfig, PoseEntry, PoseFrame, PoseSource
from fastsim_plugin_mission.task.runtime import (
    ExecutionStatus,
    FailureOrigin,
    TaskExecutionEngine,
    TraceEventKind,
    execution_result_to_dict,
)


def retry_policy(max_attempts: int = 2) -> TaskPolicy:
    return TaskPolicy(
        retry=RetryPolicy(max_attempts=max_attempts),
        snapshot=SnapshotPolicy(enabled=True),
    )


def pose(*names: str) -> PoseConfig:
    return PoseConfig(
        source=PoseSource.INLINE,
        frame=PoseFrame.WORLD,
        data=tuple(
            PoseEntry(
                name=name,
                position=(float(index), 0.0, 0.0),
                quaternion=(1.0, 0.0, 0.0, 0.0),
            )
            for index, name in enumerate(names)
        ),
    )


def c(name: str, *names: str) -> PoseMotion:
    return PoseMotion(
        name=name,
        kind=MotionKind.POSE,
        arm="arm",
        pose=pose(*(names or ("candidate",))),
        solver_profile="default",
    )


def e(name: str) -> JointMotion:
    return JointMotion(
        name=name,
        kind=MotionKind.JOINTS,
        arm="arm",
        joints={"finger": 0.0},
    )


def failed_result(
    revision: int,
    *,
    retry_hint: RetryHint = RetryHint.RETRY,
    code: str = "TRANSIENT",
) -> MotionResult:
    return MotionResult(
        status=MotionStatus.FAILED,
        error_code=code,
        message=f"failure at revision {revision}",
        retry_hint=retry_hint,
        state_revision=revision,
    )


def trajectory(value: float) -> TimedTrajectory:
    return TimedTrajectory(
        points=(TimedTrajectoryPoint(time_from_start=1.0, joints={"j1": value}),)
    )


def test_default_policy_snapshots_once_before_each_successful_action() -> None:
    task = TaskConfig(
        format_version=1,
        name="snapshot_defaults",
        actions=(
            ActionConfig(
                name="move_a",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(c("move"),),
            ),
            ActionConfig(
                name="move_b",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(c("move"),),
            ),
        ),
    )
    simulator = FakeSimulator()
    result = TaskExecutionEngine(task, FakeSolver(), simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.succeeded
    assert len(simulator.created_snapshots) == 2
    assert simulator.restored == []
    snapshot_events = [
        event for event in result.trace if event.kind is TraceEventKind.SNAPSHOT_CREATED
    ]
    assert [event.action_name for event in snapshot_events] == ["move_a", "move_b"]
    assert [event.checkpoint_id for event in snapshot_events] == [
        "snapshot-1",
        "snapshot-2",
    ]


def test_retryable_simulator_failure_restores_and_restarts_action_first_motion() -> None:
    task = TaskConfig(
        format_version=1,
        name="retry_click",
        actions=(
            ActionConfig(
                name="click_action",
                type=ActionType.CLICK,
                robot="robot",
                motion_list=(e("prepare"), c("approach"), c("press"), c("retreat")),
            ),
        ),
        policy=retry_policy(2),
    )
    simulator = FakeSimulator(
        results=(
            MotionResult.succeeded(1),
            failed_result(2),
            MotionResult.succeeded(4),
            MotionResult.succeeded(5),
            MotionResult.succeeded(6),
            MotionResult.succeeded(7),
        )
    )
    result = TaskExecutionEngine(task, FakeSolver(), simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.succeeded
    assert result.actions[0].attempts == 2
    assert [command.motion.name for command in simulator.commands] == [
        "prepare",
        "approach",
        "prepare",
        "approach",
        "press",
        "retreat",
    ]
    assert [command.state_revision for command in simulator.commands] == [0, 1, 3, 4, 5, 6]
    assert len(simulator.created_snapshots) == 1
    assert len(simulator.restored) == 1
    assert [record.attempt for record in result.actions[0].motions] == [1, 1, 2, 2, 2, 2]
    recovery_events = [
        event
        for event in result.trace
        if event.kind
        in {TraceEventKind.SNAPSHOT_CREATED, TraceEventKind.SNAPSHOT_RESTORED}
    ]
    assert [event.checkpoint_id for event in recovery_events] == [
        "snapshot-1",
        "snapshot-1",
    ]
    encoded_trace = execution_result_to_dict(result)["trace"]
    assert isinstance(encoded_trace, list)
    assert [
        event["checkpoint_id"]
        for event in encoded_trace
        if event["kind"] in {"snapshot_created", "snapshot_restored"}
    ] == ["snapshot-1", "snapshot-1"]
    assert any(event.kind is TraceEventKind.RETRY_STARTED for event in result.trace)


def test_retry_clears_resolved_pose_candidate_and_trajectory() -> None:
    task = TaskConfig(
        format_version=1,
        name="replan_after_restore",
        actions=(
            ActionConfig(
                name="move_action",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(c("move"),),
            ),
        ),
        policy=retry_policy(2),
    )
    resolved_revisions: list[int] = []

    def resolve(request):
        resolved_revisions.append(request.state_revision)
        return PoseEntry(
            name=request.candidate.name,
            position=(float(request.state_revision), 0.0, 0.0),
            quaternion=request.candidate.quaternion,
        )

    solver = FakeSolver(
        ee_results=(
            SolveResult.succeeded(trajectory(1.0)),
            SolveResult.succeeded(trajectory(2.0)),
        )
    )
    simulator = FakeSimulator(
        results=(failed_result(1), MotionResult.succeeded(3)),
        resolver=resolve,
    )
    result = TaskExecutionEngine(task, solver, simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.succeeded
    assert resolved_revisions == [0, 2]
    assert [request.state.revision for request in solver.ee_requests] == [0, 2]
    assert [request.target.position[0] for request in solver.ee_requests] == [0.0, 2.0]
    assert simulator.commands[0].trajectory is not simulator.commands[1].trajectory
    assert [command.state_revision for command in simulator.commands] == [0, 2]


def test_non_retryable_simulator_failure_does_not_restore() -> None:
    task = TaskConfig(
        format_version=1,
        name="fatal",
        actions=(
            ActionConfig(
                name="move_action",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(c("move"),),
            ),
        ),
        policy=retry_policy(3),
    )
    simulator = FakeSimulator(
        results=(failed_result(1, retry_hint=RetryHint.DO_NOT_RETRY, code="FATAL"),)
    )
    result = TaskExecutionEngine(task, FakeSolver(), simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.status is ExecutionStatus.FAILED
    assert result.actions[0].attempts == 1
    assert result.actions[0].motions[-1].failure_origin is FailureOrigin.SIMULATOR
    assert result.actions[0].motions[-1].retry_hint is RetryHint.DO_NOT_RETRY
    assert simulator.restored == []


def test_retry_budget_is_bounded() -> None:
    task = TaskConfig(
        format_version=1,
        name="bounded_retry",
        actions=(
            ActionConfig(
                name="move_action",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(c("move"),),
            ),
        ),
        policy=retry_policy(2),
    )
    simulator = FakeSimulator(results=(failed_result(1), failed_result(3)))
    result = TaskExecutionEngine(task, FakeSolver(), simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.status is ExecutionStatus.FAILED
    assert result.actions[0].attempts == 2
    assert len(simulator.commands) == 2
    assert len(simulator.restored) == 1


def test_solver_no_solution_uses_candidates_without_restore_or_action_retry() -> None:
    task = TaskConfig(
        format_version=1,
        name="solver_fallback_only",
        actions=(
            ActionConfig(
                name="move_action",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(c("move", "a", "b"),),
            ),
        ),
        policy=retry_policy(3),
    )
    solver = FakeSolver(
        ee_results=(SolveResult.no_solution("a"), SolveResult.no_solution("b"))
    )
    simulator = FakeSimulator()
    result = TaskExecutionEngine(task, solver, simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.status is ExecutionStatus.FAILED
    assert result.actions[0].attempts == 1
    assert result.error_code == "NO_SOLUTION"
    assert simulator.commands == []
    assert simulator.restored == []
    assert len(simulator.created_snapshots) == 1


def test_attachment_tail_failure_is_a_motion_failure_and_retries_whole_action() -> None:
    open_motion = JointMotion(
        name="open",
        kind=MotionKind.JOINTS,
        arm="arm",
        joints={"finger": 0.04},
        attachment=AttachmentConfig(
            operation=AttachmentOperation.DETACH,
            object="object",
        ),
    )
    task = TaskConfig(
        format_version=1,
        name="retry_detach",
        actions=(
            ActionConfig(
                name="release_action",
                type=ActionType.RELEASE,
                robot="robot",
                motion_list=(open_motion,),
            ),
        ),
        policy=retry_policy(2),
    )
    simulator = FakeSimulator(
        results=(failed_result(1, code="ATTACHMENT_FAILED"), MotionResult.succeeded(3))
    )
    result = TaskExecutionEngine(task, FakeSolver(), simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.succeeded
    assert result.actions[0].attempts == 2
    assert [command.motion for command in simulator.commands] == [open_motion, open_motion]
    assert len(simulator.restored) == 1


class RestoreFailureSimulator(FakeSimulator):
    def restore_snapshot(self, snapshot):
        raise RuntimeError("restore transport lost")


def test_restore_failure_stops_without_executing_another_attempt() -> None:
    task = TaskConfig(
        format_version=1,
        name="restore_failure",
        actions=(
            ActionConfig(
                name="move_action",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(c("move"),),
            ),
        ),
        policy=retry_policy(2),
    )
    simulator = RestoreFailureSimulator(results=(failed_result(1),))
    result = TaskExecutionEngine(task, FakeSolver(), simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.status is ExecutionStatus.FAILED
    assert result.error_code == "SNAPSHOT_RESTORE_FAILED"
    assert len(simulator.commands) == 1
