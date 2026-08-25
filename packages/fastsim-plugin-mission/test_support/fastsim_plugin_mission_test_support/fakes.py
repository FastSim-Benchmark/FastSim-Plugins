"""Reusable Mission test doubles."""

from __future__ import annotations

from collections import deque
from collections.abc import Callable, Iterable
from dataclasses import replace

from fastsim_plugin_mission.task.motions import NavigationMotion
from fastsim_plugin_mission.task.ports import (
    EEPoseSolveRequest,
    JointSolveRequest,
    MotionExecutionCommand,
    MotionHandle,
    MotionResult,
    MotionStatus,
    PoseResolutionRequest,
    RetryHint,
    SimulatorState,
    SnapshotHandle,
    SolveResult,
    SolverPort,
    TimedTrajectory,
    TimedTrajectoryPoint,
)
from fastsim_plugin_mission.task.pose import PoseEntry, PoseFrame


class FakeSolver(SolverPort):
    def __init__(
        self,
        *,
        joint_results: Iterable[SolveResult] = (),
        ee_results: Iterable[SolveResult] = (),
        supported_virtual_joints: frozenset[str] = frozenset(
            {"base_x", "base_y", "base_yaw"}
        ),
    ) -> None:
        self.joint_results = deque(joint_results)
        self.ee_results = deque(ee_results)
        self.supported_virtual_joints = supported_virtual_joints
        self.joint_requests: list[JointSolveRequest] = []
        self.ee_requests: list[EEPoseSolveRequest] = []

    @staticmethod
    def _trajectory(joints: dict[str, float]) -> TimedTrajectory:
        return TimedTrajectory(
            points=(TimedTrajectoryPoint(time_from_start=1.0, joints=joints),)
        )

    def solve_joint(self, request: JointSolveRequest) -> SolveResult:
        self.joint_requests.append(request)
        if isinstance(request.motion, NavigationMotion) and not set(
            request.joint_targets
        ).issubset(self.supported_virtual_joints):
            return SolveResult.unsupported("virtual base joints are unavailable")
        if self.joint_results:
            return self.joint_results.popleft()
        return SolveResult.succeeded(self._trajectory(dict(request.joint_targets)))

    def solve_ee_pose(self, request: EEPoseSolveRequest) -> SolveResult:
        self.ee_requests.append(request)
        if self.ee_results:
            return self.ee_results.popleft()
        return SolveResult.succeeded(self._trajectory({"planned_joint": 0.0}))


class FakeSimulator:
    def __init__(
        self,
        *,
        state: SimulatorState | None = None,
        results: Iterable[MotionResult] = (),
        resolver: Callable[[PoseResolutionRequest], PoseEntry] | None = None,
    ) -> None:
        self.state = state or SimulatorState(
            revision=0,
            arm_joint_names={("robot", "arm"): ("j1", "j2")},
            joint_positions={("robot", "arm"): {"j1": 0.0, "j2": 0.0}},
        )
        self.results = deque(results)
        self.resolver = resolver
        self.commands: list[MotionExecutionCommand] = []
        self.cancelled: list[MotionHandle] = []
        self.restored: list[SnapshotHandle] = []
        self.created_snapshots: list[SnapshotHandle] = []
        self._pending: dict[str, MotionResult] = {}
        self._snapshots: dict[str, SimulatorState] = {}
        self._next_motion = 1
        self._next_snapshot = 1

    def read_state(self) -> SimulatorState:
        return self.state

    def resolve_pose(self, request: PoseResolutionRequest) -> PoseEntry:
        if self.resolver is not None:
            return self.resolver(request)
        if request.pose.frame is not PoseFrame.WORLD:
            raise RuntimeError("fake resolver required for dynamic frames")
        return request.candidate

    def submit_motion(self, command: MotionExecutionCommand) -> MotionHandle:
        handle = MotionHandle(id=f"motion-{self._next_motion}")
        self._next_motion += 1
        self.commands.append(command)
        if self.results:
            result = self.results.popleft()
        else:
            revision = self.state.revision
            next_revision = revision + 1 if isinstance(revision, int) else f"{revision}:1"
            result = MotionResult.succeeded(next_revision)
        self._pending[handle.id] = result
        return handle

    def wait_motion(
        self, handle: MotionHandle, timeout: float | None = None
    ) -> MotionResult:
        if handle.id not in self._pending:
            raise KeyError(handle.id)
        result = self._pending.pop(handle.id)
        self.state = replace(self.state, revision=result.state_revision)
        return result

    def cancel_motion(self, handle: MotionHandle) -> None:
        self.cancelled.append(handle)
        if handle.id in self._pending:
            self._pending[handle.id] = MotionResult(
                status=MotionStatus.CANCELLED,
                error_code="CANCELLED",
                message="cancelled by test",
                retry_hint=RetryHint.DO_NOT_RETRY,
                state_revision=self.state.revision,
            )

    def create_snapshot(self) -> SnapshotHandle:
        handle = SnapshotHandle(
            id=f"snapshot-{self._next_snapshot}",
            state_revision=self.state.revision,
        )
        self._next_snapshot += 1
        self._snapshots[handle.id] = self.state
        self.created_snapshots.append(handle)
        return handle

    def restore_snapshot(self, snapshot: SnapshotHandle) -> SimulatorState:
        captured = self._snapshots[snapshot.id]
        revision = self.state.revision
        next_revision = revision + 1 if isinstance(revision, int) else f"{revision}:restore"
        self.state = replace(captured, revision=next_revision)
        self.restored.append(snapshot)
        return self.state
