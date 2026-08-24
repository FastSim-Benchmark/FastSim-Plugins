from __future__ import annotations

from typing import Protocol, runtime_checkable

from fastsim_plugin_mission.task.unisolver.arm.context import ArmPlanningContext
from fastsim_plugin_mission.task.unisolver.arm.types import (
    ArmMpcStartRequest,
    ArmMpcStepRequest,
    ArmMpcStepResult,
    BatchIkRequest,
    BatchIkResult,
    FkRequest,
    FkResult,
    IkRequest,
    IkResult,
    JointPlanRequest,
    MotionPlanResult,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.core.attachments import ArmContextError
from fastsim_plugin_mission.task.unisolver.core.models import JointState, Pose, RobotRootState
from fastsim_plugin_mission.task.unisolver.core.result import Result


@runtime_checkable
class ArmPlanningContextConsumer(Protocol):
    @property
    def arm_planning_context(self) -> ArmPlanningContext | None: ...

    def apply_arm_planning_context(
        self,
        context: ArmPlanningContext,
    ) -> Result[None, ArmContextError]: ...


@runtime_checkable
class ArmKinematics(Protocol):
    def solve_ik(self, request: IkRequest) -> IkResult: ...

    def solve_batch_ik(self, request: BatchIkRequest) -> BatchIkResult: ...

    def solve_fk(self, request: FkRequest) -> FkResult: ...


@runtime_checkable
class ArmMotionPlanning(Protocol):
    def plan_to_pose(self, request: PosePlanRequest) -> MotionPlanResult: ...

    def plan_to_joints(self, request: JointPlanRequest) -> MotionPlanResult: ...


@runtime_checkable
class ArmMpcSession(Protocol):
    @property
    def waypoints(self) -> tuple[Pose, ...]: ...

    @property
    def current_waypoint_index(self) -> int: ...

    def advance(
        self,
        current_state: JointState,
        target_index: int | None = None,
        robot_root: RobotRootState | None = None,
    ) -> None: ...

    def step(self, request: ArmMpcStepRequest) -> ArmMpcStepResult: ...

    def close(self) -> None: ...


@runtime_checkable
class ArmRealtimeMpc(Protocol):
    def start_arm_mpc(self, request: ArmMpcStartRequest) -> ArmMpcSession: ...
