from __future__ import annotations

from typing import TYPE_CHECKING, Protocol, runtime_checkable

from fastsim_plugin_mission.task.unisolver.arm.context import ArmPlanningContext
from fastsim_plugin_mission.task.unisolver.arm.joint_holds import JointHoldLayout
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

if TYPE_CHECKING:
    from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
        CuroboAlignmentFacts,
        SimulationAlignmentFacts,
    )
    from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
        RobotAlignmentSource,
    )


@runtime_checkable
class ArmPlanningContextConsumer(Protocol):
    @property
    def arm_planning_context(self) -> ArmPlanningContext | None: ...

    def apply_arm_planning_context(
        self,
        context: ArmPlanningContext,
    ) -> Result[None, ArmContextError]: ...


@runtime_checkable
class ArmAlignmentDiagnosticsProvider(Protocol):
    """Optional loaded-model and loaded-collision facts exposed through UniSolver.

    Obstacle projections returned by ``capture_alignment_facts`` describe the
    collision checker's active loaded snapshot, not the backend's scene input.
    """

    @property
    def robot_alignment_source(self) -> RobotAlignmentSource: ...

    def capture_alignment_facts(
        self,
        request: FkRequest,
        simulation: SimulationAlignmentFacts,
    ) -> CuroboAlignmentFacts: ...


@runtime_checkable
class ArmJointHoldLayoutProvider(Protocol):
    """Physical hold coverage and its projection to a reduced numerical model."""

    @property
    def joint_hold_layout(self) -> JointHoldLayout: ...


@runtime_checkable
class ArmLockedJointStateProvider(Protocol):
    """Complete physical held-joint positions, including reduced-model omissions."""

    @property
    def locked_joint_positions(self) -> tuple[tuple[str, float], ...]: ...


@runtime_checkable
class ArmLockedJointStateConsumer(Protocol):
    """Optional runtime update seam for backend fixed-kinematics state."""

    def apply_locked_joint_positions(
        self,
        positions: tuple[tuple[str, float], ...],
    ) -> bool: ...


@runtime_checkable
class ArmJointLayoutProvider(Protocol):
    """Optional ordered active-joint layout published by an arm backend."""

    @property
    def joint_names(self) -> tuple[str, ...]: ...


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
