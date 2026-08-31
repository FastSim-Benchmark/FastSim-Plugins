"""Project-owned observation, motion-intent, and execution values."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import StrEnum
from typing import Protocol, TypeAlias

from fastsim_plugin_mission.runtime.errors import (
    ControlEncodingError,
    ControlEncodingErrorCode,
    RuntimeServiceError,
)
from fastsim_plugin_mission.runtime.geometry import GeometryAdapterPort, GeometryPlanningSnapshot
from fastsim_plugin_mission.runtime.plan import FrozenBehaviourPlan, ResolvedBinding
from fastsim_plugin_mission.task.config.enums import ActionType
from fastsim_plugin_mission.task.config.models import ActionConfig
from fastsim_plugin_mission.task.motions.models import (
    AttachmentOperation,
    FluidMotion,
    JointMotion,
    MotionConfig,
    NavigationMotion,
    PoseMotion,
)
from fastsim_plugin_mission.task.ports.models import (
    EEPoseSolveRequest,
    JointSolveRequest,
    MotionExecutionCommand,
    PoseResolutionRequest,
    RetryHint,
    SimulatorState,
    SolveResult,
    StateRevision,
    TimedTrajectory,
)
from fastsim_plugin_mission.task.pose.models import PoseEntry
from fastsim_plugin_mission.task.result import Err, Ok, Result

_GRIPPER_ACTIONS = frozenset(
    {
        ActionType.GRASP,
        ActionType.RELEASE,
        ActionType.SAFE_RELEASE,
        ActionType.ACQUIRE,
        ActionType.PICK,
        ActionType.PLACE,
        ActionType.INSERT,
        ActionType.PULL,
        ActionType.PUSH,
        ActionType.CLICK,
        ActionType.TWIST,
        ActionType.PULL_REVOLUTE,
        ActionType.PUSH_REVOLUTE,
        ActionType.PULL_AND_PUSH_REVOLUTE,
        ActionType.PICK_AND_PLACE,
    }
)


@dataclass(frozen=True, slots=True)
class ObservationBasis:
    observation_id: int | str
    generation: int
    world_revision: StateRevision
    simulation_time_s: float


@dataclass(frozen=True, slots=True)
class ObservationSnapshot:
    basis: ObservationBasis
    state: SimulatorState


class QueuePolicy(StrEnum):
    APPEND = "append"
    REPLACE_PENDING = "replace_pending"


@dataclass(frozen=True, slots=True)
class ChunkTiming:
    start: str = "next_tick"
    deadline_s: float = 5.0


@dataclass(frozen=True, slots=True)
class JointPositionCommand:
    group: str
    arm: str
    joint_names: tuple[str, ...]
    positions: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class JointTrajectoryCommand:
    group: str
    arm: str
    joint_names: tuple[str, ...]
    positions: tuple[tuple[float, ...], ...]
    time_from_start_s: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class EEPoseCommand:
    group: str
    arm: str
    frame: str
    position: tuple[float, float, float]
    quaternion_wxyz: tuple[float, float, float, float]


@dataclass(frozen=True, slots=True)
class NavigationGoalCommand:
    group: str
    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True, slots=True)
class NavigationPathCommand:
    group: str
    poses: tuple[tuple[float, float, float], ...]
    time_from_start_s: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class AttachmentCommand:
    group: str
    operation: AttachmentOperation
    entity_id: str
    link: str | None


ControlCommand: TypeAlias = (
    JointPositionCommand
    | JointTrajectoryCommand
    | EEPoseCommand
    | NavigationGoalCommand
    | NavigationPathCommand
    | AttachmentCommand
)


@dataclass(frozen=True, slots=True)
class ScenarioMotionIntent:
    sequence: int
    target: str
    based_on: ObservationBasis
    commands: tuple[ControlCommand, ...]
    timing: ChunkTiming = ChunkTiming()
    queue: QueuePolicy = QueuePolicy.APPEND


@dataclass(frozen=True, slots=True)
class ExecutionReceipt:
    id: str


class MotionExecutionStatus(StrEnum):
    ACCEPTED = "accepted"
    QUEUED = "queued"
    RUNNING = "running"
    SUCCEEDED = "succeeded"
    REJECTED = "rejected"
    CANCELLED = "cancelled"
    PREEMPTED = "preempted"
    TIMEOUT = "timeout"
    FAILED = "failed"


@dataclass(frozen=True, slots=True)
class MotionExecutionOutcome:
    ticket_id: str
    status: MotionExecutionStatus
    state_revision: StateRevision
    retry_hint: RetryHint
    error_code: str | None = None
    message: str | None = None


@dataclass(frozen=True, slots=True)
class ScenarioCheckpoint:
    id: str
    basis: ObservationBasis


class ObservationAdapterPort(Protocol):
    async def next(
        self,
        channels: tuple[str, ...],
    ) -> Result[ObservationSnapshot, RuntimeServiceError]: ...


class ControlAdapterPort(Protocol):
    async def submit(
        self,
        intent: ScenarioMotionIntent,
    ) -> Result[ExecutionReceipt, RuntimeServiceError]: ...

    async def wait(
        self,
        receipt: ExecutionReceipt,
    ) -> Result[MotionExecutionOutcome, RuntimeServiceError]: ...

    async def cancel(
        self,
        receipt: ExecutionReceipt,
        behavior: str,
    ) -> Result[None, RuntimeServiceError]: ...


class RecoveryAdapterPort(Protocol):
    async def create_snapshot(
        self,
    ) -> Result[ScenarioCheckpoint, RuntimeServiceError]: ...

    async def restore_snapshot(
        self,
        snapshot: ScenarioCheckpoint,
    ) -> Result[ObservationSnapshot, RuntimeServiceError]: ...


class PoseResolutionAdapterPort(Protocol):
    def resolve_pose(
        self,
        request: PoseResolutionRequest,
        observation: ObservationSnapshot,
    ) -> Result[PoseEntry, RuntimeServiceError]: ...


class PlannerPort(Protocol):
    async def solve_joint(
        self,
        request: JointSolveRequest,
        geometry: GeometryPlanningSnapshot,
    ) -> Result[SolveResult, RuntimeServiceError]: ...

    async def solve_ee_pose(
        self,
        request: EEPoseSolveRequest,
        geometry: GeometryPlanningSnapshot,
    ) -> Result[SolveResult, RuntimeServiceError]: ...

    async def cancel(self) -> Result[None, RuntimeServiceError]: ...


class LegacyScenarioReadContext(Protocol):
    """Legacy aggregate port collection retained at the adapter boundary."""

    @property
    def observations(self) -> ObservationAdapterPort: ...

    @property
    def geometry(self) -> GeometryAdapterPort | None: ...


class LegacyPluginRuntimeContext(LegacyScenarioReadContext, Protocol):
    """Legacy runtime context converted into a Scenario runtime store."""

    @property
    def controls(self) -> ControlAdapterPort: ...

    @property
    def recovery(self) -> RecoveryAdapterPort: ...


def validate_observation_snapshot(
    observation: object,
) -> Result[None, RuntimeServiceError]:
    if not isinstance(observation, ObservationSnapshot):
        return Err(
            RuntimeServiceError(
                code="OBSERVATION_VALUE_INVALID",
                message="Observation adapter returned an invalid value",
                origin="observation",
            )
        )
    basis_validation = validate_observation_basis(observation.basis)
    match basis_validation:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    if not isinstance(observation.state, SimulatorState):
        return Err(
            RuntimeServiceError(
                code="OBSERVATION_STATE_INVALID",
                message="Observation adapter returned an invalid simulator state",
                origin="observation",
                observation_id=observation.basis.observation_id,
                world_revision=observation.basis.world_revision,
            )
        )
    if observation.state.revision != observation.basis.world_revision:
        return Err(
            RuntimeServiceError(
                code="OBSERVATION_REVISION_MISMATCH",
                message="Observation state and basis use different world revisions",
                origin="observation",
                observation_id=observation.basis.observation_id,
                world_revision=observation.basis.world_revision,
            )
        )
    return Ok(None)


def validate_observation_basis(
    basis: object,
) -> Result[None, RuntimeServiceError]:
    if not _valid_observation_basis(basis):
        return Err(
            RuntimeServiceError(
                code="OBSERVATION_BASIS_INVALID",
                message=(
                    "Observation basis contains an invalid identity, generation, "
                    "revision, or time"
                ),
                origin="observation",
            )
        )
    return Ok(None)


def validate_control_ticket(
    ticket: object,
) -> Result[None, RuntimeServiceError]:
    if (
        not isinstance(ticket, ExecutionReceipt)
        or not isinstance(ticket.id, str)
        or not ticket.id.strip()
    ):
        return Err(
            RuntimeServiceError(
                code="CONTROL_TICKET_INVALID",
                message="Control ticket ID must be a non-empty string",
                origin="control",
            )
        )
    return Ok(None)


def _valid_revision(value: object) -> bool:
    if isinstance(value, bool):
        return False
    if isinstance(value, int):
        return value >= 0
    return isinstance(value, str) and bool(value.strip())


def validate_control_result(
    ticket: object,
    result: object,
) -> Result[None, RuntimeServiceError]:
    ticket_validation = validate_control_ticket(ticket)
    match ticket_validation:
        case Err(error):
            return Err(error)
        case Ok():
            pass
    if not isinstance(ticket, ExecutionReceipt):
        return Err(
            RuntimeServiceError(
                code="CONTROL_TICKET_INVALID",
                message="Control ticket is not an execution receipt",
                origin="control",
            )
        )
    if not isinstance(result, MotionExecutionOutcome):
        return Err(
            RuntimeServiceError(
                code="CONTROL_RESULT_INVALID",
                message="Control adapter returned an invalid result value",
                origin="control",
                ticket_id=ticket.id,
            )
        )
    if result.ticket_id != ticket.id:
        return Err(
            RuntimeServiceError(
                code="CONTROL_TICKET_MISMATCH",
                message="Control result belongs to a different ticket",
                origin="control",
                ticket_id=result.ticket_id,
                world_revision=result.state_revision,
            )
        )
    if not isinstance(result.status, MotionExecutionStatus):
        return Err(
            RuntimeServiceError(
                code="CONTROL_STATUS_INVALID",
                message="Control result has an unknown status",
                origin="control",
                ticket_id=ticket.id,
                world_revision=result.state_revision,
            )
        )
    if not _valid_revision(result.state_revision):
        return Err(
            RuntimeServiceError(
                code="CONTROL_REVISION_INVALID",
                message="Control result has an invalid world revision",
                origin="control",
                ticket_id=ticket.id,
            )
        )
    if not isinstance(result.retry_hint, RetryHint):
        return Err(
            RuntimeServiceError(
                code="CONTROL_RETRY_HINT_INVALID",
                message="Control result has an unknown retry hint",
                origin="control",
                ticket_id=ticket.id,
                world_revision=result.state_revision,
            )
        )
    if result.message is not None and not isinstance(result.message, str):
        return Err(
            RuntimeServiceError(
                code="CONTROL_MESSAGE_INVALID",
                message="Control result message must be a string when present",
                origin="control",
                ticket_id=ticket.id,
                world_revision=result.state_revision,
            )
        )
    if result.error_code is not None and (
        not isinstance(result.error_code, str) or not result.error_code.strip()
    ):
        return Err(
            RuntimeServiceError(
                code="CONTROL_ERROR_CODE_INVALID",
                message="Control result error code must be non-empty when present",
                origin="control",
                ticket_id=ticket.id,
                world_revision=result.state_revision,
            )
        )
    if result.status is MotionExecutionStatus.SUCCEEDED and (
        result.error_code is not None
        or result.retry_hint is not RetryHint.DO_NOT_RETRY
    ):
        return Err(
            RuntimeServiceError(
                code="CONTROL_SUCCESS_INVALID",
                message="successful Control result cannot contain failure metadata",
                origin="control",
                ticket_id=ticket.id,
                world_revision=result.state_revision,
            )
        )
    return Ok(None)


def _encoding_error(
    code: ControlEncodingErrorCode,
    path: str,
    message: str,
) -> Err[ControlEncodingError]:
    return Err(ControlEncodingError(code, path, message))


def _valid_observation_basis(value: object) -> bool:
    if not isinstance(value, ObservationBasis):
        return False
    observation_id = value.observation_id
    if isinstance(observation_id, bool) or not isinstance(observation_id, (int, str)):
        return False
    if isinstance(observation_id, int) and observation_id < 0:
        return False
    if isinstance(observation_id, str) and not observation_id.strip():
        return False
    if not _valid_revision(value.world_revision):
        return False
    if (
        isinstance(value.generation, bool)
        or not isinstance(value.generation, int)
        or value.generation < 0
    ):
        return False
    simulation_time = value.simulation_time_s
    if isinstance(simulation_time, bool) or not isinstance(
        simulation_time, (int, float)
    ):
        return False
    if simulation_time < 0.0:
        return False
    return not isinstance(simulation_time, float) or math.isfinite(simulation_time)


def _binding(
    bindings: tuple[ResolvedBinding, ...],
    logical_name: str,
    role: str,
) -> ResolvedBinding | None:
    return next(
        (
            binding
            for binding in bindings
            if binding.logical_name == logical_name and binding.role == role
        ),
        None,
    )


def _joint_trajectory(
    trajectory: TimedTrajectory,
    *,
    group: str,
    arm: str,
) -> JointTrajectoryCommand:
    names = tuple(sorted(trajectory.points[0].joints))
    return JointTrajectoryCommand(
        group=group,
        arm=arm,
        joint_names=names,
        positions=tuple(
            tuple(point.joints[name] for name in names)
            for point in trajectory.points
        ),
        time_from_start_s=tuple(
            point.time_from_start for point in trajectory.points
        ),
    )


def _navigation_path(
    trajectory: TimedTrajectory,
    path: str,
) -> Result[NavigationPathCommand, ControlEncodingError]:
    names = frozenset({"base_x", "base_y", "base_yaw"})
    if any(frozenset(point.joints) != names for point in trajectory.points):
        return _encoding_error(
            ControlEncodingErrorCode.NAVIGATION_PATH_INVALID,
            path,
            "navigation trajectory must contain base_x, base_y, and base_yaw",
        )
    return Ok(
        NavigationPathCommand(
            group="base",
            poses=tuple(
                (
                    point.joints["base_x"],
                    point.joints["base_y"],
                    point.joints["base_yaw"],
                )
                for point in trajectory.points
            ),
            time_from_start_s=tuple(
                point.time_from_start for point in trajectory.points
            ),
        )
    )


def _primary_command(
    action_type: ActionType,
    motion: MotionConfig,
    command: MotionExecutionCommand,
    path: str,
) -> Result[ControlCommand, ControlEncodingError]:
    trajectory = command.trajectory
    if isinstance(motion, JointMotion):
        group = "gripper" if action_type in _GRIPPER_ACTIONS else "arm"
        if motion.solver_profile is None:
            if trajectory is not None:
                return _encoding_error(
                    ControlEncodingErrorCode.TRAJECTORY_UNEXPECTED,
                    path,
                    "direct Joint Motion must not include a trajectory",
                )
            names = tuple(sorted(motion.joints))
            return Ok(
                JointPositionCommand(
                    group=group,
                    arm=motion.arm,
                    joint_names=names,
                    positions=tuple(motion.joints[name] for name in names),
                )
            )
        if trajectory is None:
            return _encoding_error(
                ControlEncodingErrorCode.TRAJECTORY_REQUIRED,
                path,
                "planned Joint Motion requires a trajectory",
            )
        return Ok(_joint_trajectory(trajectory, group=group, arm=motion.arm))
    if isinstance(motion, PoseMotion):
        if motion.solver_profile is None:
            target = command.resolved_target
            if target is None:
                return _encoding_error(
                    ControlEncodingErrorCode.RESOLVED_TARGET_REQUIRED,
                    path,
                    "direct Pose Motion requires a resolved target",
                )
            return Ok(
                EEPoseCommand(
                    group="arm",
                    arm=motion.arm,
                    frame="world",
                    position=target.position,
                    quaternion_wxyz=target.quaternion,
                )
            )
        if trajectory is None:
            return _encoding_error(
                ControlEncodingErrorCode.TRAJECTORY_REQUIRED,
                path,
                "planned Pose Motion requires a trajectory",
            )
        return Ok(_joint_trajectory(trajectory, group="arm", arm=motion.arm))
    if isinstance(motion, FluidMotion):
        return _encoding_error(
            ControlEncodingErrorCode.MOTION_MISMATCH,
            path,
            "FluidMotion must be executed by the FastSim Mission fluid adapter",
        )
    assert isinstance(motion, NavigationMotion)
    if motion.solver_profile is None:
        if trajectory is not None:
            return _encoding_error(
                ControlEncodingErrorCode.TRAJECTORY_UNEXPECTED,
                path,
                "direct Navigation Motion must not include a trajectory",
            )
        return Ok(
            NavigationGoalCommand(
                group="base",
                x_m=motion.pose.x,
                y_m=motion.pose.y,
                yaw_rad=motion.pose.yaw,
            )
        )
    if trajectory is None:
        return _encoding_error(
            ControlEncodingErrorCode.TRAJECTORY_REQUIRED,
            path,
            "planned Navigation Motion requires a path",
        )
    return _navigation_path(trajectory, path)


def build_motion_intent(
    *,
    plan: FrozenBehaviourPlan,
    action: ActionConfig,
    command: MotionExecutionCommand,
    based_on: ObservationBasis,
    sequence: int,
) -> Result[ScenarioMotionIntent, ControlEncodingError]:
    """Convert one planned Motion into a project-owned semantic intent."""

    if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 1:
        return _encoding_error(
            ControlEncodingErrorCode.SEQUENCE_INVALID,
            "$.sequence",
            "motion intent sequence must be a positive integer",
        )
    if not _valid_observation_basis(based_on):
        return _encoding_error(
            ControlEncodingErrorCode.OBSERVATION_BASIS_INVALID,
            "$.based_on",
            "Observation basis contains an invalid identity, generation, or time",
        )
    if command.state_revision != based_on.world_revision:
        return _encoding_error(
            ControlEncodingErrorCode.STATE_REVISION_MISMATCH,
            "$.based_on.world_revision",
            "command state revision must match its Observation basis",
        )
    if command.trajectory is not None and command.trajectory.provenance is not None:
        return _encoding_error(
            ControlEncodingErrorCode.PHYSICAL_PROVENANCE_UNSUPPORTED,
            "$.trajectory.provenance",
            "projected physical trajectories require an atomic authority gate",
        )
    motion = command.motion
    if motion not in action.motion_list:
        return _encoding_error(
            ControlEncodingErrorCode.MOTION_MISMATCH,
            f"$.actions.{action.name}",
            "command Motion does not belong to the Action",
        )
    robot = _binding(plan.bindings, action.robot, "robot")
    if robot is None:
        return _encoding_error(
            ControlEncodingErrorCode.ROBOT_BINDING_MISSING,
            f"$.bindings.{action.robot}",
            "compiled plan has no robot binding",
        )
    path = f"$.actions.{action.name}.motions.{motion.name}"
    primary = _primary_command(action.type, motion, command, path)
    match primary:
        case Err(error):
            return Err(error)
        case Ok(primary_command):
            pass
    commands: list[ControlCommand] = [primary_command]
    attachment = motion.attachment
    if attachment is not None:
        entity = _binding(plan.bindings, attachment.object, "entity")
        if entity is None:
            return _encoding_error(
                ControlEncodingErrorCode.OBJECT_BINDING_MISSING,
                f"$.bindings.{attachment.object}",
                "compiled plan has no attachment object binding",
            )
        commands.append(
            AttachmentCommand(
                group="gripper",
                operation=attachment.operation,
                entity_id=entity.entity_id,
                link=attachment.link,
            )
        )
    return Ok(
        ScenarioMotionIntent(
            sequence=sequence,
            target=robot.entity_id,
            based_on=based_on,
            commands=tuple(commands),
        )
    )


ControlChunk: TypeAlias = ScenarioMotionIntent
ControlTicket: TypeAlias = ExecutionReceipt
ControlResultStatus: TypeAlias = MotionExecutionStatus
ControlResult: TypeAlias = MotionExecutionOutcome
RecoverySnapshot: TypeAlias = ScenarioCheckpoint
ObservationClient: TypeAlias = ObservationAdapterPort
ControlClient: TypeAlias = ControlAdapterPort
RecoveryClient: TypeAlias = RecoveryAdapterPort
PoseResolverClient: TypeAlias = PoseResolutionAdapterPort
PlannerClient: TypeAlias = PlannerPort
ScenarioReadContext: TypeAlias = LegacyScenarioReadContext
PluginRuntimeContext: TypeAlias = LegacyPluginRuntimeContext


def encode_control_chunk(
    *,
    plan: FrozenBehaviourPlan,
    action: ActionConfig,
    command: MotionExecutionCommand,
    based_on: ObservationBasis,
    sequence: int,
) -> Result[ScenarioMotionIntent, ControlEncodingError]:
    """Compatibility wrapper for the scenario-internal/0.1 API."""

    return build_motion_intent(
        plan=plan,
        action=action,
        command=command,
        based_on=based_on,
        sequence=sequence,
    )


__all__ = [
    "AttachmentCommand",
    "ChunkTiming",
    "ControlAdapterPort",
    "ControlChunk",
    "ControlClient",
    "ControlCommand",
    "ControlResult",
    "ControlResultStatus",
    "ControlTicket",
    "EEPoseCommand",
    "ExecutionReceipt",
    "JointPositionCommand",
    "JointTrajectoryCommand",
    "LegacyPluginRuntimeContext",
    "LegacyScenarioReadContext",
    "MotionExecutionOutcome",
    "MotionExecutionStatus",
    "NavigationGoalCommand",
    "NavigationPathCommand",
    "ObservationAdapterPort",
    "ObservationBasis",
    "ObservationClient",
    "ObservationSnapshot",
    "PlannerClient",
    "PlannerPort",
    "PluginRuntimeContext",
    "PoseResolutionAdapterPort",
    "PoseResolverClient",
    "QueuePolicy",
    "RecoveryAdapterPort",
    "RecoveryClient",
    "RecoverySnapshot",
    "ScenarioCheckpoint",
    "ScenarioMotionIntent",
    "ScenarioReadContext",
    "build_motion_intent",
    "encode_control_chunk",
    "validate_control_result",
    "validate_control_ticket",
    "validate_observation_basis",
    "validate_observation_snapshot",
]
