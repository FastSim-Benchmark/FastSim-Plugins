from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import StrEnum
from types import MappingProxyType
from typing import Protocol, runtime_checkable

from fastsim_plugin_mission.task.ports.kinematics import PhysicalRobotModel, PhysicalRobotSnapshot
from fastsim_plugin_mission.task.ports.models import StateRevision
from fastsim_plugin_mission.task.result import Result
from fastsim_plugin_mission.task.solver.projection import ProjectionDefinition
from fastsim_plugin_mission.task.solver.robot_models import NumericMotionProfile, RobotModelDefinition
from fastsim_plugin_mission.task.unisolver import (
    ArmPlanningContext,
    BackendRegistry,
    CollisionPolicy,
    CollisionWorld,
    MotionPlanOptions,
    RobotAttachmentState,
    SolverRole,
    SolverSpec,
    Transform,
)
from fastsim_plugin_mission.task.unisolver import registry as default_backend_registry


class PlanningSnapshotErrorCode(StrEnum):
    NOT_AVAILABLE = "not_available"
    STALE_REVISION = "stale_revision"
    REVISION_CONFLICT = "revision_conflict"
    ROBOT_NOT_FOUND = "robot_not_found"
    ARM_NOT_FOUND = "arm_not_found"
    MODEL_NOT_AVAILABLE = "model_not_available"
    INVALID_MODEL = "invalid_model"
    INVALID_SNAPSHOT = "invalid_snapshot"


@dataclass(frozen=True, slots=True)
class PlanningSnapshotError:
    code: PlanningSnapshotErrorCode
    message: str


@dataclass(frozen=True, slots=True)
class TaskPlanningSnapshot:
    """Complete immutable planning context captured by Task from Simulator."""

    source_revision: StateRevision
    sequence: int
    arm_contexts: Mapping[tuple[str, str], ArmPlanningContext]

    def __post_init__(self) -> None:
        sequence = int(self.sequence)
        if sequence < 0:
            raise ValueError("planning snapshot sequence must be non-negative")
        contexts = dict(self.arm_contexts)
        for key, context in contexts.items():
            if not isinstance(key, tuple) or len(key) != 2:
                raise TypeError("arm context keys must be (robot, arm) tuples")
            if any(not isinstance(value, str) or not value.strip() for value in key):
                raise ValueError("arm context robot and arm ids must be non-empty")
            if not isinstance(context, ArmPlanningContext):
                raise TypeError("arm_contexts must contain ArmPlanningContext values")
            if context.revision != sequence:
                raise ValueError(
                    "every arm context revision must equal the snapshot sequence"
                )
            if context.robot_id != key[0]:
                raise ValueError("arm context robot id must match its lookup key")
        object.__setattr__(self, "sequence", sequence)
        object.__setattr__(self, "arm_contexts", MappingProxyType(contexts))


@runtime_checkable
class TaskPlanningSnapshotProvider(Protocol):
    """Task-owned Simulator access used before a direct UniSolver call."""

    def planning_snapshot(
        self,
        revision: StateRevision,
    ) -> Result[TaskPlanningSnapshot, PlanningSnapshotError]: ...


@dataclass(frozen=True, slots=True)
class TaskPhysicalPlanningSnapshotRequest:
    """Exact physical facts requested for one projected robot planning view."""

    source_revision: StateRevision
    robot_instance_id: str
    reference_link: str


@dataclass(frozen=True, slots=True)
class TaskPhysicalPlanningSnapshot:
    """Physical scene facts captured without a solver root or joint layout."""

    source_revision: StateRevision
    sequence: int
    physical_robots: PhysicalRobotSnapshot
    collision_world: CollisionWorld
    attachments: RobotAttachmentState


@runtime_checkable
class TaskPhysicalPlanningSnapshotProvider(Protocol):
    """Physical-facts port consumed by the Task-owned projection boundary."""

    def physical_robot_model(
        self,
        robot_instance_id: str,
    ) -> Result[PhysicalRobotModel, PlanningSnapshotError]: ...

    def physical_planning_snapshot(
        self,
        request: TaskPhysicalPlanningSnapshotRequest,
    ) -> Result[TaskPhysicalPlanningSnapshot, PlanningSnapshotError]: ...


class TaskProjectionSafetyEvidenceErrorCode(StrEnum):
    NOT_AVAILABLE = "not_available"
    INVALID_REQUEST = "invalid_request"
    EVIDENCE_GENERATION_FAILED = "evidence_generation_failed"


@dataclass(frozen=True, slots=True)
class TaskProjectionSafetyEvidenceError:
    code: TaskProjectionSafetyEvidenceErrorCode
    message: str


@dataclass(frozen=True, slots=True)
class TaskProjectionSafetyEvidenceRequest:
    """Exact compiled projection identity requiring middle-layer safety proof."""

    profile: str
    robot_instance_id: str
    arm: str
    physical_model_sha256: str
    solver_model_id: str
    solver_model_sha256: str
    reference_link: str
    carrier_joint_ids: tuple[str, ...]
    projection_spec_digest: str


@dataclass(frozen=True, slots=True)
class TaskProjectionSafetyAttestation:
    """Digest-bound static proof produced by trusted middle-layer composition."""

    profile: str
    robot_instance_id: str
    arm: str
    physical_model_sha256: str
    solver_model_id: str
    solver_model_sha256: str
    reference_link: str
    carrier_joint_ids: tuple[str, ...]
    projection_spec_digest: str
    carrier_prefix_preserved: bool
    collision_geometry_preserved: bool


@runtime_checkable
class TaskProjectionSafetyEvidenceProvider(Protocol):
    """Middle-layer authority for static projection-equivalence evidence."""

    def projection_safety_evidence(
        self,
        request: TaskProjectionSafetyEvidenceRequest,
    ) -> Result[
        TaskProjectionSafetyAttestation,
        TaskProjectionSafetyEvidenceError,
    ]: ...


@dataclass(frozen=True, slots=True)
class TaskSolverReferenceLink:
    """Solver-model neutral transform for one selectable physical reference link."""

    link_id: str
    solver_root_to_link_neutral: Transform


@dataclass(frozen=True, slots=True)
class TaskSolverModelDescriptor:
    """Ordinary solver-model layout bound to one physical model contract."""

    solver_model_id: str
    solver_model_sha256: str
    physical_model_sha256: str
    solver_root_link: str
    joint_names: tuple[str, ...]
    reference_links: tuple[TaskSolverReferenceLink, ...]


@dataclass(frozen=True, slots=True)
class TaskProjectionBinding:
    """Select one reference-link projection for a robot/profile/arm tuple."""

    profile: str
    robot: str
    arm: str
    definition: ProjectionDefinition


@dataclass(frozen=True, slots=True)
class TaskSolverProfile:
    name: str
    arm_solver_key: str
    pose_options: MotionPlanOptions = field(default_factory=MotionPlanOptions)
    joint_options: MotionPlanOptions = field(default_factory=MotionPlanOptions)
    collision_policy: CollisionPolicy = field(default_factory=CollisionPolicy)

    def __post_init__(self) -> None:
        name = str(self.name).strip()
        solver_key = str(self.arm_solver_key).strip()
        if not name or not solver_key:
            raise ValueError("profile name and arm solver key must be non-empty")
        object.__setattr__(self, "name", name)
        object.__setattr__(self, "arm_solver_key", solver_key)


class TaskSolverRole(StrEnum):
    WHOLEBODY = "wholebody"
    ARM = "arm"
    NAVIGATION = "navigation"


@dataclass(frozen=True, slots=True)
class TaskSolverBackend:
    key: str
    backend: str
    role: TaskSolverRole
    config: object
    model: TaskSolverModelDescriptor | None = None
    robot_key: str | None = None
    robot_reference_link: str | None = None
    trajectory_limits: Mapping[str, object] | None = None
    robot_model: RobotModelDefinition | None = None
    motion: NumericMotionProfile | None = None

    def __post_init__(self) -> None:
        key = str(self.key).strip()
        backend = str(self.backend).strip().lower()
        if not key or not backend:
            raise ValueError("Task solver key and backend id must be non-empty")
        if not isinstance(self.role, TaskSolverRole):
            raise TypeError("role must be a TaskSolverRole")
        object.__setattr__(self, "key", key)
        object.__setattr__(self, "backend", backend)

    def to_unisolver_spec(self) -> SolverSpec:
        return SolverSpec(
            key=self.key,
            backend_id=self.backend,
            role=SolverRole(self.role.value),
            config=self.config,
            robot_key=self.robot_key,
        )


@dataclass(frozen=True, slots=True)
class TaskSolverConfiguration:
    solvers: tuple[TaskSolverBackend, ...]
    profiles: tuple[TaskSolverProfile, ...]
    projections: tuple[TaskProjectionBinding, ...] = ()
    backend_registry: BackendRegistry = field(
        default=default_backend_registry,
        repr=False,
        compare=False,
    )
    robots: Mapping[str, RobotModelDefinition] = field(default_factory=dict)

    def __post_init__(self) -> None:
        solvers = tuple(self.solvers)
        profiles = tuple(self.profiles)
        projections = tuple(self.projections)
        if len({spec.key for spec in solvers}) != len(solvers):
            raise ValueError("Task solver configuration has duplicate solver keys")
        if len({profile.name for profile in profiles}) != len(profiles):
            raise ValueError("Task solver configuration has duplicate profile names")
        known = {spec.key for spec in solvers}
        role_by_key = {spec.key: spec.role for spec in solvers}
        unknown = tuple(
            profile.arm_solver_key
            for profile in profiles
            if profile.arm_solver_key not in known
        )
        if unknown:
            raise ValueError(
                f"Task solver profiles reference unknown solver keys: {list(unknown)}"
            )
        wrong_role = tuple(
            profile.arm_solver_key
            for profile in profiles
            if role_by_key[profile.arm_solver_key] is not TaskSolverRole.ARM
        )
        if wrong_role:
            raise ValueError(
                f"arm profiles reference non-arm solver keys: {list(wrong_role)}"
            )
        if not isinstance(self.backend_registry, BackendRegistry):
            raise TypeError("backend_registry must be a BackendRegistry")
        object.__setattr__(self, "solvers", solvers)
        object.__setattr__(self, "profiles", profiles)
        object.__setattr__(self, "projections", projections)
        object.__setattr__(self, "robots", MappingProxyType(dict(self.robots)))

    @property
    def profile_by_name(self) -> Mapping[str, TaskSolverProfile]:
        return MappingProxyType({profile.name: profile for profile in self.profiles})

    @property
    def unisolver_specs(self) -> tuple[SolverSpec, ...]:
        return tuple(solver.to_unisolver_spec() for solver in self.solvers)


__all__ = [
    "PlanningSnapshotError",
    "PlanningSnapshotErrorCode",
    "TaskPhysicalPlanningSnapshot",
    "TaskPhysicalPlanningSnapshotProvider",
    "TaskPhysicalPlanningSnapshotRequest",
    "TaskPlanningSnapshot",
    "TaskPlanningSnapshotProvider",
    "TaskProjectionBinding",
    "TaskProjectionSafetyAttestation",
    "TaskProjectionSafetyEvidenceError",
    "TaskProjectionSafetyEvidenceErrorCode",
    "TaskProjectionSafetyEvidenceProvider",
    "TaskProjectionSafetyEvidenceRequest",
    "TaskSolverBackend",
    "TaskSolverConfiguration",
    "TaskSolverModelDescriptor",
    "TaskSolverProfile",
    "TaskSolverReferenceLink",
    "TaskSolverRole",
]
