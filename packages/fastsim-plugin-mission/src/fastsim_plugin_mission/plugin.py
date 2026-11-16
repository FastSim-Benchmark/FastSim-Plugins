"""Managed FastSim Mission lifecycle over public plugin services only."""

from __future__ import annotations

import asyncio
import hashlib
import json
import logging
import math
import os
import struct
import tempfile
import threading
import time
from collections import Counter
from collections.abc import Callable, Iterable, Mapping
from contextlib import AsyncExitStack, nullcontext, suppress
from contextvars import ContextVar
from copy import deepcopy
from dataclasses import asdict, dataclass, replace
from enum import StrEnum
from fractions import Fraction
from functools import partial
from numbers import Real
from pathlib import Path
from typing import TYPE_CHECKING, Protocol, TypeVar, cast
from uuid import uuid4
from weakref import WeakValueDictionary

if TYPE_CHECKING:
    from .task.motions.door_execution import (
        RevoluteDoorExecution,
        _DeferredDoorEntryCommand,
        _DeferredDoorQuietCommand,
    )
    from .task.motions.joint_policy import ResolvedJointPolicy
    from .task.motions.serial_handoff import _SerialDoorQuietPause

from fastsim.api.checkpoint import (
    CHECKPOINT_SERVICE_ID,
    CHECKPOINT_SERVICE_KEY,
    CheckpointHandle,
    CheckpointRestoreResult,
)
from fastsim.api.frames import FrameKind, TransformStamped
from fastsim.api.geometry import (
    GeometryAttachmentRecord,
    GeometryCatalogSnapshot,
    GeometryTransform,
    ResolvedGeometryResourceBatch,
)
from fastsim.api.planning import (
    PLANNING_CAPTURE_SERVICE_ID,
    PLANNING_CAPTURE_SERVICE_KEY,
    PlanningCaptureError,
    PlanningCaptureLease,
    PlanningCaptureService,
    PlanningCaptureView,
    PlanningGeometryBatchCaptureLease,
    PlanningGeometryBatchRevalidationLease,
    PlanningGeometryResourceRef,
    PlanningRevalidationLease,
)
from fastsim.api.recording import (
    RUN_LIFECYCLE_SERVICE_ID,
    RUN_LIFECYCLE_SERVICE_KEY,
    RunCompletionOutcome,
    RunCompletionReceipt,
    RunCompletionRequest,
)
from fastsim.api.scenario import (
    SCENARIO_READ_SERVICE_ID,
    SCENARIO_READ_SERVICE_KEY,
    ScenarioReadService,
    ScenarioSection,
)
from fastsim.api.scene import (
    SCENE_QUERY_SERVICE_ID,
    SCENE_QUERY_SERVICE_KEY,
    AttachmentState,
    Pose,
    SceneCatalogSnapshot,
    SceneQueryError,
    SceneQueryService,
    SceneStateSnapshot,
    validate_scene_state_against,
)
from fastsim.api.scene_command import (
    SCENE_COMMAND_SERVICE_ID,
    SCENE_COMMAND_SERVICE_KEY,
    SceneCommand,
    SceneCommandError,
    SceneCommandKind,
    SceneCommandResult,
    SceneCommandStatus,
)
from fastsim.api.services import (
    CONTROL_SERVICE_ID,
    CONTROL_TARGET_SERVICE_ID,
    EVENT_PUBLISH_SERVICE_ID,
    OBSERVATION_SERVICE_ID,
    RUN_INFO_SERVICE_ID,
    ControlCommandSpaceDescriptor,
    ControlTargetDescriptor,
    PublishedPluginEvent,
    RunInfoService,
    RunInfoSnapshot,
    ScopedControlService,
    ScopedControlSession,
    ScopedControlTargetService,
    ScopedObservationService,
)
from fastsim.control import (
    ActuatorResource,
    ChunkExecutionPolicy,
    ChunkResult,
    ChunkStatus,
    CommandSpaceId,
    CompletionPolicy,
    ControlChunk,
    ControlContext,
    ControlFrame,
    ControllerId,
    ControlObservationRef,
    ControlProvenance,
    ControlSessionError,
    ControlSubmission,
    ControlTrack,
    ControlValidationError,
    IdlePolicy,
    IdlePolicyKind,
    InterpolationMode,
    ResourceGroupId,
)
from fastsim.plan import FrozenDict, ImmutableValue
from fastsim.plugins import (
    PluginBinding,
    PluginContractError,
    PluginRuntimeContext,
    PluginServiceRevokedError,
    PluginStopReason,
)
from fastsim.plugins.easy import (
    ControlResult as PluginControlResult,
)
from fastsim.plugins.easy import (
    PluginCapture,
    PluginClient,
    PluginControlStatus,
    PluginTargetView,
)
from fastsim.runtime import (
    FLUID_EMITTER_SERVICE_ID,
    FLUID_EMITTER_SERVICE_KEY,
    EntityId,
    Freshness,
)

from fastsim_plugin_mission._control_references import ControlReferences
from fastsim_plugin_mission._geometry_cache import _ResourceMeshCache
from fastsim_plugin_mission._wholebody_fastsim import WholeBodyCapture, model_transform
from fastsim_plugin_mission.joint_timing import physical_joint_path_timing
from fastsim_plugin_mission.planning_pause import PlanningPause
from fastsim_plugin_mission.settling import settling_policy, wait_for_settling
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig

from ._checkpoint_fastsim import MissionCheckpoint, execute_checkpoint
from ._contract import EVALUATION_PLUGIN_ID, PLUGIN_ID, PLUGIN_VERSION
from ._fluid_overlay import (
    MissionVisualizationOverlayAdmission,
    MissionVisualizationOverlayTail,
    VisualizationOverlayExecutionError,
    VisualizationOverlayPort,
    admit_visualization_overlay_effect,
)
from ._fluid_tail import MissionFluidAuthorization, MissionFluidTail, capture_fluid_source_evidence
from ._thread_runner import run_one_shot_thread
from .action_bridge import ActionEvaluationPort
from .behavior import MissionBehaviorError
from .blueprint.admission import (
    AdmittedBlueprint,
    AdmittedExecutionUnit,
    ExecutionUnit,
    admit_blueprint,
)
from .blueprint.compiler import compile_blueprint
from .blueprint.control import ControlIdentity, MissionControlServer
from .blueprint.model import BlueprintNode, CompiledBlueprint, thaw_value
from .blueprint.runtime import BlueprintExecutionError, BlueprintRuntime
from .blueprint.settings import BlueprintSettings
from .captured_limits import admit_lula_start_recovery, captured_lula_limits
from .carrier_observation import CarrierSceneHistory
from .curobo_fastsim import VISUALIZATION_SERVICE_ID, VISUALIZATION_SERVICE_KEY
from .evaluation import EvaluationProgram
from .evaluation.legacy_blueprint import expand_actors
from .evaluation_wait import SceneQueryEvaluationPort, SceneQueryEvidencePort
from .navigation_debug import NavigationDebugEvidence, write_navigation_debug_png
from .navigation_scale import NavigationEntityScales, NavigationScaleError, decode_navigation_entity_scales
from .navigation_timing import parameterize_navigation
from .navigation_world import (
    NavigationLogicalPayload,
    NavigationProjectionBudget,
    NavigationWorld,
    NavigationWorldBuilder,
    NavigationWorldError,
    NavigationWorldRevalidation,
    NavigationWorldRevalidationCode,
    NavigationWorldRevalidationDisposition,
    NavigationWorldSource,
    WorldSE2,
)
from .physical_grasp_assist import GraspAssistSettings, PhysicalGraspAssist
from .stage_bridge import StageEvaluationPort
from .task.actions import DefinitionValidationContext, validate_action
from .task.captured_hold_roundoff import CapturedHoldCorrection, _CapturedHoldBudgetExceeded, project_captured_holds
from .task.config.admission import AdmittedTask
from .task.config.models import ActionConfig
from .task.effects import (
    ConfiguredFluidEffect,
    FluidEffectExecutionError,
    FluidEffectPlan,
    FluidEffectRenderer,
    FluidEmitterPort,
    FluidFillEffect,
    VisualFillEffect,
    compile_configured_fluid_effect,
)
from .task.errors import ConfigurationError
from .task.motions import (
    AttachmentOperation,
    CuroboAttachmentMotion,
    FluidMotion,
    JointMotion,
    MotionConfig,
    MultiPoseMotion,
    NavigationMotion,
    PhysicalAttachmentMotion,
    PoseMotion,
    RevoluteDoorMotion,
)
from .task.motions.models import motion_pose_target, motion_pose_targets
from .task.planar import PlanarMapping, lift_yaw_path, principal_yaw, validate_unwound_yaw_path
from .task.pose import PoseConfig, PoseEntry, PoseFrame, PoseTarget, PoseTrans, evaluate_target_chain
from .task.result import Err as TaskErr
from .task.solver import TaskSolverConfiguration, TaskSolverRole, decode_solver_configuration
from .task.solver.constraints import resolve_solver_constraints
from .task.solver.models import TaskSolverBackend
from .task.solver.robot_models import NumericMotionProfile
from .task.unisolver import (
    ArmPlanningContext,
    CollisionPolicy,
    CollisionWorld,
    EndEffectorGoal,
    FrameId,
    JointPlanRequest,
    JointState,
    JointTrajectory,
    MotionConfiguration,
    MotionPlanOptions,
    MotionPlanResult,
    NavigationPath,
    NavigationPathValidationRequest,
    NavigationPathValidationResult,
    NavigationPlanningContext,
    NavigationPlanRequest,
    NavigationPose2D,
    PlanStatus,
    PosePlanRequest,
    RobotAttachmentState,
    RobotRootState,
    SolverSessionError,
    Transform,
    UniSolverSession,
)
from .task.unisolver import Err as SolverErr
from .task.unisolver import Ok as SolverOk
from .task.unisolver import Pose as SolverPose
from .task.unisolver.arm import FkRequest
from .task.unisolver.arm.types import ToolAxisHold
from .task.unisolver.backends.curobo.alignment import (
    AlignmentAlarm,
    AlignmentBatch,
    AlignmentRenderData,
    AlignmentReport,
    AlignmentSample,
    CuroboAlignmentFacts,
    WorldPose,
    alignment_event_payload,
    alignment_render_data,
    evaluate_alignment,
)
from .task.unisolver.backends.curobo.capture import (
    CuroboAttachmentSelection,
    CuroboCaptureProjection,
    DirectoryMeshArtifactStore,
    RobotAlignmentSource,
    _GeometryProjectionCache,
    capture_curobo_projection,
    solver_joint_state_sha256,
)
from .task.unisolver.backends.curobo.config import CuroboConfig
from .task.unisolver.backends.curobo.visualization import (
    AlignmentVisualizationSink,
    clear_alignment_snapshot,
    publish_alignment_snapshot,
    publish_alignment_transition,
)
from .task.unisolver.core.math import rotate_vector
from .task.unisolver.wholebody import (
    WholeBodyCommand,
    WholeBodyReferenceFrame,
    WholeBodyReferenceWindow,
    WholeBodyState,
)
from .trajectory import SE2Segment, SE2TrajectoryRequest, TimedTrajectory, TrajectoryError
from .trajectory.config import NavigationTrajectoryProfile, decode_trajectory_profiles

_CONFIGURED_FLUID_CLAIM_LOCK = threading.Lock()
_CONFIGURED_FLUID_CLAIMS: WeakValueDictionary[tuple[str, str], object] = WeakValueDictionary()

_CAPTURE_STALE_RETRY_LIMIT = 16
_STRICT_HANDOFF_RETRY_LIMIT = 16
_GEOMETRY_RESOURCE_SAMPLE_LIMIT = 8
_CUROBO_EVENT_OBSTACLE_ID_SAMPLE_LIMIT = 32
_JSON_HASH_BATCH_SIZE = 1_024
_JSON_ENCODER = json.JSONEncoder(ensure_ascii=True, separators=(",", ":"), sort_keys=True)
_NAVIGATION_PATH_START_TOLERANCE = 1.0e-6
# Physical hold residuals are not solver geometry errors. Keep the geometry
# check above exact, but admit sub-0.1-mm / 0.1-milliradian hold drift at handoff.
_NAVIGATION_HANDOFF_START_TOLERANCE = 1.0e-4
_NAVIGATION_GOAL_POSITION_TOLERANCE_M = 0.025
_NAVIGATION_GOAL_YAW_TOLERANCE_RAD = 0.05
_NAVIGATION_DEBUG_PIXELS_PER_CELL = 8
# Non-carrier drives can expose bounded physics settling in the public capture. The frozen
# carrier remains exact below, and the subsequent FK/sphere alignment is the geometry gate.
_CUROBO_LOCKED_NON_CARRIER_POSITION_ABS_TOL_SI = 5.0e-4
_CUROBO_LOCKED_NON_CARRIER_VELOCITY_DIAGNOSTIC_ABS_TOL_SI = 1.0e-3
# At 60 Hz, stationary contact-constrained G2 poses report up to 2.32e-3
# SI/s while their positions vary by less than 4.8e-7 SI over 2.2 seconds.
# Admit reported carrier speeds up to 0.02 m/s (x/y) or 0.02 rad/s (yaw);
# independent C0/C1 position and geometry revalidation still reject pose drift.
_CUROBO_PLANNED_CARRIER_STATIONARY_VELOCITY_ABS_TOL_SI = 2.0e-2
_CUROBO_TRAJECTORY_START_REVALIDATION_ABS_TOL_SI = 1.0e-3
_LOGICAL_PAYLOAD_POSITION_ABS_TOL_M = 1.0e-3
_LOGICAL_PAYLOAD_ANGULAR_ABS_TOL_RAD = 1.0e-3
_CUROBO_PLAN_FAILURE_ID_SAMPLE_LIMIT = 32
_CUROBO_PLAN_FAILURE_DIAGNOSTIC_DEPTH_LIMIT = 6
_CUROBO_PLAN_FAILURE_DIAGNOSTIC_ITEM_LIMIT = 64
_CUROBO_PLAN_FAILURE_DIAGNOSTIC_NODE_LIMIT = 256
_CUROBO_PLAN_FAILURE_DIAGNOSTIC_TEXT_BYTE_LIMIT = 2_048
_CUROBO_PLAN_FAILURE_DIAGNOSTIC_TOTAL_TEXT_BYTE_LIMIT = 16_384

_GeometryResourceIdentity = tuple[str, str, str, str, str, int, int]
_GeometrySampleIdentity = tuple[str, str, int, int, int, str, str]
_ThreadResultT = TypeVar("_ThreadResultT")


class MissionPluginState(StrEnum):
    CREATED = "created"
    PREPARED = "prepared"
    STARTED = "started"
    STOPPED = "stopped"
    CLOSED = "closed"


class MissionExecutionState(StrEnum):
    IDLE = "idle"
    READY = "ready"
    RUNNING = "running"
    POSTPROCESSING = "postprocessing"
    FINALIZING = "finalizing"
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELLED = "cancelled"


@dataclass(frozen=True, slots=True)
class MissionExecutionSummary:
    action_count: int
    motion_count: int
    world_capture_count: int = 0
    geometry_resource_count: int = 0


@dataclass(frozen=True, slots=True)
class MissionGeometryResourceEvidence:
    """Digest-only evidence for one resource read through a public capture lease."""

    geometry_id: str
    representation: str
    sha256: str
    byte_size: int


@dataclass(frozen=True, slots=True)
class MissionWorldCaptureEvidence:
    """Bounded evidence that Mission consumed one coherent public planning view."""

    capture_id: str
    actor: str
    group: str
    generation: int
    sim_tick: int
    scene_sequence: int
    world_revision: int
    catalog_revision: int
    attachment_revision: int
    live_joint_positions: tuple[float, ...]
    entity_state_count: int
    link_state_count: int
    articulation_state_count: int
    attachment_count: int
    frame_transform_count: int
    geometry_revision: int | None
    geometry_transform_revision: int | None
    geometry_transform_count: int
    geometry_resource_reference_count: int
    scene_state_sha256: str
    frame_transforms_sha256: str
    geometry_transforms_sha256: str | None
    resources: tuple[MissionGeometryResourceEvidence, ...]


@dataclass(frozen=True, slots=True)
class _WorldCaptureConfig:
    enabled: bool = False
    geometry: bool = False


@dataclass(frozen=True, slots=True)
class _CheckpointBoundary:
    before_node: str
    path: Path


@dataclass(frozen=True, slots=True)
class _CheckpointConfig:
    before_node: str
    path: Path
    additional: tuple[_CheckpointBoundary, ...] = ()
    allow_simulation_wait: bool = False

    @property
    def boundaries(self) -> tuple[_CheckpointBoundary, ...]:
        return (_CheckpointBoundary(self.before_node, self.path), *self.additional)


@dataclass(frozen=True, slots=True)
class _PostprocessConfig:
    position_tolerance_m: float = 1.0e-3
    position_tolerance_rad: float = 5.0e-2
    accept_controller_settle_timeout: bool = False


class _EventPublisher(Protocol):
    @property
    def service_id(self) -> str: ...

    def publish(
        self,
        topic: str,
        payload: Mapping[str, object] | None = None,
    ) -> PublishedPluginEvent: ...


class _RunLifecycle(Protocol):
    @property
    def service_id(self) -> str: ...

    @property
    def snapshot(self) -> object: ...

    def request_completion(self, request: RunCompletionRequest) -> RunCompletionReceipt: ...

    def subscribe(
        self,
        capacity: int = 64,
        max_item_bytes: int = 1_048_576,
        *,
        replay_history: bool = False,
        from_record_sequence: int | None = None,
    ) -> object: ...


class _CheckpointService(Protocol):
    @property
    def service_id(self) -> str: ...

    async def create(self) -> CheckpointHandle: ...

    async def restore(self, handle: CheckpointHandle) -> CheckpointRestoreResult: ...

    async def save(self, handle: CheckpointHandle, path: str | Path) -> Path: ...

    async def load(self, path: str | Path) -> CheckpointHandle: ...


class _SceneCommandExecutor(Protocol):
    @property
    def service_id(self) -> str: ...

    def execute(
        self,
        command: SceneCommand,
        deadline_s: float | None = None,
    ) -> SceneCommandResult: ...


class _Digest(Protocol):
    def update(self, data: bytes) -> None: ...


@dataclass(slots=True)
class _MissionTargetState:
    actor: str
    entity_id: str
    group: str
    controller_id: str
    command_space_id: str
    joint_ids: tuple[str, ...]
    positions: tuple[float, ...]
    position_units: tuple[str, ...]
    descriptor: ControlTargetDescriptor
    spawn_xyz_m: tuple[float, float, float]
    spawn_yaw: float


@dataclass(frozen=True, slots=True)
class _LogicalPayloadBinding:
    solver_profile: str
    selection: CuroboAttachmentSelection
    anchor: str
    owner_link_id: str


@dataclass(frozen=True, slots=True)
class _LogicalPayloadWitness:
    binding: _LogicalPayloadBinding
    anchor_T_object: Transform


@dataclass(frozen=True, slots=True)
class _PlannedNavigation:
    path: NavigationPath
    request: NavigationPlanRequest
    world: NavigationWorld
    debug: NavigationDebugEvidence
    waypoint_count: int
    path_sha256: str
    solver_profile: str
    motion_name: str
    ordinal: int
    attempt: int
    world_build_ms: float
    solver_plan_ms: float
    debug_write_ms: float
    trajectory: TimedTrajectory | None = None
    trajectory_compute_ms: float = 0.0
    trajectory_profile: NavigationTrajectoryProfile | None = None
    logical_payload_bindings: tuple[_LogicalPayloadBinding, ...] = ()
    logical_payload_witnesses: tuple[_LogicalPayloadWitness, ...] = ()


@dataclass(frozen=True, slots=True)
class _NavigationSubmissionEvidence:
    path_sha256: str
    timeline_sha256: str
    timed_path_sha256: str
    navigation_path_sha256: str
    revalidation_sha256: str
    duration_s: float


@dataclass(frozen=True, slots=True)
class _NavigationControlAttempt:
    result: ChunkResult | None
    revalidation: NavigationWorldRevalidation
    evidence: _NavigationSubmissionEvidence
    source_capture_id: str
    validated_capture_id: str
    final_positions: tuple[float, ...]
    strict_handoff_ms: float
    strict_elapsed_ms: float
    focused_revalidation_ms: float
    authority_admission_ms: float


class _PreparedGeometryCapture(Protocol):
    async def prepare(self, lease: PlanningCaptureLease) -> None: ...


@dataclass(frozen=True, slots=True)
class _CapturedMotionOutcome:
    positions: tuple[float, ...]
    control_observation: ControlObservationRef | None
    postprocess_payload: Mapping[str, object] | None = None
    selected_pose_candidate: str | None = None
    ee_goals: EndEffectorGoal | None = None


@dataclass(frozen=True, slots=True)
class _RejectedDoorPreflight:
    """Publish a known planning rejection before the owned task fails."""

    error: RuntimeError
    diagnostics: dict[str, object]


def _door_failure_event_payloads(payload: dict[str, object]) -> tuple[dict[str, object], tuple[dict[str, object], ...]]:
    """Pack publication only; retain the complete in-memory rejected capture."""
    main = deepcopy(payload)
    diagnostics = main.get("diagnostics")
    if not isinstance(diagnostics, dict):
        raise PluginContractError("door failure publication requires diagnostic metadata")
    if "feedback_guard_attempts" in diagnostics:
        attempts = diagnostics["feedback_guard_attempts"]
        if not isinstance(attempts, list) or len(attempts) > 10:
            raise PluginContractError("door feedback publication requires at most ten actual guard checks")
        compact = []
        for attempt in attempts:
            if (not isinstance(attempt, dict)
                    or not {"candidate_model_positions", "candidate_model_q", "reason", "returned"} <= set(attempt)):
                raise PluginContractError("door feedback publication lost an actual guard check")
            compact.append({key: value for key, value in attempt.items() if key != "candidate_model_positions"})
        diagnostics["feedback_guard_attempts"] = compact
        diagnostics["feedback_guard_attempts_encoding"] = "model-q-v1"
        diagnostics["feedback_guard_model_q_layout"] = "checked_robot_model_configuration"
    context_id = ":".join(str(main[name]) for name in ("run_id", "generation", "capture_id", "control_steps"))
    identity = {name: main[name] for name in
                ("ordinal", "motion", "control_steps", "capture_id", "run_id", "generation", "plan_digest", "sim_tick")}
    compound_present = "compound_attempts" in diagnostics
    proposal_present = "entry_route_proposal" in diagnostics
    compound = diagnostics.pop("compound_attempts", None)
    proposal = diagnostics.pop("entry_route_proposal", None)
    if compound_present and not isinstance(compound, list):
        raise PluginContractError("door failure planning history must retain its original row list")
    rows: list[tuple[str, object]] = [("compound_attempt", row) for row in compound or ()]
    if proposal_present:
        rows.append(("entry_route_proposal", proposal))
    diagnostics["preflight_context"] = {
        "context_id": context_id, "context_event_count": len(rows),
        "compound_attempts_count": len(compound) if compound_present else None,
        "entry_route_proposal_present": proposal_present,
        "data_source": "retained_policy_planning_history",
    }
    contexts = tuple({
        **identity, "context_id": context_id, "context_index": index,
        "context_event_count": len(rows), "context_kind": kind,
        "failure_sim_time_s": diagnostics.get("sim_time_s"),
        "data_source": "retained_policy_planning_history", "value": value,
    } for index, (kind, value) in enumerate(rows))
    return main, contexts


@dataclass(frozen=True, slots=True)
class _PausedDoorControl:
    """A checked observation consumes no physical command or planning credit."""

    pause: _SerialDoorQuietPause


_CarrierDriveScope = tuple[str, int, str, str, str, tuple[str, ...]]


def _capture_carrier_drive_reference(
    execution: RevoluteDoorExecution, capture: WholeBodyCapture, state: WholeBodyState,
    references: Mapping[str, float], controlled_joints: tuple[str, ...],
    identity: _CarrierDriveScope, established: _CarrierDriveScope | None,
) -> _CarrierDriveScope | None:
    """Admit a first matching pull reference, then require its exact authority."""
    if (not controlled_joints or len(set(controlled_joints)) != len(controlled_joints)
            or identity[-1] != controlled_joints):
        raise PluginContractError("carrier reference requires the exact owned body axes")
    if established is not None and established != identity:
        raise PluginContractError("carrier reference lost its established control identity")
    if any(name in references and (isinstance(references[name], bool) or not isinstance(references[name], Real)
                                   or not math.isfinite(references[name])) for name in controlled_joints):
        raise PluginContractError("carrier reference requires finite literal body positions")
    if execution.command_q is None:
        if established is None:
            return None
        raise PluginContractError("carrier reference lost its initialized applied command")
    previous = capture.physical_positions(execution._command_positions(execution.command_q, state))
    complete = all(name in references and name in previous for name in controlled_joints)
    for values in (references, previous):
        if any(name in values and (isinstance(values[name], bool) or not isinstance(values[name], Real)
                                  or not math.isfinite(values[name])) for name in controlled_joints):
            raise PluginContractError("carrier reference requires finite literal body positions")
    matches = complete and all(math.isclose(references[name], previous[name], rel_tol=0., abs_tol=1e-12)
                               for name in controlled_joints)
    if not matches:
        if established is None:
            # No new carrier may latch from this initial unmatched observation.
            # Ordinary pulling can establish its first actual body ACK instead.
            return None
        raise PluginContractError("carrier reference lost its complete previously applied body reference")
    _capture_grasp_drive_reference(execution, capture, state, references, controlled_joints)
    return identity


def _capture_grasp_drive_reference(
    execution: RevoluteDoorExecution, capture: WholeBodyCapture, state: WholeBodyState,
    references: Mapping[str, float], controlled_joints: tuple[str, ...], *, _release_observation: bool = False,
) -> None:
    """Pass verified applied body axes into one explicitly selected fresh purpose."""
    previous = capture.physical_positions(execution._command_positions(execution.command_q, state))
    if _release_observation and any(
        name in values and (isinstance(values[name], bool) or not isinstance(values[name], Real)
                            or not math.isfinite(values[name]))
        for values in (references, previous) for name in controlled_joints
    ):
        raise PluginContractError("release observation requires finite literal applied body positions")
    if (not controlled_joints or len(set(controlled_joints)) != len(controlled_joints)
            or any(name not in references or name not in previous
                   or not math.isfinite(references[name]) or not math.isfinite(previous[name])
                   or not math.isclose(references[name], previous[name], rel_tol=0., abs_tol=1e-12)
                   for name in controlled_joints)):
        raise PluginContractError("grasp preparation lost its complete previously applied body reference")
    physical = capture.physical_positions(state.positions)
    physical.update({name: references[name] for name in controlled_joints})
    model = capture.solver_positions(physical)
    positions = {name: model[name] for name in execution.robot.independent}
    if _release_observation:
        execution._capture_release_observation_reference(state, positions)
    else:
        execution._capture_applied_command_reference(state, positions)
    execution.diagnostics["grasp_drive_applied_axes"] = list(controlled_joints)


class _UnappliedSealedCaptureStale(PlanningCaptureError):
    """Public authority drained a rejected seal with zero execution evidence."""


class _RetainedReleaseHoldTargets(dict[str, float]):
    """Fresh admission keeps an acknowledged disjoint jaw reference."""


_ReleaseReferenceScope = tuple[str, int, str, str, str, tuple[str, ...]]


@dataclass(frozen=True, slots=True)
class _ReleaseReferenceAdmission:
    owner: object
    view: PlanningCaptureView
    capture_id: str
    scope: _ReleaseReferenceScope
    duration_s: float
    raw: tuple[float, ...]
    requested: tuple[float, ...]
    previous: tuple[float, ...]
    endpoint: tuple[float, ...]


class _ReleaseReferenceTargets(dict[str, float]):
    """One door-local fresh proof; normal physical motions never construct it."""

    def __init__(self, positions: Mapping[str, float], receipt: _ReleaseReferenceAdmission) -> None:
        super().__init__(positions)
        self._receipt: _ReleaseReferenceAdmission | None = receipt


def _release_reference_positions(
    references: Mapping[str, float], scope: _ReleaseReferenceScope,
    established: _ReleaseReferenceScope | None,
) -> dict[str, float] | None:
    """Only this Motion's completed release command can establish continuity."""
    axes = scope[-1]
    if not axes or len(set(axes)) != len(axes):
        raise PluginContractError("release reference requires exact unique jaw axes")
    if established is None:
        return None
    if scope != established:
        raise PluginContractError("release reference lost its established control identity")
    if any(name not in references or isinstance(references[name], bool)
           or not isinstance(references[name], Real) or not math.isfinite(references[name]) for name in axes):
        raise PluginContractError("release reference lost its complete finite applied jaw positions")
    return {name: references[name] for name in axes}


def _consume_release_reference(
    admitted: _ReleaseReferenceTargets, *, owner: object | None, view: PlanningCaptureView,
    scope: _ReleaseReferenceScope, raw: tuple[float, ...], requested: Mapping[str, float],
    duration_s: float, references: Mapping[str, float],
) -> tuple[float, ...]:
    receipt, admitted._receipt = admitted._receipt, None
    axes = scope[-1]
    if (receipt is None or owner is None or receipt.owner is not owner or receipt.view is not view
            or receipt.capture_id != view.capture_id or receipt.scope != scope
            or receipt.raw != raw or receipt.duration_s != duration_s
            or set(requested) != set(axes) or set(admitted) != set(axes)
            or receipt.requested != tuple(requested[name] for name in axes)
            or receipt.endpoint != tuple(admitted[name] for name in axes)):
        raise PluginContractError("continuous release lost its same-capture admission")
    previous = _release_reference_positions(references, scope, scope)
    assert previous is not None
    if receipt.previous != tuple(previous[name] for name in axes):
        raise PluginContractError("continuous release lost its literal applied reference")
    return receipt.previous


class _AppliedReleaseHoldRetained(Exception):
    """No new physical frames were submitted after fresh hold admission."""


class _WholeBodyStartStale(Exception):
    """A sealed first command was rejected without applying any control."""

    def __init__(self, original: PlanningCaptureError) -> None:
        super().__init__(str(original))
        self.original = original


class _CapturedControlError(PluginContractError):
    """Keep public failure identity while retaining the ordered Task exception contract."""

    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code

    @classmethod
    def from_result(cls, result: PluginControlResult, message: str) -> _CapturedControlError:
        if result.status is PluginControlStatus.RESET_DURING_PLAN:
            code = "GENERATION_CHANGED"
        elif result.chunk_id is not None and result.raw.terminal is None:
            # A chunk identity without a terminal receipt cannot prove settlement.
            code = "CONTROL_SETTLEMENT_UNKNOWN"
        else:
            code = result.status.value if isinstance(result.status, PluginControlStatus) else "MOTION_EXECUTION_FAILED"
        terminal = result.raw.terminal
        if terminal is not None:
            detail = terminal.diagnostics.get("message")
            if isinstance(detail, str) and detail:
                message = f"{message}; control diagnostic: {detail}"
        return cls(code, message)


class _PlannedCarrierMoving(PluginContractError):
    """A valid capture whose planned base has not reached rest yet."""

    observation: ControlObservationRef | None = None


@dataclass(frozen=True, slots=True)
class _EmbeddedBaseContract:
    joint_ids: tuple[str, str, str]
    position_units: tuple[str, str, str]


@dataclass(frozen=True, slots=True)
class _LockedJointCaptureEvidence:
    joint_ids: tuple[str, ...]
    overlay_positions: tuple[float, ...]
    positions: tuple[float, ...]
    velocities: tuple[float, ...]
    position_units: tuple[str, ...]
    state_sha256: str
    carrier_joint_ids: tuple[str, ...]
    carrier_position_units: tuple[str, ...]
    carrier_state_sha256: str | None
    non_carrier_velocity_diagnostic_outlier_joint_ids: tuple[str, ...]
    roundoff_corrections: tuple[CapturedHoldCorrection, ...] = ()


@dataclass(frozen=True, slots=True)
class _LockedJointHandoffEvidence:
    elapsed_s: float
    projection_horizon_s: float
    position_abs_tolerance_si: float
    maximum_position_drift_si: float
    maximum_observed_secant_drift_rate_si_per_s: float
    maximum_projected_position_envelope_si: float
    outlier_joint_ids: tuple[str, ...]
    evidence_sha256: str

    @property
    def verified(self) -> bool:
        return not self.outlier_joint_ids


@dataclass(frozen=True, slots=True)
class _PlannedCarrierStationaryEvidence:
    joint_ids: tuple[str, str, str]
    velocities: tuple[float, float, float]
    position_units: tuple[str, str, str]
    velocity_abs_tolerance_si_per_s: float
    state_sha256: str
    measured_rest: Mapping[str, object] | None = None


class _NavigationReplanRequired(RuntimeError):
    """Planning dependencies or the physical start no longer match the solver path."""


class _NavigationSamePlanRetry(RuntimeError):
    """Officially unexecuted strict handoff became stale before admission."""


class _NavigationPlanningFailure(PluginContractError):
    def __init__(self, message: str, backend_code: str | None) -> None:
        super().__init__(message)
        self.backend_code = backend_code


class _NavigationEntryNeeded(RuntimeError):
    def __init__(self, world: NavigationWorld, request: NavigationPlanRequest,
                 current_positions: tuple[float, ...], error: Exception) -> None:
        super().__init__(str(error))
        self.world = world
        self.request = request
        self.current_positions = current_positions
        for note in getattr(error, "__notes__", ()):
            self.add_note(note)


class _ArmPlanInfeasible(PluginContractError):
    """An infeasible arm plan has not submitted any control."""


class _LockedJointPositionChanged(PluginContractError):
    """A non-carrier physical position no longer matches its captured model."""


@dataclass(slots=True)
class _DiagnosticSanitizationBudget:
    nodes: int = 0
    text_bytes: int = 0
    normalized: bool = False


@dataclass(frozen=True, slots=True)
class _PublicNavigationSource:
    planning: PlanningCaptureView
    lease: PlanningGeometryBatchCaptureLease | PlanningGeometryBatchRevalidationLease

    async def resolve_many(
        self,
        refs: tuple[PlanningGeometryResourceRef, ...] | None = None,
        *,
        timeout: float | None = None,
    ) -> ResolvedGeometryResourceBatch:
        return await self.lease.resolve_many(refs, timeout=timeout)


def _number_config(value: object, name: str, *, maximum: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise PluginContractError(f"{name} must be a number")
    converted = float(value)
    if not 0.0 < converted <= maximum:
        raise PluginContractError(f"{name} must be finite and in (0, {maximum:g}]")
    return converted


def _world_capture_config(value: object) -> _WorldCaptureConfig:
    if value is None:
        return _WorldCaptureConfig()
    if not isinstance(value, Mapping):
        raise PluginContractError("world_capture must be a mapping")
    unknown = sorted(set(value) - {"enabled", "geometry"})
    if unknown:
        raise PluginContractError(f"world_capture contains unknown field {unknown[0]!r}")
    enabled = value.get("enabled", False)
    geometry = value.get("geometry", False)
    if type(enabled) is not bool or type(geometry) is not bool:
        raise PluginContractError("world_capture.enabled and world_capture.geometry must be booleans")
    if geometry and not enabled:
        raise PluginContractError("world_capture.geometry requires world_capture.enabled: true")
    return _WorldCaptureConfig(enabled=enabled, geometry=geometry)


def _checkpoint_config(value: object) -> _CheckpointConfig | None:
    if value is None:
        return None
    if not isinstance(value, Mapping):
        raise PluginContractError("checkpoint must be a mapping")
    unknown = sorted(set(value) - {"enabled", "before_node", "path", "additional", "allow_simulation_wait"})
    if unknown:
        raise PluginContractError(f"checkpoint contains unknown field {unknown[0]!r}")
    enabled = value.get("enabled", False)
    if type(enabled) is not bool:
        raise PluginContractError("checkpoint.enabled must be a boolean")
    if not enabled:
        if set(value) != {"enabled"}:
            raise PluginContractError("disabled checkpoint config may contain only enabled: false")
        return None

    allow_simulation_wait = value.get("allow_simulation_wait", False)
    if type(allow_simulation_wait) is not bool:
        raise PluginContractError("checkpoint.allow_simulation_wait must be a boolean")

    def boundary(document: Mapping[str, object], prefix: str) -> _CheckpointBoundary:
        unknown_boundary = sorted(set(document) - {"before_node", "path"})
        if unknown_boundary:
            raise PluginContractError(f"{prefix} contains unknown field {unknown_boundary[0]!r}")
        before_node = document.get("before_node")
        path_value = document.get("path")
        if type(before_node) is not str or not before_node.strip() or before_node != before_node.strip():
            raise PluginContractError(f"{prefix}.before_node must be non-empty trimmed text")
        if type(path_value) is not str or not path_value.strip() or path_value != path_value.strip():
            raise PluginContractError(f"{prefix}.path must be non-empty trimmed text")
        path = Path(path_value).expanduser().resolve()
        if path.suffix.casefold() != ".fsc":
            raise PluginContractError(f"{prefix}.path must end in .fsc")
        return _CheckpointBoundary(before_node=before_node, path=path)

    primary = boundary(
        {
            "before_node": value.get("before_node"),
            "path": value.get("path"),
        },
        "checkpoint",
    )
    additional_value = value.get("additional", ())
    if not isinstance(additional_value, (list, tuple)):
        raise PluginContractError("checkpoint.additional must be a list")
    additional: list[_CheckpointBoundary] = []
    for index, item in enumerate(additional_value):
        if not isinstance(item, Mapping):
            raise PluginContractError(f"checkpoint.additional[{index}] must be a mapping")
        additional.append(boundary(item, f"checkpoint.additional[{index}]"))
    boundaries = (primary, *additional)
    if len({item.before_node for item in boundaries}) != len(boundaries):
        raise PluginContractError("checkpoint boundaries require unique before_node values")
    if len({item.path for item in boundaries}) != len(boundaries):
        raise PluginContractError("checkpoint boundaries require unique paths")
    return _CheckpointConfig(
        before_node=primary.before_node,
        path=primary.path,
        additional=tuple(additional),
        allow_simulation_wait=allow_simulation_wait,
    )


def _postprocess_config(value: object) -> _PostprocessConfig:
    if value is None:
        return _PostprocessConfig()
    if not isinstance(value, Mapping):
        raise PluginContractError("postprocess must be a mapping")
    unknown = sorted(
        set(value)
        - {
            "position_tolerance_m",
            "position_tolerance_rad",
            "accept_controller_settle_timeout",
        }
    )
    if unknown:
        raise PluginContractError(f"postprocess contains unknown field {unknown[0]!r}")
    accept_controller_settle_timeout = value.get("accept_controller_settle_timeout", False)
    if type(accept_controller_settle_timeout) is not bool:
        raise PluginContractError("postprocess.accept_controller_settle_timeout must be a boolean")
    return _PostprocessConfig(
        position_tolerance_m=_number_config(
            value.get("position_tolerance_m", 1.0e-3),
            "postprocess.position_tolerance_m",
            maximum=1.0,
        ),
        position_tolerance_rad=_number_config(
            value.get("position_tolerance_rad", 5.0e-2),
            "postprocess.position_tolerance_rad",
            maximum=math.pi,
        ),
        accept_controller_settle_timeout=accept_controller_settle_timeout,
    )


def _portable_diagnostic_text(value: str, budget: _DiagnosticSanitizationBudget) -> str:
    encoded = value.encode("utf-8", errors="replace")
    available = max(0, _CUROBO_PLAN_FAILURE_DIAGNOSTIC_TOTAL_TEXT_BYTE_LIMIT - budget.text_bytes)
    limit = min(_CUROBO_PLAN_FAILURE_DIAGNOSTIC_TEXT_BYTE_LIMIT, available)
    if not limit:
        budget.normalized = True
        return "<text-budget-exceeded>"
    if len(encoded) <= limit:
        budget.text_bytes += len(encoded)
        if encoded.decode("utf-8") != value:
            budget.normalized = True
        return encoded.decode("utf-8")
    budget.normalized = True
    prefix = encoded[:limit].decode("utf-8", errors="ignore")
    budget.text_bytes += len(prefix.encode("utf-8"))
    return f"{prefix}<truncated>"


def _json_safe_diagnostic_value(
    value: object,
    *,
    depth: int,
    budget: _DiagnosticSanitizationBudget,
) -> object:
    if depth > _CUROBO_PLAN_FAILURE_DIAGNOSTIC_DEPTH_LIMIT:
        budget.normalized = True
        return "<maximum-depth-exceeded>"
    if budget.nodes >= _CUROBO_PLAN_FAILURE_DIAGNOSTIC_NODE_LIMIT:
        budget.normalized = True
        return "<node-budget-exceeded>"
    budget.nodes += 1

    value_type = type(value)
    if value is None or value_type is bool:
        return value
    if value_type is int:
        integer = cast(int, value)
        if integer.bit_length() <= 4_096:
            return integer
        budget.normalized = True
        return f"<integer-bit-length:{integer.bit_length()}>"
    if value_type is float:
        number = cast(float, value)
        if math.isfinite(number):
            return number
        budget.normalized = True
        if math.isnan(number):
            return "nan"
        return "infinity" if number > 0.0 else "-infinity"
    if value_type is str:
        return _portable_diagnostic_text(cast(str, value), budget)
    if isinstance(value, StrEnum):
        budget.normalized = True
        return _portable_diagnostic_text(value.value, budget)
    if isinstance(value, Mapping):
        result: dict[str, object] = {}
        for index, (key, item) in enumerate(value.items()):
            if index >= _CUROBO_PLAN_FAILURE_DIAGNOSTIC_ITEM_LIMIT:
                budget.normalized = True
                break
            if type(key) is str:
                portable_key = _portable_diagnostic_text(key, budget)
            else:
                budget.normalized = True
                portable_key = f"<non-string-key:{type(key).__name__}>"
            if portable_key in result:
                budget.normalized = True
                portable_key = f"{portable_key}#{index}"
            result[portable_key] = _json_safe_diagnostic_value(
                item,
                depth=depth + 1,
                budget=budget,
            )
        return result
    if value_type in {list, tuple}:
        values = cast(list[object] | tuple[object, ...], value)
        if len(values) > _CUROBO_PLAN_FAILURE_DIAGNOSTIC_ITEM_LIMIT:
            budget.normalized = True
        return tuple(
            _json_safe_diagnostic_value(
                item,
                depth=depth + 1,
                budget=budget,
            )
            for item in values[:_CUROBO_PLAN_FAILURE_DIAGNOSTIC_ITEM_LIMIT]
        )

    budget.normalized = True
    return {"unsupported_type": _portable_diagnostic_text(value_type.__name__, budget)}


def _json_safe_diagnostics(diagnostics: Mapping[str, object]) -> tuple[dict[str, object], bool]:
    budget = _DiagnosticSanitizationBudget()
    value = _json_safe_diagnostic_value(diagnostics, depth=0, budget=budget)
    if type(value) is not dict:
        raise AssertionError("MotionPlanResult diagnostics did not normalize to a mapping")
    return cast(dict[str, object], value), budget.normalized


def _sha256_json(value: object) -> str:
    digest = hashlib.sha256()
    _update_sha256_json(digest, value)
    return digest.hexdigest()


def _mission_liquid_operation_scope(
    run_id: str,
    plugin_instance: str,
    action_ordinal: int,
    action_name: str,
    motion_name: str,
) -> str:
    scope_digest = _sha256_json(
        (
            "fastsim-mission-liquid-scope/1",
            run_id,
            plugin_instance,
            action_ordinal,
            action_name,
            motion_name,
        )
    )
    return f"mission-fill-{scope_digest}"


def _update_sha256_json(digest: _Digest, value: object) -> None:
    """Feed canonical JSON without materializing its complete string or bytes."""

    for chunk in _JSON_ENCODER.iterencode(value):
        digest.update(chunk.encode("utf-8"))


def _update_sha256_json_array(digest: _Digest, values: Iterable[object]) -> None:
    digest.update(b"[")
    batch: list[object] = []
    separator = b""
    for value in values:
        batch.append(value)
        if len(batch) < _JSON_HASH_BATCH_SIZE:
            continue
        payload = _JSON_ENCODER.encode(batch).encode("utf-8")
        digest.update(separator)
        digest.update(payload[1:-1])
        separator = b","
        batch.clear()
    if batch:
        payload = _JSON_ENCODER.encode(batch).encode("utf-8")
        digest.update(separator)
        digest.update(payload[1:-1])
    digest.update(b"]")


def _sha256_json_array(values: Iterable[object]) -> str:
    digest = hashlib.sha256()
    _update_sha256_json_array(digest, values)
    return digest.hexdigest()


def _pose_value(pose: Pose) -> tuple[object, ...]:
    return (
        pose.frame_id,
        tuple(pose.xyz_m),
        tuple(pose.quat_xyzw),
    )


def _scene_state_sha256(scene: SceneStateSnapshot) -> str:
    """Preserve the v1 evidence value while bounding serialization memory."""

    digest = hashlib.sha256()
    digest.update(b'{"articulations":')
    _update_sha256_json_array(
        digest,
        ((item.entity_id, item.joint_ids, item.positions, item.velocities) for item in scene.articulation_states),
    )
    digest.update(b',"attachments":')
    _update_sha256_json_array(digest, (item.attachment_id for item in scene.attachments))
    digest.update(b',"entities":')
    _update_sha256_json_array(digest, ((item.entity_id, _pose_value(item.pose)) for item in scene.entity_states))
    digest.update(b',"links":')
    _update_sha256_json_array(digest, ((item.link_id, _pose_value(item.pose)) for item in scene.link_states))
    digest.update(b"}")
    return digest.hexdigest()


def _frame_transforms_sha256(transforms: Iterable[TransformStamped]) -> str:
    return _sha256_json_array(
        (item.target_frame, item.source_frame, _pose_value(item.target_T_source)) for item in transforms
    )


def _geometry_transforms_sha256(transforms: Iterable[GeometryTransform]) -> str:
    return _sha256_json_array((item.geometry_id, _pose_value(item.world_pose)) for item in transforms)


def _geometry_resource_identity(ref: PlanningGeometryResourceRef) -> _GeometryResourceIdentity:
    return (
        ref.resource_ref_id,
        ref.geometry_id,
        ref.representation.value,
        ref.content_profile.value,
        ref.sha256,
        ref.catalog_revision,
        ref.geometry_revision,
    )


def _geometry_sample_identity(
    catalog: GeometryCatalogSnapshot,
    refs: tuple[PlanningGeometryResourceRef, ...],
) -> _GeometrySampleIdentity:
    """Identify the exact immutable catalog and resource-reference sequence."""

    return (
        catalog.run_id,
        catalog.plan_digest,
        catalog.generation,
        catalog.catalog_revision,
        catalog.geometry_revision,
        catalog.content_sha256,
        _sha256_json_array(_geometry_resource_identity(ref) for ref in refs),
    )


def _sample_geometry_resource_refs(
    catalog: GeometryCatalogSnapshot | None,
    refs: tuple[PlanningGeometryResourceRef, ...],
) -> tuple[PlanningGeometryResourceRef, ...]:
    """Choose bounded, deterministic coverage across entity/representation groups."""

    if not refs:
        return ()
    owner_by_geometry = {} if catalog is None else {entry.geometry_id: entry.entity_id for entry in catalog.entries}
    ranked = tuple(
        sorted(
            refs,
            key=lambda ref: (
                owner_by_geometry.get(ref.geometry_id, "").encode("utf-8"),
                ref.representation.value.encode("utf-8"),
                ref.geometry_id.encode("utf-8"),
            ),
        )
    )
    selected: list[PlanningGeometryResourceRef] = []
    selected_ids: set[str] = set()
    covered_groups: set[tuple[str, str]] = set()
    for ref in ranked:
        group = (owner_by_geometry.get(ref.geometry_id, ""), ref.representation.value)
        if group in covered_groups:
            continue
        selected.append(ref)
        selected_ids.add(ref.geometry_id)
        covered_groups.add(group)
        if len(selected) == _GEOMETRY_RESOURCE_SAMPLE_LIMIT:
            return tuple(selected)
    for ref in ranked:
        if ref.geometry_id in selected_ids:
            continue
        selected.append(ref)
        if len(selected) == _GEOMETRY_RESOURCE_SAMPLE_LIMIT:
            break
    return tuple(selected)


def _assert_configured_fluid_claims_available(
    owner: object,
    *,
    run_id: str,
    emitter_ids: Iterable[str],
) -> None:
    with _CONFIGURED_FLUID_CLAIM_LOCK:
        for emitter_id in emitter_ids:
            claimed = _CONFIGURED_FLUID_CLAIMS.get((run_id, emitter_id))
            if claimed is not None and claimed is not owner:
                raise PluginContractError(
                    f"configured fluid emitter {emitter_id!r} already has another Mission consumer in Run {run_id!r}"
                )


def _claim_configured_fluid_emitters(
    owner: object,
    *,
    run_id: str,
    emitter_ids: Iterable[str],
) -> tuple[tuple[str, str], ...]:
    keys = tuple((run_id, emitter_id) for emitter_id in emitter_ids)
    with _CONFIGURED_FLUID_CLAIM_LOCK:
        for key in keys:
            claimed = _CONFIGURED_FLUID_CLAIMS.get(key)
            if claimed is not None and claimed is not owner:
                raise PluginContractError(
                    f"configured fluid emitter {key[1]!r} already has another Mission consumer in Run {run_id!r}"
                )
        for key in keys:
            _CONFIGURED_FLUID_CLAIMS[key] = owner
    return keys


def _release_configured_fluid_emitters(owner: object, keys: Iterable[tuple[str, str]]) -> None:
    with _CONFIGURED_FLUID_CLAIM_LOCK:
        for key in keys:
            if _CONFIGURED_FLUID_CLAIMS.get(key) is owner:
                del _CONFIGURED_FLUID_CLAIMS[key]


def _program_units(task: AdmittedBlueprint) -> tuple[ExecutionUnit, ...]:
    """Static capability inventory; Blueprint control flow remains in its runtime."""

    return task.units


def _navigation_entry_motion(motion: NavigationMotion, positions: Mapping[str, float] | None = None) -> JointMotion:
    from .task.motions.models import MotionKind

    recovery = motion.entry_recovery
    if recovery is None:
        raise PluginContractError("navigation entry recovery is not configured")
    return JointMotion(
        name=f"{motion.name}-entry", kind=MotionKind.JOINTS, robot=motion.robot,
        solver_profile=recovery.solver_profile,
        joints=dict.fromkeys(motion.free_joints, 0.0) if positions is None else positions,
        withdrawal=True,
    )


def _capability_motions(action: ExecutionUnit) -> tuple[MotionConfig, ...]:
    """Inventory conditional recovery capabilities without executing extra effects."""
    return (*action.motion_list, *(
        _navigation_entry_motion(motion) for motion in action.motion_list
        if isinstance(motion, NavigationMotion) and motion.entry_recovery is not None
    ))


def _blueprint_requires_tick_notifications(blueprint: CompiledBlueprint) -> bool:
    """Require tick authority for continuous coverage in callable graphs."""

    pending = [blueprint]
    called: set[str] = set()
    while pending:
        graph = pending.pop()
        for node in graph.nodes.values():
            if node.kind == "evaluation" and node.config.get("mode") == "maintain":
                return True
            if node.kind in {"wait", "evaluation"} and cast(int, node.config.get("stable_ticks", 1)) > 1:
                return True
            if node.kind == "subgraph":
                graph_id = cast(str, node.config["graph"])
                if graph_id not in called:
                    called.add(graph_id)
                    pending.append(blueprint.subgraphs[graph_id])
    return False


def _payload_key(profile: str, link: str | None, object_id: str | None = None) -> str:
    key = profile if link is None else profile + "\0" + link
    return key if object_id is None else profile + "\0" + (link or "") + "\0" + object_id


def _payload_profile(key: str) -> str:
    return key.partition("\0")[0]


class MissionPlugin:
    """Execute an admitted Mission Blueprint through public services."""

    def __init__(self, binding: PluginBinding) -> None:
        if not isinstance(binding, PluginBinding):
            raise PluginContractError("FastSim Mission requires a canonical PluginBinding")
        expected_role = {PLUGIN_ID: "control_producer", EVALUATION_PLUGIN_ID: "data_consumer"}.get(binding.plugin_id)
        if expected_role is None or (binding.plugin_version, binding.role) != (PLUGIN_VERSION, expected_role):
            raise PluginContractError("FastSim Mission binding differs from its component contract")
        self._atomic_evaluation = None
        self._evaluation_only = binding.plugin_id == EVALUATION_PLUGIN_ID
        if binding.config.get("atomic_evaluation") is not None:
            if not self._evaluation_only:
                raise PluginContractError("atomic_evaluation requires the read-only Mission evaluation plugin")
            if any(
                binding.config.get(key) is not None for key in ("action_evaluation", "stage_recognition")
            ) or binding.config.get("physical_grasp_assist", {}).get("enabled", False):
                raise PluginContractError("atomic_evaluation cannot mix with another evaluation mode")
        if self._evaluation_only and set(binding.config) - {
            "blueprint",
            "stage_recognition",
            "physical_grasp_assist",
            "action_evaluation",
            "atomic_evaluation",
            "observations",
        }:
            raise PluginContractError("Mission evaluation accepts only blueprint, stage and grasp-assist settings")
        duration_s = _number_config(binding.config.get("motion_duration_s", 0.1), "motion_duration_s", maximum=60.0)
        timeout_s = _number_config(
            binding.config.get("motion_timeout_s", 30.0),
            "motion_timeout_s",
            maximum=3600.0,
        )
        try:
            solver_configuration = decode_solver_configuration(
                binding.config.get("solvers", {}),
                robots=binding.config.get("robots", {}),
            )
        except ValueError as error:
            raise PluginContractError(f"invalid Mission solver configuration: {error}") from error
        self._debug_draw = binding.config.get("debug_draw", True)
        if not isinstance(self._debug_draw, bool):
            raise PluginContractError("debug_draw must be a boolean")
        world_capture = _world_capture_config(binding.config.get("world_capture"))
        try:
            self._navigation_projection = NavigationProjectionBudget.from_document(
                binding.config.get("navigation_projection"),
            )
        except ValueError as error:
            raise PluginContractError(str(error)) from error
        checkpoint_config = _checkpoint_config(binding.config.get("checkpoint"))
        postprocess = _postprocess_config(binding.config.get("postprocess"))
        if postprocess.accept_controller_settle_timeout and not world_capture.enabled:
            raise PluginContractError(
                "postprocess.accept_controller_settle_timeout requires world_capture.enabled: true"
            )
        self._binding = binding
        self._timing_context: PluginRuntimeContext | None = None
        self._blueprint_settings = BlueprintSettings.from_document(binding.config.get("blueprint"))
        self._motion_duration_s = duration_s
        self._motion_timeout_s = timeout_s
        arm_capture_stale_retries = binding.config.get("arm_capture_stale_retries")
        if arm_capture_stale_retries is not None and (
            type(arm_capture_stale_retries) is not int
            or not 0 <= arm_capture_stale_retries <= 16
        ):
            raise PluginContractError("arm_capture_stale_retries must be an integer from 0 to 16")
        self._arm_capture_stale_retries = arm_capture_stale_retries
        self._solver_configuration = solver_configuration
        try:
            authored_limits: object = binding.config.get("trajectory_limits", {})
            if not isinstance(authored_limits, Mapping):
                raise TrajectoryError("INVALID_INPUT", "trajectory_limits must be an object")
            trajectory_limits = dict(authored_limits)
            for solver in solver_configuration.solvers:
                if solver.trajectory_limits is not None:
                    if solver.key in trajectory_limits:
                        raise TrajectoryError("INVALID_INPUT", f"duplicate trajectory limits for {solver.key!r}")
                    trajectory_limits[solver.key] = solver.trajectory_limits
            self._trajectory_profiles = decode_trajectory_profiles(trajectory_limits)
        except TrajectoryError as error:
            raise PluginContractError(f"invalid Mission trajectory_limits: {error}") from error
        self._world_capture = world_capture
        self._checkpoint_config = checkpoint_config
        self._settling = settling_policy(binding.config.get("settling"))
        self._pause_during_arm_planning = binding.config.get("pause_during_arm_planning", False)
        if type(self._pause_during_arm_planning) is not bool:
            raise PluginContractError("pause_during_arm_planning must be a boolean")
        self._planning_pause: PlanningPause | None = None
        self._settling_started = False
        self._settling_observations: ScopedObservationService | None = None
        self._carrier_observations: ScopedObservationService | None = None
        self._door_tick_observations: ScopedObservationService | None = None
        self._postprocess = postprocess
        self._preserve_drive_reference = binding.config.get("preserve_drive_reference", False)
        if type(self._preserve_drive_reference) is not bool:
            raise PluginContractError("preserve_drive_reference must be a boolean")
        self._preserve_direct_joint_reference = binding.config.get("preserve_direct_joint_reference", False)
        if type(self._preserve_direct_joint_reference) is not bool:
            raise PluginContractError("preserve_direct_joint_reference must be a boolean")
        self._direct_capture_geometry = world_capture.geometry
        self._run_id: str | None = None
        self._plan_digest: str | None = None
        self._navigation_debug_root: Path | None = None
        self._state = MissionPluginState.CREATED
        self._execution_state = MissionExecutionState.IDLE
        self._task: AdmittedBlueprint | None = None
        self._blueprint: BlueprintRuntime | None = None
        self._evaluation: SceneQueryEvaluationPort | None = None
        self._simulation_wait_port: SceneQueryEvidencePort | None = None
        self._action_evaluation: ActionEvaluationPort | None = None
        self._blueprint_scene_query: SceneQueryService | None = None
        self._blueprint_generation: int | None = None
        self._legacy_evaluation_finished = False
        self._blueprint_control: MissionControlServer | None = None
        self._blueprint_directory: Path | None = None
        self._blueprint_actions_completed = 0
        self._blueprint_motions_completed = 0
        self._blueprint_used_emitters: set[str] = set()
        self._blueprint_unsettled: set[str] = set()
        self._invocation_context: ContextVar[str | None] = ContextVar("mission_invocation", default=None)
        self._control: ScopedControlService | None = None
        self._planning: PlanningCaptureService | None = None
        self._scene_command: _SceneCommandExecutor | None = None
        self._attachment_entity_ids: dict[str, str] = {}
        self._curobo_attachment_selections: dict[str, CuroboAttachmentSelection] = {}
        self._logical_payload_fences: Counter[tuple[str, str]] = Counter()
        self._logical_payload_transitions: set[tuple[str, str]] = set()
        self._pose_entity_ids: dict[str, str] = {}
        self._fluid_source_entity_ids: dict[str, str] = {}
        self._configured_fluid_plans: dict[tuple[int, str], FluidEffectPlan] = {}
        self._configured_fluid_claim_keys: tuple[tuple[str, str], ...] = ()
        self._overlay_admissions: dict[tuple[int, str], MissionVisualizationOverlayAdmission] = {}
        self._fluid_tail: MissionFluidTail | None = None
        self._overlay_tail: MissionVisualizationOverlayTail | None = None
        self._events: _EventPublisher | None = None
        self._visualization: AlignmentVisualizationSink | None = None
        self._lifecycle: _RunLifecycle | None = None
        self._checkpoint: _CheckpointService | None = None
        self._checkpoint_context: PluginRuntimeContext | None = None
        self._blueprint_checkpoints: dict[tuple[str, ...], MissionCheckpoint] = {}
        self._checkpoint_boundaries: tuple[tuple[_CheckpointBoundary, int], ...] = ()
        self._resume_checkpoint_id: str | None = None
        self._resume_checkpoint_boundary: tuple[_CheckpointBoundary, int] | None = None
        self._resume_motion_count = 0
        self._motion_ordinal = 0
        self._navigation_groups: dict[str, str] = {}
        self._control_references = ControlReferences()
        self._targets: dict[tuple[str, str], _MissionTargetState] = {}
        self._arm_profile_targets: dict[tuple[str, str], _MissionTargetState] = {}
        self._curobo_profile_targets: dict[tuple[str, str], _MissionTargetState] = {}
        self._solver_backends = {solver.key: solver.backend for solver in solver_configuration.solvers}
        self._embedded_base_contracts: dict[str, _EmbeddedBaseContract] = {}
        self._planned_carrier_joints: dict[tuple[str, str, str], tuple[str, str, str]] = {}
        self._session: ScopedControlSession | None = None
        self._heartbeat: asyncio.Task[None] | None = None
        self._client: PluginClient | None = None
        self._solver_session: UniSolverSession | None = None
        self._entity_scales = NavigationEntityScales({})
        self._curobo_mesh_root: Path | None = None
        self._curobo_mesh_store: DirectoryMeshArtifactStore | None = None
        self._curobo_resource_mesh_cache = _ResourceMeshCache()
        self._wholebody_captures: dict[tuple[str, str, str], WholeBodyCapture] = {}
        self._curobo_projection_cache = _GeometryProjectionCache()
        self._curobo_alignment_alarms: dict[str, AlignmentAlarm] = {}
        self._curobo_alignment_hook: Callable[
            [str, AlignmentSample, AlignmentReport, AlignmentRenderData],
            None,
        ] = self._publish_curobo_alignment_sample
        self._navigation_world_builder = NavigationWorldBuilder(
            mesh_cache=self._curobo_resource_mesh_cache,
            projection_budget=self._navigation_projection,
        )
        self._next_navigation_context_revision = 0
        self._worker: asyncio.Task[MissionExecutionSummary] | None = None
        self._retained_thread_tasks: set[asyncio.Task[object]] = set()
        self._summary: MissionExecutionSummary | None = None
        self._completion_requested = False
        self._completion_receipt_error: str | None = None
        self._stop_reason: PluginStopReason | None = None
        self._world_capture_evidence: list[MissionWorldCaptureEvidence] = []
        self._geometry_sample_identity: _GeometrySampleIdentity | None = None
        self._geometry_sample_refs: tuple[PlanningGeometryResourceRef, ...] = ()

    @property
    def state(self) -> MissionPluginState:
        return self._state

    @property
    def execution_state(self) -> MissionExecutionState:
        return self._execution_state

    @property
    def summary(self) -> MissionExecutionSummary | None:
        return self._summary

    @property
    def solver_configuration(self) -> TaskSolverConfiguration:
        return self._solver_configuration

    @property
    def world_capture_evidence(self) -> tuple[MissionWorldCaptureEvidence, ...]:
        return tuple(self._world_capture_evidence)

    async def prepare(self, context: PluginRuntimeContext) -> None:
        if self._state is not MissionPluginState.CREATED:
            raise PluginContractError("FastSim Mission prepare may run exactly once")
        if type(context) is not PluginRuntimeContext or context.binding != self._binding:
            raise PluginContractError("FastSim Mission runtime context differs from the factory binding")
        atomic_config = self._binding.config.get("atomic_evaluation")
        if atomic_config is not None:
            from .evaluation.atomic_observer import AtomicEvaluationObserver

            self._atomic_evaluation = AtomicEvaluationObserver(thaw_value(atomic_config))
            await self._atomic_evaluation.prepare(context)
            self._run_id = context.run_id
            self._plan_digest = context.plan_digest
            self._state = MissionPluginState.PREPARED
            self._execution_state = MissionExecutionState.READY
            return
        scenario = context.services.require(SCENARIO_READ_SERVICE_KEY)
        if not isinstance(scenario, ScenarioReadService) or scenario.service_id != SCENARIO_READ_SERVICE_ID:
            raise PluginContractError("scenario.read has an incompatible public contract")
        identity = scenario.identity()
        if (identity.run_id, identity.plan_digest) != (context.run_id, context.plan_digest):
            raise PluginContractError("Scenario identity differs from the Mission runtime context")
        self._timing_context = context
        scene = scenario.get(ScenarioSection.SCENE)
        behavior = scenario.get(ScenarioSection.BEHAVIOR)
        if type(scene) is not FrozenDict or type(behavior) is not FrozenDict:
            raise PluginContractError("FastSim Mission requires locked scene and behavior mappings")
        evaluation_document = scenario.get(ScenarioSection.EVALUATION)
        evaluation_program = (
            None if evaluation_document is None else EvaluationProgram.from_document(thaw_value(evaluation_document))
        )
        if set(behavior) != {"task"}:
            raise PluginContractError("Blueprint behavior must contain exactly the task field")
        descriptors = (
            {}
            if evaluation_program is None
            else {
                key: {
                    "value_type": "boolean" if spec.kind == "attachment" else "number",
                    "has_score": spec.score is not None,
                    "has_pass": spec.kind == "attachment" or spec.tolerance is not None,
                }
                for key, spec in evaluation_program.metrics.items()
            }
        )
        stage_document = self._binding.config.get("stage_recognition")
        action_evaluation_document = self._binding.config.get("action_evaluation")
        grasp_assist_document = self._binding.config.get("physical_grasp_assist")
        grasp_assist_settings = (
            None
            if grasp_assist_document is None
            else GraspAssistSettings.from_document(thaw_value(grasp_assist_document))
        )
        if grasp_assist_settings is not None and (
            not self._evaluation_only or (stage_document is None and action_evaluation_document is None)
        ):
            raise PluginContractError("physical_grasp_assist requires read-only Mission evaluation")
        if stage_document is not None:
            if evaluation_program is None:
                raise PluginContractError("stage_recognition requires scenario.evaluation")
            for key in stage_document.get("stages", {}):
                metric_id = f"stage_{key}_completed"
                if metric_id in descriptors:
                    raise PluginContractError("stage metric collides with authored metric")
                descriptors[metric_id] = {"value_type": "boolean", "has_score": False, "has_pass": True}
        task_document = thaw_value(behavior["task"])
        if action_evaluation_document is not None:
            task_document = expand_actors(task_document)
        compiled = compile_blueprint(task_document, metric_descriptors=descriptors)
        if action_evaluation_document is not None:
            if not self._evaluation_only or stage_document is not None:
                raise PluginContractError(
                    "action_evaluation requires the read-only Mission plugin without stage_recognition"
                )
            if evaluation_program is None:
                raise PluginContractError("action_evaluation requires scenario.evaluation")
            if compiled.has_checkpoints:
                raise PluginContractError("read-only action evaluation cannot resume checkpoints")
            if not compiled.leaves:
                raise PluginContractError("action_evaluation requires authored Action nodes")
            scene_query = context.services.require(SCENE_QUERY_SERVICE_KEY)
            if not isinstance(scene_query, SceneQueryService) or scene_query.service_id != SCENE_QUERY_SERVICE_ID:
                raise PluginContractError("scene.query has an incompatible public contract")
            events = context.services.require("event.publish")
            if getattr(events, "service_id", None) != EVENT_PUBLISH_SERVICE_ID or not callable(
                getattr(events, "publish", None)
            ):
                raise PluginContractError("event.publish has an incompatible public contract")
            lifecycle = context.services.require(RUN_LIFECYCLE_SERVICE_KEY)
            if getattr(lifecycle, "service_id", None) != RUN_LIFECYCLE_SERVICE_ID or not callable(
                getattr(lifecycle, "request_completion", None)
            ):
                raise PluginContractError("run.lifecycle has an incompatible public contract")
            self._events = cast(_EventPublisher, events)
            self._lifecycle = cast(_RunLifecycle, lifecycle)
            self._action_evaluation = ActionEvaluationPort(
                compiled,
                thaw_value(scene),
                scene_query,
                program=evaluation_program,
                document=thaw_value(action_evaluation_document),
                publish=self._publish,
                run_id=context.run_id,
            )
            if grasp_assist_settings is not None:
                scene_command = context.services.require(SCENE_COMMAND_SERVICE_KEY)
                if getattr(scene_command, "service_id", None) != SCENE_COMMAND_SERVICE_ID or not callable(
                    getattr(scene_command, "execute", None)
                ):
                    raise PluginContractError("scene.command has an incompatible public contract")
                self._action_evaluation.assist = PhysicalGraspAssist(
                    grasp_assist_settings,
                    scene_query.catalog(),
                    scene_command,
                    self._publish,
                    run_id=context.run_id,
                )
            self._action_evaluation.directory = (
                self._blueprint_settings.artifact_directory or Path(tempfile.gettempdir()) / "fastsim-mission"
            ) / context.run_id
            self._blueprint_directory = self._action_evaluation.directory
            self._state = MissionPluginState.PREPARED
            self._execution_state = MissionExecutionState.READY
            return
        if stage_document is not None and (compiled.has_checkpoints or self._checkpoint_config is not None):
            raise PluginContractError("stage orchestration requires a fresh run; checkpoint resume is not supported")
        if self._evaluation_only and (compiled.leaves or compiled.has_checkpoints):
            raise PluginContractError("read-only Mission cannot admit Action, Motion, or checkpoint execution")
        if self._settling is not None and compiled.linear_action_nodes(allow_simulation_wait=True) is None:
            raise PluginContractError("Action settling requires a sequential Action Blueprint")
        task = admit_blueprint(compiled)
        if compiled.has_simulation_wait:
            wait_scene = context.services.require(SCENE_QUERY_SERVICE_KEY)
            wait_observations = context.services.require('observations')
            if (not isinstance(wait_scene, SceneQueryService)
                    or not isinstance(wait_observations, ScopedObservationService)):
                raise PluginContractError('Simulation waiting requires public scene.query and observations')
            self._simulation_wait_port = SceneQueryEvidencePort(
                wait_scene, observations=wait_observations, expected_run_id=context.run_id)
        if evaluation_program is not None:
            scene_query = context.services.require(SCENE_QUERY_SERVICE_KEY)
            if not isinstance(scene_query, SceneQueryService) or scene_query.service_id != SCENE_QUERY_SERVICE_ID:
                raise PluginContractError("scene.query has an incompatible public contract")
            requires_ticks = isinstance(task, AdmittedBlueprint) and _blueprint_requires_tick_notifications(
                task.blueprint
            )
            observations = context.services.require("observations") if requires_ticks else None
            if observations is not None and (
                not isinstance(observations, ScopedObservationService)
                or observations.service_id != OBSERVATION_SERVICE_ID
            ):
                raise PluginContractError("observations has an incompatible public contract")
            if stage_document is None:
                self._evaluation = SceneQueryEvaluationPort(
                    evaluation_program,
                    scene_query,
                    observations=observations,
                    expected_run_id=context.run_id,
                )
            else:
                self._evaluation = StageEvaluationPort(
                    evaluation_program,
                    scene_query,
                    observations=observations,
                    expected_run_id=context.run_id,
                    document=thaw_value(stage_document),
                    publish=self._publish,
                )
        if isinstance(task, AdmittedBlueprint) and task.units:
            direct_scene_query = context.services.require(SCENE_QUERY_SERVICE_KEY)
            if (
                not isinstance(direct_scene_query, SceneQueryService)
                or direct_scene_query.service_id != SCENE_QUERY_SERVICE_ID
            ):
                raise PluginContractError("Blueprint physical execution requires the public scene.query contract")
            self._blueprint_scene_query = direct_scene_query
            if any(isinstance(motion, RevoluteDoorMotion) and motion.handoff is not None
                   and motion.handoff.order == "release_then_enter"
                   for unit in task.units for motion in unit.motion_list):
                door_observations = context.services.require("observations")
                if (not isinstance(door_observations, ScopedObservationService)
                        or door_observations.service_id != OBSERVATION_SERVICE_ID):
                    raise PluginContractError("serial door waiting requires the public observations contract")
                self._door_tick_observations = door_observations
            if self._settling is not None:
                tick_observations = context.services.require("observations")
                if not isinstance(tick_observations, ScopedObservationService):
                    raise PluginContractError("Action settling requires observations")
                self._settling_observations = tick_observations
        attachment_aliases = self._task_attachment_aliases(task)
        has_physical_attachment = grasp_assist_settings is not None or any(
            isinstance(motion, PhysicalAttachmentMotion)
            for action in _program_units(task)
            for motion in action.motion_list
        )
        attachment_entity_ids = self._resolve_attachment_entity_ids(scene, attachment_aliases)
        pose_aliases = self._task_pose_aliases(task)
        pose_entity_ids = self._resolve_pose_entity_ids(scene, pose_aliases)
        fluid_source_aliases = self._task_fluid_source_aliases(task)
        fluid_source_entity_ids = self._resolve_fluid_source_entity_ids(scene, fluid_source_aliases)
        fluid_motions = tuple(
            motion
            for action in _program_units(task)
            for motion in action.motion_list
            if isinstance(motion, FluidMotion)
        )
        uses_particle_emitter = any(
            motion.effect.renderer is FluidEffectRenderer.PARTICLE_EMITTER for motion in fluid_motions
        )
        uses_visualization_overlay = any(
            motion.effect.renderer is FluidEffectRenderer.VISUALIZATION_OVERLAY for motion in fluid_motions
        )
        configured_fluid_plans: dict[tuple[int, str], FluidEffectPlan] = {}
        overlay_admissions: dict[tuple[int, str], MissionVisualizationOverlayAdmission] = {}
        configured_emitter_actions: dict[str, str] = {}
        for action_ordinal, action in enumerate(_program_units(task), start=1):
            for motion in action.motion_list:
                if not isinstance(motion, FluidMotion):
                    continue
                effect = motion.effect
                operation_scope = _mission_liquid_operation_scope(
                    context.run_id,
                    self._binding.instance,
                    action_ordinal,
                    action.name,
                    motion.name,
                )
                if type(effect) is ConfiguredFluidEffect:
                    owner = f"{action.name}.{motion.name}"
                    previous_action = configured_emitter_actions.get(effect.emitter_id)
                    if previous_action is not None:
                        raise PluginContractError(
                            f"Mission configured fluid emitter {effect.emitter_id!r} is referenced by both "
                            f"{previous_action!r} and {owner!r}"
                        )
                    configured_emitter_actions[effect.emitter_id] = owner
                    try:
                        configured_fluid_plans[(action_ordinal, motion.name)] = compile_configured_fluid_effect(
                            effect,
                            operation_scope=operation_scope,
                            plan_digest=context.plan_digest,
                            scenario_digest=identity.scenario_digest,
                            scene=scene,
                        )
                    except (TypeError, ValueError) as error:
                        raise PluginContractError(
                            f"Mission configured FluidMotion {owner!r} failed admission: {error}"
                        ) from error
                    continue
                if (
                    type(effect) is not VisualFillEffect
                    or effect.renderer is not FluidEffectRenderer.VISUALIZATION_OVERLAY
                ):
                    raise PluginContractError("Mission FluidMotion has an unsupported closed variant")
                try:
                    admission = admit_visualization_overlay_effect(
                        effect,
                        action_name=action.name,
                        action_ordinal=action_ordinal,
                        motion_name=motion.name,
                        operation_scope=operation_scope,
                        entity_aliases=fluid_source_entity_ids,
                        timeout_s=self._motion_timeout_s,
                    )
                except (TypeError, ValueError, VisualizationOverlayExecutionError) as error:
                    raise PluginContractError(
                        f"Mission visualization overlay FluidMotion {action.name!r}.{motion.name!r} "
                        f"failed admission: {error}"
                    ) from error
                overlay_admissions[(action_ordinal, motion.name)] = admission
        configured_emitter_ids = tuple(plan.emitter_id for plan in configured_fluid_plans.values())
        _assert_configured_fluid_claims_available(
            self,
            run_id=context.run_id,
            emitter_ids=configured_emitter_ids,
        )
        profile_roles = self._solver_profile_roles(task)
        navigation_profiles = tuple(
            profile for profile, role in profile_roles.items() if role is TaskSolverRole.NAVIGATION
        )
        arm_profiles = tuple(profile for profile, role in profile_roles.items() if role is TaskSolverRole.ARM)
        curobo_arm_profiles = tuple(
            profile for profile in arm_profiles if self._solver_backends.get(profile) == "curobo"
        )
        if profile_roles:
            try:
                entity_scales = decode_navigation_entity_scales(scene)
            except NavigationScaleError as error:
                qualifier = "navigation" if navigation_profiles else "arm planning"
                raise PluginContractError(f"invalid locked Scene {qualifier} scale facts: {error}") from error
            self._entity_scales = entity_scales
        if navigation_profiles:
            self._navigation_world_builder = NavigationWorldBuilder(
                entity_scales,
                mesh_cache=self._curobo_resource_mesh_cache,
                projection_budget=self._navigation_projection,
            )
        capture_enabled = (
            self._world_capture.enabled or bool(profile_roles) or bool(attachment_aliases) or bool(fluid_motions)
        )
        targets: ScopedControlTargetService | None = None
        control: ScopedControlService | None = None
        if not self._evaluation_only:
            required_targets = context.services.require("control.targets")
            if (
                not isinstance(required_targets, ScopedControlTargetService)
                or required_targets.service_id != CONTROL_TARGET_SERVICE_ID
            ):
                raise PluginContractError("control.targets has an incompatible public contract")
            targets = required_targets
            required_control = context.services.require("control")
            if (
                not isinstance(required_control, ScopedControlService)
                or required_control.service_id != CONTROL_SERVICE_ID
            ):
                raise PluginContractError("control has an incompatible public contract")
            control = required_control
        fluid_emitters = context.services.require(FLUID_EMITTER_SERVICE_KEY) if uses_particle_emitter else None
        if fluid_emitters is not None and (
            getattr(fluid_emitters, "service_id", None) != FLUID_EMITTER_SERVICE_ID
            or not callable(getattr(fluid_emitters, "start", None))
            or not callable(getattr(fluid_emitters, "status", None))
            or not callable(getattr(fluid_emitters, "stop", None))
            or not callable(getattr(fluid_emitters, "set_enabled", None))
        ):
            raise PluginContractError("fluid.emitters has an incompatible public contract")
        scene_command = context.services.require(SCENE_COMMAND_SERVICE_KEY) if has_physical_attachment else None
        if scene_command is not None and (
            getattr(scene_command, "service_id", None) != SCENE_COMMAND_SERVICE_ID
            or not callable(getattr(scene_command, "execute", None))
        ):
            raise PluginContractError("scene.command has an incompatible public contract")
        if grasp_assist_settings is not None:
            if not isinstance(self._evaluation, StageEvaluationPort) or scene_command is None:
                raise PluginContractError("physical_grasp_assist requires the stage observer and scene.command")
            self._evaluation.assist = PhysicalGraspAssist(
                grasp_assist_settings,
                scene_query.catalog(),
                scene_command,
                self._publish,
                run_id=context.run_id,
            )
        planning = (
            context.services.require(PLANNING_CAPTURE_SERVICE_KEY)
            if profile_roles or attachment_aliases or fluid_motions
            else None
        )
        if planning is not None and (
            not isinstance(planning, PlanningCaptureService) or planning.service_id != PLANNING_CAPTURE_SERVICE_ID
        ):
            raise PluginContractError("planning.capture has an incompatible public contract")
        events = context.services.require("event.publish")
        if getattr(events, "service_id", None) != EVENT_PUBLISH_SERVICE_ID or not callable(
            getattr(events, "publish", None)
        ):
            raise PluginContractError("event.publish has an incompatible public contract")
        visualization = (
            context.services.require(VISUALIZATION_SERVICE_KEY)
            if curobo_arm_profiles or uses_visualization_overlay
            else None
        )
        if visualization is not None:
            invalid_visualization = getattr(
                visualization, "service_id", None
            ) != VISUALIZATION_SERVICE_ID or not callable(getattr(visualization, "publish", None))
            if curobo_arm_profiles:
                invalid_visualization = (
                    invalid_visualization
                    or not callable(getattr(visualization, "metric", None))
                    or not callable(getattr(visualization, "event", None))
                )
            if uses_visualization_overlay:
                invalid_visualization = invalid_visualization or not callable(getattr(visualization, "clear", None))
            if invalid_visualization:
                raise PluginContractError("visualization has an incompatible public contract")
        lifecycle = context.services.require(RUN_LIFECYCLE_SERVICE_KEY)
        if getattr(lifecycle, "service_id", None) != RUN_LIFECYCLE_SERVICE_ID or not callable(
            getattr(lifecycle, "request_completion", None)
        ):
            raise PluginContractError("run.lifecycle has an incompatible public contract")
        checkpoint = (
            context.services.require(CHECKPOINT_SERVICE_KEY)
            if self._checkpoint_config is not None or compiled.has_checkpoints
            else None
        )
        if checkpoint is not None and (
            getattr(checkpoint, "service_id", None) != CHECKPOINT_SERVICE_ID
            or not callable(getattr(checkpoint, "create", None))
            or not callable(getattr(checkpoint, "save", None))
            or not callable(getattr(checkpoint, "load", None))
            or (self._checkpoint_config is not None and not callable(getattr(lifecycle, "subscribe", None)))
        ):
            raise PluginContractError("checkpoint has an incompatible public contract")
        if compiled.has_checkpoints and not callable(getattr(checkpoint, "restore", None)):
            raise PluginContractError("checkpoint requires the public restore operation")
        checkpoint_boundaries = self._checkpoint_actions(task)
        resume_checkpoint_id = (
            None if self._checkpoint_config is None else self._startup_checkpoint_id(cast(_RunLifecycle, lifecycle))
        )
        resume_motion_count = 0
        resumed_curobo_attachments: dict[str, CuroboAttachmentSelection] = {}
        if resume_checkpoint_id is not None:
            if checkpoint is None or self._checkpoint_config is None or not checkpoint_boundaries:
                raise PluginContractError(
                    "Mission cannot resume a startup checkpoint without a configured checkpoint boundary"
                )
            resume_boundary: tuple[_CheckpointBoundary, int] | None = None
            for configured_boundary in checkpoint_boundaries:
                boundary_config, _ = configured_boundary
                if not boundary_config.path.is_file():
                    continue
                handle = await cast(_CheckpointService, checkpoint).load(boundary_config.path)
                if handle.checkpoint_id == resume_checkpoint_id:
                    resume_boundary = configured_boundary
                    break
            if resume_boundary is None:
                raise PluginContractError("startup checkpoint identity differs from all Mission checkpoint paths")
            checkpoint_action_ordinal = resume_boundary[1]
            resume_motion_count, resumed_curobo_attachments = self._resume_prefix_state(
                task,
                checkpoint_action_ordinal,
                attachment_entity_ids,
                compound_profiles=frozenset(
                    item.key for item in self._solver_configuration.solvers
                    if isinstance(item.config, CuroboConfig) and item.config.compound_payloads
                ),
            )
        else:
            resume_boundary = None
        if targets is not None:
            self._navigation_groups, self._targets = self._preflight_targets(
                task,
                targets,
                scene,
                require_locked_positions=not capture_enabled and not isinstance(task, AdmittedBlueprint),
            )
        solver_session = await self._prepare_solver_session_async(task) if profile_roles else None
        if solver_session is not None:
            try:
                if targets is None:
                    raise PluginContractError("solver execution requires control targets")
                self._validate_arm_solver_targets(task, solver_session, targets)
                if any(self._solver_backends.get(key[0]) == "curobo" for key in self._planned_carrier_joints):
                    carrier_observations = context.services.require("observations")
                    if not isinstance(carrier_observations, ScopedObservationService):
                        raise PluginContractError("Planned carrier history requires observations")
                    self._carrier_observations = carrier_observations
            except BaseException:
                solver_session.close()
                raise
        if capture_enabled:
            try:
                self._client = PluginClient(context)
            except Exception as error:
                if solver_session is not None:
                    solver_session.close()
                raise PluginContractError(
                    "Mission live planning requires the public planning.capture, control, and control.targets services"
                ) from error
        if self._pause_during_arm_planning:
            if not capture_enabled:
                raise PluginContractError("paused arm planning requires world_capture.enabled")
            self._planning_pause = PlanningPause(context.services.require("physics.pause"))
        self._solver_session = solver_session
        self._direct_capture_geometry = self._world_capture.geometry
        self._run_id = context.run_id
        self._plan_digest = context.plan_digest
        if navigation_profiles:
            run_token = hashlib.sha256(context.run_id.encode("utf-8")).hexdigest()[:16]
            self._navigation_debug_root = Path(tempfile.gettempdir()).resolve() / "fastsim-navigation-debug" / run_token
        if curobo_arm_profiles:
            run_token = hashlib.sha256(context.run_id.encode("utf-8")).hexdigest()[:16]
            self._curobo_mesh_root = Path(tempfile.gettempdir()).resolve() / "fastsim-curobo-mesh" / run_token
        try:
            configured_fluid_claim_keys = _claim_configured_fluid_emitters(
                self,
                run_id=context.run_id,
                emitter_ids=configured_emitter_ids,
            )
        except BaseException as error:
            if self._client is not None:
                try:
                    await self._client.close()
                except BaseException as close_error:
                    error.add_note(f"Mission client cleanup after fluid claim failure also failed: {close_error}")
                self._client = None
            if solver_session is not None:
                try:
                    solver_session.close()
                except BaseException as close_error:
                    error.add_note(f"Mission solver cleanup after fluid claim failure also failed: {close_error}")
            raise
        self._task = task
        self._control = control
        self._planning = planning
        self._scene_command = cast(_SceneCommandExecutor | None, scene_command)
        self._attachment_entity_ids = attachment_entity_ids
        self._pose_entity_ids = pose_entity_ids
        self._fluid_source_entity_ids = fluid_source_entity_ids
        self._configured_fluid_plans = configured_fluid_plans
        self._configured_fluid_claim_keys = configured_fluid_claim_keys
        self._overlay_admissions = overlay_admissions
        self._events = cast(_EventPublisher, events)
        self._fluid_tail = (
            None if fluid_emitters is None else MissionFluidTail(cast(FluidEmitterPort, fluid_emitters), self._publish)
        )
        self._overlay_tail = (
            None
            if not uses_visualization_overlay
            else MissionVisualizationOverlayTail(cast(VisualizationOverlayPort, visualization), self._publish)
        )
        self._visualization = cast(AlignmentVisualizationSink | None, visualization)
        self._lifecycle = cast(_RunLifecycle, lifecycle)
        self._checkpoint = cast(_CheckpointService | None, checkpoint)
        self._checkpoint_context = context if compiled.has_checkpoints else None
        self._checkpoint_boundaries = checkpoint_boundaries
        self._resume_checkpoint_id = resume_checkpoint_id
        self._resume_checkpoint_boundary = resume_boundary
        self._resume_motion_count = resume_motion_count
        self._curobo_attachment_selections = resumed_curobo_attachments
        if isinstance(task, AdmittedBlueprint):
            if self._blueprint_settings.require_evaluation_pass and (
                evaluation_program is None
                or not evaluation_program.report_enabled
                or not evaluation_program.aggregate.require_pass
            ):
                raise PluginContractError("require_evaluation_pass requires explicit aggregate pass criteria")
            execution_id = uuid4().hex
            self._blueprint_directory = (
                self._blueprint_settings.artifact_directory or Path(tempfile.gettempdir()) / "fastsim-mission"
            ) / execution_id
            if isinstance(self._evaluation, StageEvaluationPort):
                self._evaluation.score_report_directory = self._blueprint_directory
            self._blueprint = BlueprintRuntime(
                task.blueprint,
                _BlueprintDriver(self, task),
                ControlIdentity(
                    context.run_id, self._binding.instance, context.plan_digest, task.blueprint.digest, execution_id
                ),
                evaluation=self._evaluation,
                inputs=self._blueprint_settings.inputs,
                require_evaluation_pass=self._blueprint_settings.require_evaluation_pass,
                on_event=self._publish_blueprint_event,
            )
        if self._resume_checkpoint_boundary is not None:
            assert self._blueprint is not None
            assert self._checkpoint_config is not None
            self._blueprint.resume_before_node(
                self._resume_checkpoint_boundary[0].before_node,
                allow_simulation_wait=self._checkpoint_config.allow_simulation_wait,
            )
            self._motion_ordinal = self._resume_motion_count
            self._blueprint_motions_completed = self._resume_motion_count
            self._blueprint_actions_completed = self._resume_checkpoint_boundary[1] - 1
        self._state = MissionPluginState.PREPARED
        self._execution_state = MissionExecutionState.READY

    async def start(self) -> None:
        if self._atomic_evaluation is not None:
            if self._state is not MissionPluginState.PREPARED:
                raise PluginContractError("Atomic observer requires successful prepare")
            await self._atomic_evaluation.start()
            self._worker = self._atomic_evaluation.task
            self._state = MissionPluginState.STARTED
            self._execution_state = MissionExecutionState.RUNNING
            return
        if self._action_evaluation is not None:
            if self._state is not MissionPluginState.PREPARED:
                raise PluginContractError("Mission action observer requires successful prepare")
            self._state = MissionPluginState.STARTED
            self._execution_state = MissionExecutionState.RUNNING
            self._worker = asyncio.create_task(self._run_action_observer(), name="fastsim-mission:action-observer")
            return
        if (
            self._state is not MissionPluginState.PREPARED
            or self._task is None
            or (not self._evaluation_only and self._control is None)
        ):
            raise PluginContractError("FastSim Mission start requires successful prepare")
        self._state = MissionPluginState.STARTED
        self._execution_state = MissionExecutionState.RUNNING
        self._worker = asyncio.create_task(
            self._run_task(self._task, self._control),
            name=f"fastsim-mission:{self._binding.instance}:task",
        )

    def _checkpoint_actions(
        self,
        task: AdmittedBlueprint,
    ) -> tuple[tuple[_CheckpointBoundary, int], ...]:
        config = self._checkpoint_config
        if config is None:
            return ()
        order = task.blueprint.linear_action_nodes(allow_simulation_wait=config.allow_simulation_wait)
        if order is None:
            raise PluginContractError(
                "checkpoints require a stateless serial Action graph; concurrent or data-dependent graphs "
                "need matching global workflow state"
            )
        action_order = tuple(node_id for node_id in order if task.blueprint.nodes[node_id].kind == "action")
        resolved: list[tuple[_CheckpointBoundary, int]] = []
        for boundary in config.boundaries:
            matches = tuple(
                ordinal for ordinal, node_id in enumerate(action_order, start=1) if node_id == boundary.before_node
            )
            if len(matches) != 1:
                raise PluginContractError(
                    f"checkpoint before_node {boundary.before_node!r} must identify exactly one Mission Action"
                )
            resolved.append((boundary, matches[0]))
        ordinals = tuple(ordinal for _, ordinal in resolved)
        if ordinals != tuple(sorted(ordinals)):
            raise PluginContractError("checkpoint boundaries must follow Mission Action order")
        return tuple(resolved)

    @staticmethod
    def _startup_checkpoint_id(lifecycle: _RunLifecycle) -> str | None:
        subscription = lifecycle.subscribe(capacity=256, replay_history=True)
        get = getattr(subscription, "get", None)
        close = getattr(subscription, "close", None)
        if not callable(get) or not callable(close):
            raise PluginContractError("run.lifecycle checkpoint replay has an incompatible subscription")
        restored_ids: list[str] = []
        try:
            while True:
                try:
                    event = get(timeout=0.0)
                except TimeoutError:
                    break
                if getattr(event, "event_kind", None) != "checkpoint_restored":
                    continue
                details = getattr(event, "details", None)
                if not isinstance(details, Mapping) or details.get("initial_commit") is not True:
                    continue
                checkpoint_id = details.get("checkpoint_id")
                if type(checkpoint_id) is not str or not checkpoint_id:
                    raise PluginContractError("startup checkpoint lifecycle event has an invalid identity")
                restored_ids.append(checkpoint_id)
        finally:
            close()
        if len(restored_ids) > 1:
            raise PluginContractError("startup lifecycle contains multiple checkpoint restore identities")
        return None if not restored_ids else restored_ids[0]

    @staticmethod
    def _resume_prefix_state(
        task: AdmittedBlueprint,
        checkpoint_action_ordinal: int,
        attachment_entity_ids: Mapping[str, str],
        *,
        compound_profiles: frozenset[str] = frozenset(),
    ) -> tuple[int, dict[str, CuroboAttachmentSelection]]:
        motion_count = 0
        selections: dict[str, CuroboAttachmentSelection] = {}
        for action_ordinal, action in enumerate(_program_units(task), start=1):
            if action_ordinal >= checkpoint_action_ordinal:
                break
            for motion in action.motion_list:
                motion_count += 1
                if not isinstance(motion, CuroboAttachmentMotion):
                    continue
                entity_id = attachment_entity_ids.get(motion.object)
                if entity_id is None:
                    raise PluginContractError(
                        f"checkpoint prefix attachment object {motion.object!r} has no resolved entity"
                    )
                key = _payload_key(
                    motion.solver_profile, motion.link,
                    entity_id if motion.solver_profile in compound_profiles else None,
                )
                current = selections.get(key)
                if motion.operation is AttachmentOperation.ATTACH:
                    if current is not None:
                        raise PluginContractError(
                            f"checkpoint prefix attaches more than one payload to {motion.solver_profile!r}"
                        )
                    selections[key] = CuroboAttachmentSelection(entity_id, motion.link)
                else:
                    if current is None or current.object_entity_id != entity_id:
                        raise PluginContractError(
                            f"checkpoint prefix detaches an unavailable payload from {motion.solver_profile!r}"
                        )
                    selections.pop(key)
        return motion_count, selections

    async def _save_checkpoint_before_node(
        self,
        action: ActionConfig,
        action_ordinal: int,
        boundary: _CheckpointBoundary,
    ) -> None:
        checkpoint = self._checkpoint
        if checkpoint is None or self._events is None:
            raise PluginContractError("Mission checkpoint boundary lost its prepared service")
        handle = await checkpoint.create()
        saved = await checkpoint.save(handle, boundary.path)
        if saved != boundary.path:
            raise PluginContractError("checkpoint service saved outside the configured canonical path")
        self._publish(
            "mission.checkpoint.created",
            {
                "checkpoint_id": handle.checkpoint_id,
                "before_node": boundary.before_node,
                "action_ordinal": action_ordinal,
                "source_generation": handle.source_generation,
                "source_tick": handle.source_tick,
                "source_sim_time_s": handle.source_sim_time_s,
                "capture_record_sequence": handle.capture_record_sequence,
            },
        )

    @staticmethod
    def _navigation_solver_profiles(task: AdmittedBlueprint) -> tuple[str, ...]:
        return tuple(
            sorted(
                {
                    motion.solver_profile
                    for action in _program_units(task)
                    for motion in action.motion_list
                    if isinstance(motion, NavigationMotion) and motion.solver_profile is not None
                }
            )
        )

    @staticmethod
    def _solver_profile_roles(task: AdmittedBlueprint) -> dict[str, TaskSolverRole]:
        roles: dict[str, TaskSolverRole] = {}
        for action in _program_units(task):
            for motion in _capability_motions(action):
                profile = getattr(motion, "solver_profile", None)
                if profile is None:
                    continue
                role = (
                    TaskSolverRole.NAVIGATION
                    if isinstance(motion, NavigationMotion)
                    else TaskSolverRole.WHOLEBODY
                    if (isinstance(motion, RevoluteDoorMotion)
                        or (isinstance(motion, PoseMotion) and motion.contact_exit is not None))
                    else TaskSolverRole.ARM
                )
                previous = roles.setdefault(profile, role)
                if previous is not role:
                    raise PluginContractError(
                        f"solver profile {profile!r} cannot serve both arm and navigation Motions"
                    )
        return dict(sorted(roles.items()))

    @staticmethod
    def _task_attachment_aliases(task: AdmittedBlueprint) -> tuple[str, ...]:
        return tuple(
            sorted(
                {
                    motion.object
                    for action in _program_units(task)
                    for motion in action.motion_list
                    if isinstance(
                        motion,
                        (PhysicalAttachmentMotion, CuroboAttachmentMotion),
                    )
                }
            )
        )

    @staticmethod
    def _task_pose_aliases(task: AdmittedBlueprint) -> tuple[str, ...]:
        aliases: set[str] = set()
        for action in _program_units(task):
            for motion in action.motion_list:
                if (
                    isinstance(motion, (PoseMotion, JointMotion))
                    and motion.hold_axis is not None
                    and motion.hold_axis.object is not None
                ):
                    aliases.add(motion.hold_axis.object)
                if isinstance(motion, RevoluteDoorMotion):
                    aliases.add(motion.door.object)
                    aliases.update(motion.robot_collision_exempt_objects)
                if isinstance(motion, PoseMotion) and motion.contact_exit is not None:
                    aliases.add(motion.contact_exit.object)
                pose_targets = tuple(motion_pose_targets(motion).values())
                if isinstance(motion, RevoluteDoorMotion) and motion_pose_target(motion) is not None:
                    pose_targets = (cast(PoseTarget, motion_pose_target(motion)),)
                for pose_target in pose_targets:
                    pose_object = pose_target.pose.object
                    if pose_object is not None:
                        aliases.add(pose_object)
                    aliases.update(item.from_object for item in pose_target.trans if item.from_object is not None)
        return tuple(sorted(aliases))

    def _grasp_collision_entity_id(
        self,
        action: ExecutionUnit,
        motion: MotionConfig,
    ) -> str | None:
        """Bind one object-framed grasp request to its frozen collision target."""

        if not isinstance(motion, PoseMotion) or motion.grasp_object is None:
            return None
        if motion.target.pose.frame not in {PoseFrame.OBJECT, PoseFrame.OBJECT_LINK}:
            return None
        pose_alias = motion.grasp_object
        pose_entity_id = self._pose_entity_ids.get(pose_alias)
        if pose_entity_id is None:
            raise PluginContractError(f"Mission grasp Action {action.name!r} lost its frozen pose entity alias")
        return pose_entity_id

    @staticmethod
    def _task_fluid_source_aliases(task: AdmittedBlueprint) -> tuple[str, ...]:
        aliases: set[str] = set()
        for action in _program_units(task):
            for motion in action.motion_list:
                if not isinstance(motion, FluidMotion):
                    continue
                effect = motion.effect
                if type(effect) is VisualFillEffect and effect.source.entity_alias is not None:
                    aliases.add(effect.source.entity_alias)
        return tuple(sorted(aliases))

    @staticmethod
    def _resolve_fluid_source_entity_ids(
        scene: FrozenDict[str, ImmutableValue],
        aliases: tuple[str, ...],
    ) -> dict[str, str]:
        """Resolve authored fluid-source aliases only from the immutable Scenario."""

        requested = frozenset(aliases)
        resolved: dict[str, str | None] = {}
        for collection_name in ("objects", "articulations", "robots"):
            collection = scene.get(collection_name)
            if type(collection) is not FrozenDict:
                continue
            for alias, entity in collection.items():
                if alias not in requested or type(entity) is not FrozenDict:
                    continue
                entity_id = entity.get("id")
                if type(entity_id) is not str:
                    continue
                canonical_id = entity_id if entity_id.startswith(f"{collection_name}.") else None
                resolved[alias] = canonical_id if alias not in resolved else None
        for alias in aliases:
            entity_id = resolved.get(alias)
            if entity_id is None:
                raise PluginContractError(f"Mission fluid source {alias!r} has no unique locked Scenario alias")
            try:
                EntityId(entity_id)
            except (TypeError, ValueError) as error:
                raise PluginContractError(
                    f"Mission fluid source {alias!r} resolves to a non-canonical FastSim entity"
                ) from error
        return {alias: cast(str, resolved[alias]) for alias in aliases}

    async def _execute_fluid_motion(
        self,
        *,
        action_name: str,
        action_ordinal: int,
        motion_name: str,
        motion_ordinal: int,
        effect: FluidFillEffect,
        target: _MissionTargetState,
    ) -> None:
        overlay_admission: MissionVisualizationOverlayAdmission | None = None
        tail: MissionFluidTail | MissionVisualizationOverlayTail | None
        if effect.renderer is FluidEffectRenderer.PARTICLE_EMITTER:
            if type(effect) is not ConfiguredFluidEffect:
                raise PluginContractError("Mission particle emitter effect is not a configured Scenario reference")
            tail = self._fluid_tail
            configured_plan = self._configured_fluid_plans.get((action_ordinal, motion_name))
            if configured_plan is None:
                raise PluginContractError("Mission configured fluid effect lost its prepared admission")
            if self._invocation_context.get() is not None:
                if effect.emitter_id in self._blueprint_used_emitters:
                    raise BlueprintExecutionError(
                        "EFFECT_REPLAY_UNAVAILABLE",
                        "a configured emitter is single-use within this execution; a retry cannot reset its counters",
                    )
                self._blueprint_used_emitters.add(effect.emitter_id)
            attachment = configured_plan.request.attachment
            source_entity_id = None if attachment is None else attachment.parent
            source_link_name = None if attachment is None else attachment.link_name
        elif effect.renderer is FluidEffectRenderer.VISUALIZATION_OVERLAY:
            if type(effect) is not VisualFillEffect:
                raise PluginContractError("Mission visualization overlay effect has an invalid closed variant")
            tail = self._overlay_tail
            configured_plan = None
            overlay_admission = self._overlay_admissions.get((action_ordinal, motion_name))
            invocation_id = self._invocation_context.get()
            if invocation_id is not None and overlay_admission is not None:
                overlay_admission = admit_visualization_overlay_effect(
                    effect,
                    action_name=action_name,
                    action_ordinal=action_ordinal,
                    motion_name=motion_name,
                    operation_scope=f"{overlay_admission.plan.operation_id}:{invocation_id}",
                    entity_aliases=self._fluid_source_entity_ids,
                    timeout_s=self._motion_timeout_s,
                )
            if (
                overlay_admission is None
                or overlay_admission.action_name != action_name
                or overlay_admission.motion_name != motion_name
                or overlay_admission.effect != effect
            ):
                raise PluginContractError("Mission visualization overlay differs from its prepared Action admission")
            source_entity_id = overlay_admission.plan.source_entity_id
            source_link_name = effect.source.link_name
        else:  # exact enum validation should make this unreachable
            raise PluginContractError("Mission fluid effect selected an unsupported renderer")
        client = self._client
        run_id = self._run_id
        if tail is None or client is None or run_id is None:
            raise PluginContractError("Mission FluidMotion is missing its prepared public grants")
        if type(effect) is VisualFillEffect and effect.source.entity_alias is not None and source_entity_id is None:
            raise PluginContractError("Mission fluid source lost its locked Scenario identity")

        async def acquire_authorization() -> MissionFluidAuthorization:
            try:
                async with asyncio.timeout(self._motion_timeout_s):
                    source = await client.capture(
                        target.actor,
                        target.group,
                        geometry=False,
                        timeout=self._motion_timeout_s,
                    )
            except TimeoutError as error:
                raise PluginContractError(
                    f"Mission fluid source capture for Action {action_name!r} exceeded "
                    f"motion_timeout_s={self._motion_timeout_s:g}"
                ) from error

            try:
                capture = capture_fluid_source_evidence(
                    source.view.planning,
                    expected_run_id=run_id,
                    source_entity_id=source_entity_id,
                    source_link_name=source_link_name,
                )
            except (TypeError, ValueError) as error:
                contract_error = PluginContractError(
                    f"Mission fluid source capture for Action {action_name!r} "
                    "failed public fluid source identity and frame validation"
                )
                try:
                    async with asyncio.timeout(self._motion_timeout_s):
                        await source.close()
                except BaseException as close_error:
                    contract_error.add_note(
                        f"invalid fluid source capture lease close also failed: "
                        f"{type(close_error).__name__}: {close_error}"
                    )
                raise contract_error from error

            async def close() -> None:
                try:
                    async with asyncio.timeout(self._motion_timeout_s):
                        await source.close()
                except TimeoutError as error:
                    raise PluginContractError(
                        f"Mission fluid source capture lease close for Action {action_name!r} exceeded "
                        f"motion_timeout_s={self._motion_timeout_s:g}"
                    ) from error

            return MissionFluidAuthorization(evidence=capture, close=close)

        if effect.renderer is FluidEffectRenderer.PARTICLE_EMITTER:
            await cast(MissionFluidTail, tail).execute(
                effect,
                action_name=action_name,
                action_ordinal=action_ordinal,
                motion_name=motion_name,
                motion_ordinal=motion_ordinal,
                configured_plan=configured_plan,
                acquire_authorization=acquire_authorization,
                timeout_s=self._motion_timeout_s,
            )
            return
        assert overlay_admission is not None
        await cast(MissionVisualizationOverlayTail, tail).execute(
            overlay_admission,
            motion_ordinal=motion_ordinal,
            acquire_authorization=acquire_authorization,
        )

    @staticmethod
    def _resolve_pose_entity_ids(
        scene: FrozenDict[str, ImmutableValue],
        aliases: tuple[str, ...],
    ) -> dict[str, str]:
        """Freeze authored pose operands through the locked Scenario alias map."""

        requested = frozenset(aliases)
        resolved: dict[str, str | None] = {}
        environment = scene.get("environment")
        if "environment" in requested and type(environment) is FrozenDict:
            environment_id = environment.get("id")
            resolved["environment"] = environment_id if type(environment_id) is str else None
        for collection_name in ("objects", "articulations"):
            collection = scene.get(collection_name)
            if type(collection) is not FrozenDict:
                continue
            for alias, entity in collection.items():
                if alias not in requested or type(entity) is not FrozenDict:
                    continue
                entity_id = entity.get("id")
                if type(entity_id) is not str:
                    continue
                canonical_id = entity_id if entity_id.startswith(f"{collection_name}.") else None
                resolved[alias] = canonical_id if alias not in resolved else None
        for alias in aliases:
            entity_id = resolved.get(alias)
            if entity_id is None:
                raise PluginContractError(f"Mission pose object {alias!r} has no unique locked Scenario entity alias")
            try:
                EntityId(entity_id)
            except (TypeError, ValueError) as error:
                raise PluginContractError(
                    f"Mission pose object {alias!r} resolves to a non-canonical FastSim entity"
                ) from error
        return {alias: cast(str, resolved[alias]) for alias in aliases}

    @staticmethod
    def _resolve_attachment_entity_ids(
        scene: FrozenDict[str, ImmutableValue],
        aliases: tuple[str, ...],
    ) -> dict[str, str]:
        """Resolve attachment operands only through the locked Scenario alias map."""

        requested = frozenset(aliases)
        resolved: dict[str, str | None] = {}
        for collection_name in ("objects", "articulations"):
            collection = scene.get(collection_name)
            if type(collection) is not FrozenDict:
                continue
            for alias, entity in collection.items():
                if alias not in requested or type(entity) is not FrozenDict:
                    continue
                entity_id = entity.get("id")
                if type(entity_id) is not str:
                    continue
                canonical_id = entity_id if entity_id.startswith(f"{collection_name}.") else None
                resolved[alias] = canonical_id if alias not in resolved else None
        for alias in aliases:
            entity_id = resolved.get(alias)
            if entity_id is None:
                raise PluginContractError(
                    f"Mission attachment object {alias!r} has no unique locked Scenario entity alias"
                )
            try:
                # Reuse Core's canonical entity validation without accepting the authored
                # attachment value itself as an authority-facing entity ID.
                SceneCommand(
                    command_id="mission-attachment-preflight",
                    entity_id=entity_id,
                    kind=SceneCommandKind.DETACH,
                    attachment_id="mission-attachment-preflight",
                )
            except (TypeError, ValueError) as error:
                raise PluginContractError(
                    f"Mission attachment object {alias!r} resolves to a non-canonical FastSim entity"
                ) from error
        return {alias: cast(str, resolved[alias]) for alias in aliases}

    def _attachment_id(self, *, parent_entity_id: str, child_entity_id: str) -> str:
        plan_digest = self._plan_digest
        if plan_digest is None:
            raise PluginContractError("Mission attachment execution has no prepared Plan identity")
        digest = _sha256_json(
            (
                "fastsim-mission-attachment/1",
                plan_digest,
                self._binding.instance,
                parent_entity_id,
                child_entity_id,
            )
        )
        return f"mission-attachment-{digest}"

    def _attachment_command_id(
        self,
        *,
        action_name: str,
        motion: PhysicalAttachmentMotion,
        ordinal: int,
        parent_entity_id: str,
        child_entity_id: str,
    ) -> str:
        run_id = self._run_id
        if run_id is None:
            raise PluginContractError("Mission attachment command identity cannot be derived before prepare")
        digest = _sha256_json(
            (
                "fastsim-mission-attachment-command/1",
                run_id,
                self._binding.instance,
                action_name,
                motion.name,
                ordinal,
                motion.operation.value,
                parent_entity_id,
                child_entity_id,
                motion.link,
            )
        )
        return f"mission-{motion.operation.value}-{digest}"

    async def _resolve_physical_attachment_link(
        self,
        client: PluginClient,
        target: _MissionTargetState,
        selector: str,
    ) -> str:
        source = await client.capture(
            target.actor,
            target.group,
            geometry=True,
            timeout=self._motion_timeout_s,
        )
        try:
            planning = source.view.planning
            robot_links = tuple(item for item in planning.scene_catalog.links if item.entity_id == target.entity_id)
            links_by_id = {item.link_id: item for item in robot_links}
            candidate_ids = {item.link_id for item in robot_links if item.authored_name == selector}
            candidate_ids.update(
                item.owner_link_id
                for item in planning.frame_catalog.frames
                if item.owner_entity_id == target.entity_id
                and item.name == selector
                and item.owner_link_id in links_by_id
            )
            if len(candidate_ids) != 1:
                raise PluginContractError(
                    f"physical attachment link selector {selector!r} does not resolve uniquely "
                    "as a robot semantic frame or authored link"
                )
            return links_by_id[next(iter(candidate_ids))].authored_name
        finally:
            await source.close()

    async def _execute_physical_attachment_motion(
        self,
        *,
        action_name: str,
        motion: PhysicalAttachmentMotion,
        target: _MissionTargetState,
        ordinal: int,
    ) -> None:
        service = self._scene_command
        client = self._client
        run_id = self._run_id
        child_entity_id = self._attachment_entity_ids.get(motion.object)
        if service is None or client is None or run_id is None or child_entity_id is None:
            raise PluginContractError("Mission physical attachment Motion is missing its prepared public grants")
        attachment_id = self._attachment_id(
            parent_entity_id=target.entity_id,
            child_entity_id=child_entity_id,
        )
        command_id = self._attachment_command_id(
            action_name=action_name,
            motion=motion,
            ordinal=ordinal,
            parent_entity_id=target.entity_id,
            child_entity_id=child_entity_id,
        )
        kind = SceneCommandKind.ATTACH if motion.operation is AttachmentOperation.ATTACH else SceneCommandKind.DETACH
        parent_link_name = (
            await self._resolve_physical_attachment_link(client, target, cast(str, motion.link))
            if kind is SceneCommandKind.ATTACH
            else None
        )
        result: SceneCommandResult | None = None
        capture_id: str | None = None
        capture_verified = False
        try:
            if child_entity_id == target.entity_id:
                raise PluginContractError("Mission attachment child cannot equal the compiled robot target entity")
            try:
                command = SceneCommand(
                    command_id=command_id,
                    entity_id=child_entity_id,
                    kind=kind,
                    attachment_id=attachment_id,
                    parent_entity_id=target.entity_id if kind is SceneCommandKind.ATTACH else None,
                    parent_link_name=parent_link_name,
                )
            except (TypeError, ValueError) as error:
                raise PluginContractError(
                    f"Mission physical attachment Motion {motion.name!r} is not a valid public scene command"
                ) from error
            try:
                # scene.command owns its deadline. Once authority execution begins,
                # the public contract deliberately settles after the deadline rather
                # than returning an ambiguous cancellation. Retain and drain that one
                # linearized result before applying a separate capture timeout.
                def retain_cancelled_result(raw_result: object) -> None:
                    nonlocal result
                    if self._attachment_result_matches_command(
                        command,
                        raw_result,
                        expected_run_id=run_id,
                    ):
                        result = cast(SceneCommandResult, raw_result)

                try:
                    raw_result = await self._run_retained_thread(
                        f"attachment:{ordinal:08d}",
                        service.execute,
                        command,
                        self._motion_timeout_s,
                        on_cancel_result=retain_cancelled_result,
                    )
                except SceneCommandError as error:
                    raise PluginContractError(
                        f"Mission attachment command {command_id!r} failed at scene.command: "
                        f"{error.code.value}: {error.message}"
                    ) from error
                if self._attachment_result_matches_command(
                    command,
                    raw_result,
                    expected_run_id=run_id,
                ):
                    result = raw_result
                self._validate_attachment_result(
                    command,
                    raw_result,
                    expected_run_id=run_id,
                )
                assert result is not None
                async with asyncio.timeout(self._motion_timeout_s):
                    source = await client.capture(
                        target.actor,
                        target.group,
                        geometry=True,
                        timeout=self._motion_timeout_s,
                    )
                    try:
                        capture_id = source.view.planning.capture_id
                        self._validate_attachment_capture(
                            source.view.planning,
                            command=command,
                            result=result,
                            expected_parent_entity_id=target.entity_id,
                            expected_link_name=parent_link_name,
                        )
                        capture_verified = True
                    finally:
                        await source.close()
            except TimeoutError as error:
                raise PluginContractError(
                    f"Mission attachment verification for Motion {motion.name!r} exceeded "
                    f"motion_timeout_s={self._motion_timeout_s:g} after scene.command settled"
                ) from error
        except asyncio.CancelledError as error:
            # A retained scene.command is drained before cancellation escapes. If
            # that drain produced canonical settlement evidence, preserve it and
            # leave only the post-settlement capture boundary unknown.
            self._publish_attachment_event(
                "mission.attachment.settlement_unknown",
                action_name=action_name,
                motion=motion,
                ordinal=ordinal,
                command_id=command_id,
                attachment_id=attachment_id,
                parent_entity_id=target.entity_id,
                child_entity_id=child_entity_id,
                resolved_parent_link_name=parent_link_name,
                result=result,
                capture_id=capture_id,
                capture_verified=capture_verified,
                error=error,
            )
            raise
        except Exception as error:
            self._publish_attachment_event(
                "mission.attachment.failed",
                action_name=action_name,
                motion=motion,
                ordinal=ordinal,
                command_id=command_id,
                attachment_id=attachment_id,
                parent_entity_id=target.entity_id,
                child_entity_id=child_entity_id,
                resolved_parent_link_name=parent_link_name,
                result=result,
                capture_id=capture_id,
                capture_verified=capture_verified,
                error=error,
            )
            raise
        assert result is not None
        self._publish_attachment_event(
            "mission.attachment.settled",
            action_name=action_name,
            motion=motion,
            ordinal=ordinal,
            command_id=command_id,
            attachment_id=attachment_id,
            parent_entity_id=target.entity_id,
            child_entity_id=child_entity_id,
            resolved_parent_link_name=parent_link_name,
            result=result,
            capture_id=capture_id,
            capture_verified=capture_verified,
            error=None,
        )

    async def _execute_curobo_attachment_motion(
        self,
        *,
        action_name: str,
        motion: CuroboAttachmentMotion,
        target: _MissionTargetState,
        ordinal: int,
    ) -> None:
        key = (target.actor, target.entity_id)
        if self._logical_payload_fences[key] or key in self._logical_payload_transitions:
            raise PluginContractError("Task logical payload change conflicts with in-flight planning")
        self._logical_payload_transitions.add(key)
        try:
            pause = self._planning_pause
            async with pause.hold(self._motion_timeout_s) if pause is not None else nullcontext():
                await self._execute_curobo_attachment_transition(
                    action_name=action_name, motion=motion, target=target, ordinal=ordinal,
                )
        finally:
            self._logical_payload_transitions.remove(key)

    async def _execute_curobo_attachment_transition(
        self,
        *,
        action_name: str,
        motion: CuroboAttachmentMotion,
        target: _MissionTargetState,
        ordinal: int,
    ) -> None:
        planning_service = self._planning
        control_session = self._session
        solver_session = self._solver_session
        object_entity_id = self._attachment_entity_ids.get(motion.object)
        if planning_service is None or control_session is None or solver_session is None or object_entity_id is None:
            raise PluginContractError(
                "Mission cuRobo attachment Motion is missing its prepared planning or solver grants"
            )
        solver_backend = next(
            (item for item in self._solver_configuration.solvers if item.key == motion.solver_profile),
            None,
        )
        if solver_backend is None or solver_backend.backend != "curobo":
            raise PluginContractError(f"cuRobo attachment profile {motion.solver_profile!r} is not a cuRobo solver")
        selection_key = _payload_key(
            motion.solver_profile, motion.link,
            object_entity_id if (
                isinstance(solver_backend.config, CuroboConfig) and solver_backend.config.compound_payloads
            ) else None,
        )
        current = self._curobo_attachment_selections.get(selection_key)
        if motion.operation is AttachmentOperation.ATTACH:
            if current is not None:
                raise PluginContractError(f"cuRobo solver {motion.solver_profile!r} already has an explicit payload")
            next_selection = CuroboAttachmentSelection(object_entity_id, motion.link)
        else:
            if current is None or current.object_entity_id != object_entity_id:
                raise PluginContractError(
                    f"cuRobo solver {motion.solver_profile!r} does not have payload {motion.object!r} attached"
                )
            next_selection = None
        mesh_root = self._curobo_mesh_root
        if mesh_root is None:
            raise PluginContractError("Mission cuRobo attachment Motion has no prepared mesh root")
        mesh_store = self._curobo_mesh_store
        if mesh_store is None:
            mesh_store = await self._run_retained_thread(
                f"curobo-attachment-mesh-store:{ordinal:08d}",
                DirectoryMeshArtifactStore,
                mesh_root,
            )
            self._curobo_mesh_store = mesh_store
        lease, heartbeat, planning, _locked = await self._capture_profiled_arm_source(
            planning_service=planning_service,
            control_session=control_session,
            target=target,
            solver_profile=motion.solver_profile,
        )
        primary: BaseException | None = None
        try:
            source = await self._run_retained_thread(
                f"curobo-attachment-source:{ordinal:08d}",
                self._arm_alignment_source,
                motion.solver_profile,
            )
            projection = await capture_curobo_projection(
                planning,
                lease,
                self._entity_scales,
                robot_entity_id=target.entity_id,
                alignment_source=source,
                mesh_store=mesh_store,
                attachment_selections=(
                    tuple(
                        replace(binding.selection, robot_link=binding.anchor)
                        for binding in self._logical_payload_bindings(
                            planning, target, selections={
                                key: value for key, value in self._curobo_attachment_selections.items()
                                if key != selection_key
                            },
                        )
                    ) + (() if next_selection is None else (next_selection,))
                ),
                resource_cache=self._curobo_resource_mesh_cache,
                projection_cache=self._curobo_projection_cache,
                world_filter_link=solver_backend.robot_reference_link,
                timeout=self._motion_timeout_s,
            )
            start = self._captured_arm_joint_state(
                planning,
                target,
                source,
                projection,
            )
            carrier_joint_ids = self._solver_carrier_for(motion.solver_profile, target)
            if carrier_joint_ids:
                # Attachment synchronization uses the same local model frame as arm planning.
                projection, start, _ = self._rebase_curobo_planar_base(
                    projection, start, source, carrier_joint_ids,
                )
            await self._run_retained_thread(
                f"curobo-attachment-apply-align:{ordinal:08d}",
                self._apply_arm_context_and_capture_alignment,
                motion.solver_profile,
                projection,
                FkRequest(
                    start,
                    tuple(fact.link_id for fact in projection.planning_alignment.link_world_poses),
                    projection.robot_root,
                    collision_policy=CollisionPolicy(),
                ),
                on_cancel=partial(self._cancel_active_solver, motion.solver_profile),
            )
            if next_selection is None:
                self._curobo_attachment_selections.pop(selection_key, None)
            else:
                self._curobo_attachment_selections[selection_key] = next_selection
            self._publish(
                "mission.curobo_attachment.settled",
                {
                    "ordinal": ordinal,
                    "action": action_name,
                    "motion": motion.name,
                    "operation": motion.operation.value,
                    "solver_profile": motion.solver_profile,
                    "object": motion.object,
                    "object_entity_id": object_entity_id,
                    "capture_id": planning.capture_id,
                    "terminal_status": "succeeded",
                },
            )
        except BaseException as error:
            primary = error
            raise
        finally:
            try:
                await self._close_planning_lease(heartbeat, lease)
            except BaseException as cleanup_error:
                if primary is None:
                    raise
                primary.add_note(f"additional cuRobo attachment planning lease cleanup failure: {cleanup_error}")

    def _publish_attachment_event(
        self,
        topic: str,
        *,
        action_name: str,
        motion: PhysicalAttachmentMotion,
        ordinal: int,
        command_id: str,
        attachment_id: str,
        parent_entity_id: str,
        child_entity_id: str,
        resolved_parent_link_name: str | None,
        result: SceneCommandResult | None,
        capture_id: str | None,
        capture_verified: bool,
        error: BaseException | None,
    ) -> None:
        parent_link_name = (
            None if resolved_parent_link_name is None else resolved_parent_link_name.replace("\x00", "\\0")[:128]
        )
        error_message = None if error is None else (str(error) or type(error).__name__).replace("\x00", "\\0")[:1024]
        scene_error = None if error is None else error.__cause__
        error_code = (
            result.error_code
            if result is not None
            else scene_error.code.value
            if isinstance(scene_error, SceneCommandError)
            else None
        )
        terminal_status = (
            "unknown"
            if topic == "mission.attachment.settlement_unknown"
            else "succeeded"
            if error is None
            else "failed"
        )
        self._publish(
            topic,
            {
                "ordinal": ordinal,
                "action": action_name.replace("\x00", "\\0")[:256],
                "motion": motion.name.replace("\x00", "\\0")[:256],
                "operation": motion.operation.value,
                "command_id": command_id,
                "attachment_id": attachment_id,
                "parent_entity_id": parent_entity_id,
                "child_entity_id": child_entity_id,
                "parent_link_name": parent_link_name,
                "status": "not_settled" if result is None else result.status.value,
                "generation": None if result is None else result.generation,
                "scene_sequence": None if result is None else result.scene_sequence,
                "sim_tick": None if result is None else result.sim_tick,
                "capture_id": capture_id,
                "post_settlement_capture_status": (
                    "verified"
                    if capture_verified
                    else "unknown"
                    if result is not None and topic == "mission.attachment.settlement_unknown"
                    else "not_started"
                    if result is None
                    else "failed"
                ),
                "terminal_status": terminal_status,
                "error_code": error_code,
                "error_type": None if error is None else type(error).__name__,
                "message": error_message,
            },
        )

    @staticmethod
    def _attachment_result_matches_command(
        command: SceneCommand,
        result: object,
        *,
        expected_run_id: str,
    ) -> bool:
        return type(result) is SceneCommandResult and (
            result.command_id,
            result.entity_id,
            result.kind,
            result.attachment_id,
            result.run_id,
        ) == (
            command.command_id,
            command.entity_id,
            command.kind,
            command.attachment_id,
            expected_run_id,
        )

    @staticmethod
    def _validate_attachment_result(
        command: SceneCommand,
        result: object,
        *,
        expected_run_id: str,
    ) -> None:
        if type(result) is not SceneCommandResult:
            raise PluginContractError("scene.command returned a non-canonical SceneCommandResult")
        if not MissionPlugin._attachment_result_matches_command(
            command,
            result,
            expected_run_id=expected_run_id,
        ):
            raise PluginContractError("scene.command returned mismatched attachment settlement evidence")
        if result.status is SceneCommandStatus.REJECTED:
            detail = "" if result.message is None else f": {result.message}"
            raise PluginContractError(
                f"Mission attachment command {command.command_id!r} was rejected: {result.error_code}{detail}"
            )
        if result.status not in {SceneCommandStatus.APPLIED, SceneCommandStatus.DUPLICATE}:
            raise PluginContractError("scene.command returned an unsupported attachment settlement status")

    @staticmethod
    def _attachment_record_value(
        record: AttachmentState | GeometryAttachmentRecord,
    ) -> tuple[object, ...]:
        return (
            record.attachment_id,
            record.parent_entity_id,
            record.child_entity_id,
            record.parent_frame_id,
            record.child_frame_id,
            record.parent_T_child,
            record.geometry_ids,
            record.parent_link_id,
            record.child_link_id,
        )

    @classmethod
    def _validate_attachment_capture(
        cls,
        view: PlanningCaptureView,
        *,
        command: SceneCommand,
        result: SceneCommandResult,
        expected_parent_entity_id: str,
        expected_link_name: str | None,
    ) -> None:
        geometry_catalog = view.geometry_catalog
        geometry_transforms = view.geometry_transforms
        if view.profile != "collision-aware" or geometry_catalog is None or geometry_transforms is None:
            raise PluginContractError("Mission attachment verification requires a collision-aware planning capture")
        if (
            view.run_id,
            view.scene_state.run_id,
            geometry_transforms.run_id,
        ) != (result.run_id, result.run_id, result.run_id):
            raise PluginContractError("Mission attachment capture run identity mismatches scene.command")
        if (
            view.generation,
            view.publication.generation,
            view.scene_state.generation,
            geometry_catalog.generation,
            geometry_transforms.generation,
        ) != (result.generation,) * 5:
            raise PluginContractError("Mission attachment capture generation mismatches scene.command")
        if (
            view.publication.sim_tick != view.scene_state.sim_tick
            or view.scene_state.sim_tick != geometry_transforms.sim_tick
            or view.scene_state.sim_tick != view.observation_ref.sim_tick
            or view.scene_state.sim_tick < result.sim_tick
            or view.publication.raw_sequence != view.scene_state.sequence
            or view.scene_state.sequence != view.observation_ref.sequence
            or view.scene_state.sequence != geometry_transforms.sequence
            or view.scene_state.attachment_revision != geometry_transforms.attachment_revision
        ):
            raise PluginContractError("Mission attachment capture predates or mismatches the command tick/revision")

        attachment_id = command.attachment_id
        assert attachment_id is not None
        scene_records = tuple(item for item in view.scene_state.attachments if item.attachment_id == attachment_id)
        geometry_records = tuple(
            item for item in geometry_transforms.attachments if item.attachment_id == attachment_id
        )
        child_scene_records = tuple(
            item for item in view.scene_state.attachments if item.child_entity_id == command.entity_id
        )
        child_geometry_records = tuple(
            item for item in geometry_transforms.attachments if item.child_entity_id == command.entity_id
        )
        if command.kind is SceneCommandKind.DETACH:
            if child_scene_records or child_geometry_records:
                raise PluginContractError(
                    "Mission detach verification still observes an attachment for the child entity"
                )
            return
        if (
            len(scene_records) != 1
            or len(geometry_records) != 1
            or child_scene_records != scene_records
            or child_geometry_records != geometry_records
        ):
            raise PluginContractError("Mission attach verification did not observe one authoritative attachment record")
        scene_record = scene_records[0]
        geometry_record = geometry_records[0]
        if (
            type(scene_record) is not AttachmentState
            or type(geometry_record) is not GeometryAttachmentRecord
            or cls._attachment_record_value(scene_record) != cls._attachment_record_value(geometry_record)
        ):
            raise PluginContractError("Mission attachment scene and collision-geometry evidence do not match")
        if (
            scene_record.parent_entity_id != expected_parent_entity_id
            or scene_record.child_entity_id != command.entity_id
            or not scene_record.geometry_ids
        ):
            raise PluginContractError("Mission attachment endpoint or geometry evidence is mismatched")
        if scene_record.parent_link_id is None:
            if expected_link_name is not None:
                raise PluginContractError("Mission attachment parent link evidence is mismatched")
        else:
            parent_links = tuple(
                item for item in view.scene_catalog.links if item.link_id == scene_record.parent_link_id
            )
            if len(parent_links) != 1 or parent_links[0].entity_id != expected_parent_entity_id:
                raise PluginContractError("Mission attachment parent link evidence is mismatched")
            if (expected_link_name is None and parent_links[0].parent_link_id is not None) or (
                expected_link_name is not None and parent_links[0].authored_name != expected_link_name
            ):
                raise PluginContractError("Mission attachment parent link evidence is mismatched")
        if scene_record.child_link_id is not None:
            child_links = tuple(item for item in view.scene_catalog.links if item.link_id == scene_record.child_link_id)
            if (
                len(child_links) != 1
                or child_links[0].entity_id != command.entity_id
                or child_links[0].parent_link_id is not None
            ):
                raise PluginContractError("Mission attachment child root-link evidence is mismatched")
        entries = {item.geometry_id: item for item in geometry_catalog.entries}
        child_geometry_ids = frozenset(
            item.geometry_id for item in geometry_catalog.entries if item.entity_id == command.entity_id
        )
        if frozenset(scene_record.geometry_ids) != child_geometry_ids:
            raise PluginContractError(
                "Mission attachment record does not cover the child's complete collision geometry"
            )
        for geometry_id in scene_record.geometry_ids:
            entry = entries.get(geometry_id)
            if entry is None or entry.entity_id != command.entity_id or entry.link_id != scene_record.child_link_id:
                raise PluginContractError("Mission attachment geometry IDs do not belong to the locked child entity")

    @staticmethod
    def _close_cancelled_solver_preparation(session: UniSolverSession | None) -> None:
        if session is not None:
            result = session.close()
            if isinstance(result, SolverErr):
                raise PluginContractError(f"cancelled solver preparation cleanup failed: {result.error.message}")

    async def _prepare_solver_session_async(self, task: AdmittedBlueprint) -> UniSolverSession | None:
        return await self._run_retained_thread(
            "solver-prepare",
            self._prepare_solver_session,
            task,
            on_cancel_result=self._close_cancelled_solver_preparation,
        )

    def _prepare_solver_session(self, task: AdmittedBlueprint) -> UniSolverSession | None:
        profile_roles = self._solver_profile_roles(task)
        if not profile_roles:
            return None
        solver_by_key = {solver.key: solver for solver in self._solver_configuration.solvers}
        selected = []
        for profile, expected_role in profile_roles.items():
            solver = solver_by_key.get(profile)
            if solver is None:
                raise PluginContractError(f"solver profile {profile!r} has no matching solver declaration")
            if solver.role is not expected_role:
                raise PluginContractError(
                    f"{expected_role.value} solver profile {profile!r} does not select an {expected_role.value} backend"
                )
            if expected_role is TaskSolverRole.ARM:
                if solver.backend not in {"curobo", "lula"}:
                    raise PluginContractError(
                        f"arm solver profile {profile!r} must select a supported Mission arm backend"
                    )
                if solver.backend == "curobo":
                    if getattr(solver.config, "world_filter_radius", None) != 3.0:
                        raise PluginContractError(
                            f"arm solver profile {profile!r} must set world_filter_radius to exactly 3.0 metres"
                        )
                    if getattr(solver.config, "publish_model_descriptor", None) is not True:
                        raise PluginContractError(
                            f"arm solver profile {profile!r} must enable publish_model_descriptor for "
                            "model-bound capture alignment"
                        )
            selected.append(solver.to_unisolver_spec())
        created = UniSolverSession.create(
            tuple(selected),
            backend_registry=self._solver_configuration.backend_registry,
            fixed_models=True,
        )
        if isinstance(created, SolverErr):
            raise PluginContractError(f"failed to create Mission solver session: {created.error.message}")
        session = created.value
        prepared = session.prepare()
        if isinstance(prepared, SolverErr):
            session.close()
            raise PluginContractError(f"failed to prepare Mission solver session: {prepared.error.message}")
        return session

    def _validate_arm_solver_targets(
        self,
        task: AdmittedBlueprint,
        session: UniSolverSession,
        targets: ScopedControlTargetService,
    ) -> None:
        embedded_by_entity: dict[str, _EmbeddedBaseContract] = {}
        for descriptor in targets.descriptors:
            embedded = descriptor.embedded_base_joints
            if embedded is not None:
                contract = _EmbeddedBaseContract(embedded.physical_joint_names, embedded.units)
                if embedded_by_entity.setdefault(descriptor.entity_id, contract) != contract:
                    raise PluginContractError("robot has conflicting embedded-base declarations")
        profile_targets: dict[tuple[str, str], _MissionTargetState] = {}
        planned_carrier_joints: dict[tuple[str, str, str], tuple[str, str, str]] = {}
        for action in _program_units(task):
            for motion in _capability_motions(action):
                profile = getattr(motion, "solver_profile", None)
                if profile is None or isinstance(motion, NavigationMotion):
                    continue
                solver = self._motion_solver(motion)
                target = self._target_for_motion(motion)
                if solver.robot_model is None or solver.motion is None:
                    raise PluginContractError("task solvers require a complete robot model and numeric motion profile")
                if motion.robot != solver.robot_model.alias:
                    raise PluginContractError("Motion robot differs from its solver robot")
                for ee in (
                    *(motion.targets if isinstance(motion, MultiPoseMotion) else ()),
                    getattr(motion, "ee", None),
                    getattr(motion, "secondary_frame", None),
                    getattr(getattr(motion, "hold_axis", None), "ee", None),
                ):
                    if ee is not None and ee not in solver.robot_model.tool_frames:
                        raise PluginContractError(f"Motion EE {ee!r} is outside its robot tool_frames")
                if isinstance(motion, MultiPoseMotion):
                    if solver.backend != "curobo":
                        raise PluginContractError("MultiPoseMotion requires collision-aware curobo planning")
                    from .task.unisolver.core.capabilities import Capability

                    solver_descriptor = session.descriptor(profile)
                    if isinstance(solver_descriptor, SolverErr):
                        raise PluginContractError(solver_descriptor.error.message)
                    if Capability.ARM_MULTI_EE_MOTION_PLANNING not in solver_descriptor.value.capabilities:
                        raise PluginContractError("solver does not support simultaneous multi-EE motion planning")
                if (isinstance(motion, RevoluteDoorMotion)
                        or (isinstance(motion, PoseMotion) and motion.contact_exit is not None)):
                    native = session.wholebody_backend(profile)
                    if isinstance(native, SolverErr):
                        raise PluginContractError(native.error.message)
                    names = native.value.joint_names
                    if not isinstance(solver.config, WholeBodyQPConfig):
                        raise PluginContractError("door/contact exit requires a wholebody_qp profile")
                    if solver.config.dt + 1e-12 < 1.0 / target.descriptor.max_command_rate_hz:
                        raise PluginContractError("wholebody dt exceeds the granted target command rate")
                else:
                    layout = session.arm_joint_names(profile)
                    if isinstance(layout, SolverErr):
                        raise PluginContractError(layout.error.message)
                    names = layout.value
                    if solver.backend == "lula" and not isinstance(motion, PoseMotion):
                        raise PluginContractError("Lula supports PoseMotion only")
                    if (isinstance(motion, (PoseMotion, JointMotion)) and motion.withdrawal
                            and solver.backend != "curobo"):
                        raise PluginContractError("withdrawal requires collision-aware curobo planning")
                    if (
                        isinstance(motion, (PoseMotion, JointMotion))
                        and (motion.hold_axis is not None or motion.allow_boundary_collision != "none")
                        and solver.backend != "curobo"
                    ):
                        raise PluginContractError("axis holds and boundary collision require curobo")
                    if isinstance(motion, JointMotion):
                        if motion.transition is not None and solver.backend != "curobo":
                            raise PluginContractError("joint transition requires curobo")
                        declared = set(motion.joints) | set(motion.free_joints)
                        if motion.goalset is not None:
                            declared |= motion.goalset.joint_names(solver.robot_model.planar_joints)
                        if motion.transition is not None:
                            via_names = {name for candidate in motion.transition.via for name in candidate}
                            permitted = set(names) if motion.unspecified_joints == "free" else declared
                            if via_names - permitted or via_names & set(solver.motion.lock_joints):
                                raise PluginContractError(
                                    "transition via references an unknown or hold_current/configured-lock joint"
                                )
                        if declared & set(solver.motion.lock_joints):
                            raise PluginContractError("Motion conflicts with configured locks")
                if (
                    set(names) != set(solver.robot_model.joint_names)
                    if solver.backend == "wholebody_qp"
                    else tuple(names) != solver.robot_model.joint_names
                ):
                    raise PluginContractError("solver must preserve the complete ordered robot joint layout")
                if not set(target.joint_ids) <= set(names):
                    raise PluginContractError("control target contains joints outside the complete model")
                profile_targets[profile, motion.robot] = target
                carrier = embedded_by_entity.get(target.entity_id)
                if carrier is not None:
                    if solver.backend != "wholebody_qp" and tuple(names[:3]) != carrier.joint_ids:
                        raise PluginContractError("model must preserve the ordered planar (x, y, yaw) prefix")
                    unlocked = set(carrier.joint_ids) - set(solver.motion.lock_joints)
                    xy_only = solver.backend in {"curobo", "lula"} and unlocked == set(carrier.joint_ids[:2])
                    if unlocked and unlocked != set(carrier.joint_ids) and not xy_only:
                        raise PluginContractError("profile must lock or release the complete planar base")
                    if unlocked:
                        planned_carrier_joints[profile, motion.robot, target.group] = carrier.joint_ids
        self._embedded_base_contracts = embedded_by_entity
        self._planned_carrier_joints = planned_carrier_joints
        self._arm_profile_targets = profile_targets
        self._curobo_profile_targets = {
            key: target for key, target in profile_targets.items() if self._solver_backends.get(key[0]) == "curobo"
        }
        self._motion_hold_captures: dict[tuple[str, str], dict[str, float]] = {}

    def _planned_carrier_for(
        self,
        solver_profile: str,
        target: _MissionTargetState,
    ) -> tuple[str, ...]:
        return self._planned_carrier_joints.get(
            (solver_profile, target.actor, target.group),
            (),
        )

    def _solver_carrier_for(self, solver_profile: str, target: _MissionTargetState) -> tuple[str, ...]:
        """Model coordinates need rebasing even when the physical base is held."""
        declaration = next(item for item in self._solver_configuration.solvers if item.key == solver_profile)
        model = declaration.robot_model
        embedded = self._embedded_base_contracts.get(target.entity_id)
        if model is None or embedded is None or not model.planar_joints:
            return ()
        if model.planar_joints != embedded.joint_ids:
            raise PluginContractError("solver planar coordinates differ from the physical embedded base")
        return model.planar_joints

    def _controlled_carrier_for(
        self, solver_profile: str, target: _MissionTargetState, locked_joint_ids: tuple[str, ...],
    ) -> tuple[str, ...]:
        """Keep SE(2) capture/control atomic even when cuRobo excludes yaw."""
        carrier = self._solver_carrier_for(solver_profile, target)
        return carrier if set(carrier) - set(locked_joint_ids) else ()

    def _commit_target_positions(
        self,
        target: _MissionTargetState,
        positions: tuple[float, ...],
    ) -> None:
        """Commit one result and synchronize every overlapping granted group."""

        if len(positions) != len(target.joint_ids):
            raise PluginContractError("Mission completed target position layout is invalid")
        observed = dict(zip(target.joint_ids, positions, strict=True))
        observed_units = dict(zip(target.joint_ids, target.position_units, strict=True))
        for candidate in self._targets.values():
            if candidate.entity_id != target.entity_id:
                continue
            updated = list(candidate.positions)
            changed = False
            for index, (joint_id, unit) in enumerate(zip(candidate.joint_ids, candidate.position_units, strict=True)):
                if joint_id not in observed:
                    continue
                if observed_units[joint_id] != unit:
                    raise PluginContractError(f"Mission overlapping target joint {joint_id!r} changed position units")
                updated[index] = observed[joint_id]
                changed = True
            if changed:
                candidate.positions = tuple(updated)

    async def stop(self, reason: PluginStopReason) -> None:
        if not isinstance(reason, PluginStopReason):
            raise PluginContractError("FastSim Mission stop reason is invalid")
        if self._state in {MissionPluginState.STOPPED, MissionPluginState.CLOSED}:
            return
        if self._atomic_evaluation is not None:
            await self._atomic_evaluation.stop(reason)
            self._state = MissionPluginState.STOPPED
            self._execution_state = MissionExecutionState.CANCELLED
            return
        self._stop_reason = reason
        if self._action_evaluation is not None and reason is PluginStopReason.FAILED:
            self._action_evaluation.annotate_run_failure("RUN_FAILED", "Run lifecycle reported failure")
        if self._action_evaluation is not None and not self._action_evaluation.terminal.is_set():
            self._action_evaluation.external_failure = {
                "code": "RUN_STOPPED_BEFORE_ACTIONS_COMPLETE",
                "message": reason.value,
                "source": "run_lifecycle",
            }
        was_running = self._execution_state in {
            MissionExecutionState.RUNNING,
            MissionExecutionState.POSTPROCESSING,
            MissionExecutionState.FINALIZING,
        }
        await self._cleanup_owned_resources()
        if was_running and self._execution_state not in {
            MissionExecutionState.SUCCEEDED,
            MissionExecutionState.FAILED,
            MissionExecutionState.CANCELLED,
        }:
            self._complete_unscheduled_cancellation(reason.value)
        elif self._execution_state in {MissionExecutionState.IDLE, MissionExecutionState.READY}:
            self._execution_state = MissionExecutionState.CANCELLED
        self._state = MissionPluginState.STOPPED

    async def close(self) -> None:
        if self._atomic_evaluation is not None:
            await self._atomic_evaluation.close()
            self._state = MissionPluginState.CLOSED
            return
        if self._state is MissionPluginState.CLOSED:
            return
        if self._action_evaluation is not None and not self._action_evaluation.terminal.is_set():
            self._action_evaluation.external_failure = {
                "code": "RUN_CLOSED_BEFORE_ACTIONS_COMPLETE",
                "message": "Run closed without action completion",
                "source": "run_lifecycle",
            }
        was_running = self._execution_state in {
            MissionExecutionState.RUNNING,
            MissionExecutionState.POSTPROCESSING,
            MissionExecutionState.FINALIZING,
        }
        await self._cleanup_owned_resources()
        if was_running and self._execution_state not in {
            MissionExecutionState.SUCCEEDED,
            MissionExecutionState.FAILED,
            MissionExecutionState.CANCELLED,
        }:
            self._complete_unscheduled_cancellation("runtime_stopped")
        elif self._execution_state in {MissionExecutionState.IDLE, MissionExecutionState.READY}:
            self._execution_state = MissionExecutionState.CANCELLED
        self._state = MissionPluginState.CLOSED

    async def _run_action_observer(self) -> None:
        observer = self._action_evaluation
        assert observer is not None
        try:
            await observer.start()
            await observer.terminal.wait()
        except asyncio.CancelledError:
            observer.external_failure = {
                "code": "RUN_CANCELLED",
                "message": "Mission Action observer was cancelled",
                "source": "run_lifecycle",
            }
            raise
        except Exception as exc:
            observer.external_failure = {
                "code": "STATE_EVIDENCE_TIMEOUT" if isinstance(exc, TimeoutError) else "EVALUATION_ERROR",
                "message": str(exc),
                "source": "mission_action_observer",
            }
            raise
        finally:
            await observer.close()
        if observer.failure is not None:
            self._execution_state = MissionExecutionState.FAILED
            raise PluginContractError(f"Mission action observer failed: {observer.failure}")
        self._execution_state = MissionExecutionState.FINALIZING
        self._publish(
            "mission.completed",
            {
                "action_count": len(observer.tracker.states),
                "terminal_status": "succeeded",
                "evaluation_mode": "action_evaluation",
            },
        )
        self._request_run_completion(
            outcome=RunCompletionOutcome.SUCCEEDED,
            reason_code="MISSION_ACTION_EVALUATION_COMPLETED",
            summary={"action_count": len(observer.tracker.states)},
        )
        self._execution_state = MissionExecutionState.SUCCEEDED

    async def _run_task(
        self,
        task: AdmittedBlueprint,
        control: ScopedControlService | None,
    ) -> MissionExecutionSummary:
        try:
            self._publish(
                "mission.started",
                {
                    "action_count": len(_program_units(task)),
                    "terminal_status": "running",
                },
            )
            summary = await self._execute_task(task, control)
            await self._evaluate_legacy_execution("succeeded")
            self._execution_state = MissionExecutionState.FINALIZING
            self._publish(
                "mission.completed",
                {
                    "action_count": summary.action_count,
                    "motion_count": summary.motion_count,
                    "world_capture_count": summary.world_capture_count,
                    "geometry_resource_count": summary.geometry_resource_count,
                    "terminal_status": "succeeded",
                },
            )
            self._request_run_completion(
                outcome=RunCompletionOutcome.SUCCEEDED,
                reason_code="MISSION_COMPLETED",
                summary={
                    "action_count": summary.action_count,
                    "motion_count": summary.motion_count,
                    "world_capture_count": summary.world_capture_count,
                    "geometry_resource_count": summary.geometry_resource_count,
                },
            )
        except asyncio.CancelledError as error:
            try:
                await self._evaluate_legacy_execution("cancelled")
            except BaseException as evaluation_error:
                error.add_note(f"terminal evaluation failed: {evaluation_error}")
            self._execution_state = MissionExecutionState.CANCELLED
            stop_reason = "cancelled" if self._stop_reason is None else self._stop_reason.value
            self._publish_execution_terminal(
                "mission.cancelled",
                "cancelled",
                error,
                details={"stop_reason": stop_reason},
            )
            self._request_completion_after_error(
                outcome=RunCompletionOutcome.CANCELLED,
                reason_code="MISSION_CANCELLED",
                summary={"stop_reason": stop_reason},
                error=error,
            )
            raise
        except BaseException as error:
            try:
                await self._evaluate_legacy_execution("failed")
            except BaseException as evaluation_error:
                error.add_note(f"terminal evaluation failed: {evaluation_error}")
            self._execution_state = MissionExecutionState.FAILED
            self._publish_execution_terminal("mission.failed", "failed", error)
            self._request_completion_after_error(
                outcome=RunCompletionOutcome.FAILED,
                reason_code="MISSION_FAILED",
                summary={
                    "error_type": type(error).__name__,
                    "message": (str(error) or type(error).__name__)[:1024],
                },
                error=error,
            )
            raise
        self._summary = summary
        self._execution_state = MissionExecutionState.SUCCEEDED
        return summary

    async def _evaluate_legacy_execution(self, execution_status: str) -> None:
        if self._blueprint is not None or self._evaluation is None or self._legacy_evaluation_finished:
            return
        self._legacy_evaluation_finished = True
        async with asyncio.timeout(self._motion_timeout_s):
            report = await self._evaluation.report()
        if report is None:
            if self._blueprint_settings.require_evaluation_pass:
                raise BlueprintExecutionError("EVALUATION_REQUIRED", "no final evaluation report was requested")
            return
        execution_id = uuid4().hex
        directory = (
            self._blueprint_settings.artifact_directory or Path(tempfile.gettempdir()) / "fastsim-mission"
        ) / execution_id
        directory.mkdir(mode=0o700, parents=True, exist_ok=False)
        destination = directory / "evaluation.json"
        document = {
            "schema": "mission-execution-evaluation/1",
            "execution_id": execution_id,
            "run_id": self._run_id,
            "plan_digest": self._plan_digest,
            "plugin_instance": self._binding.instance,
            "execution_status": execution_status,
            "evaluation": report.to_document(),
            "evaluation_definition": self._evaluation.program.to_document(),
        }
        payload = json.dumps(document, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8")
        with destination.open("xb") as stream:
            os.chmod(destination, 0o600)
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        self._publish(
            "mission.evaluation.report",
            {
                "execution_id": execution_id,
                "execution_status": execution_status,
                "score": report.score,
                "passed": report.passed,
                "validity": report.validity,
                "path": str(destination),
                "byte_size": len(payload),
                "sha256": hashlib.sha256(payload).hexdigest(),
            },
        )
        if self._blueprint_settings.require_evaluation_pass and report.passed is not True:
            raise BlueprintExecutionError(
                "EVALUATION_NOT_PASSED", "execution did not meet its required evaluation criteria"
            )

    async def _execute_task(
        self,
        task: AdmittedBlueprint,
        control: ScopedControlService | None,
    ) -> MissionExecutionSummary:
        return await self._execute_blueprint(control)

    async def _execute_blueprint(self, control: ScopedControlService | None) -> MissionExecutionSummary:
        runtime = self._blueprint
        directory = self._blueprint_directory
        if runtime is None or directory is None:
            raise PluginContractError("Blueprint execution is missing its prepared runtime")
        directory.mkdir(mode=0o700, parents=True, exist_ok=False)
        primary: BaseException | None = None
        outcome = None
        try:
            if isinstance(self._task, AdmittedBlueprint) and self._task.units:
                if control is None:
                    raise PluginContractError("physical Blueprint execution requires an authorized control service")
                session = await control.open_session(self._motion_timeout_s)
                self._session = session
                self._heartbeat = asyncio.create_task(
                    self._heartbeat_session(session), name=f"fastsim-mission:{self._binding.instance}:heartbeat"
                )
                context = await session.observe(self._motion_timeout_s)
                self._blueprint_generation = context.generation
                runtime.bind_generation(context.generation)
            if self._blueprint_settings.control_enabled:
                endpoint = MissionControlServer(runtime, directory / "control.sock")
                await endpoint.start()
                self._blueprint_control = endpoint
                self._publish(
                    "mission.blueprint.control",
                    {
                        "identity": runtime.identity.to_dict(),
                        "socket_path": str(directory / "control.sock"),
                    },
                )
            if isinstance(self._evaluation, StageEvaluationPort):
                await self._evaluation.start()
            outcome = await runtime.run()
        except BaseException as error:
            primary = error
        finally:
            if isinstance(self._evaluation, StageEvaluationPort):
                if outcome is not None:
                    detail = outcome.outputs.get("error")
                    message = str(detail.get("message", "")) if isinstance(detail, Mapping) else ""
                    self._evaluation.set_execution_result(
                        outcome.status,
                        outcome.error_code if outcome.status != "succeeded" else None,
                        message,
                    )
                elif primary is not None:
                    cancelled = isinstance(primary, (asyncio.CancelledError, PluginServiceRevokedError))
                    self._evaluation.set_execution_result(
                        "cancelled" if cancelled else "failed",
                        None if cancelled else str(getattr(primary, "code", type(primary).__name__)),
                        str(primary),
                    )
            for cleanup in (
                self._close_stage_observer,
                self._close_control_session,
                self._drain_retained_thread_tasks,
                self._close_plugin_client,
                self._close_solver_session_async,
            ):
                try:
                    await cleanup()
                except BaseException as cleanup_error:
                    if primary is None:
                        primary = cleanup_error
                    else:
                        primary.add_note(f"additional Blueprint cleanup failure: {cleanup_error}")
        if runtime.state in {"succeeded", "failed", "cancelled"}:
            try:
                self._write_blueprint_artifact(runtime, directory, finalization_error=primary)
            except BaseException as artifact_error:
                if primary is None:
                    primary = artifact_error
                else:
                    primary.add_note(f"execution artifact persistence failed: {artifact_error}")
        if primary is not None:
            raise primary
        if outcome is None:
            raise PluginContractError("Blueprint runtime returned no outcome")
        if outcome.status == "cancelled":
            raise asyncio.CancelledError("Blueprint execution was cancelled")
        if outcome.status != "succeeded":
            detail = cast(Mapping[str, object], outcome.outputs["error"])
            failure = BlueprintExecutionError(outcome.error_code, str(detail["message"]))
            for note in cast(tuple[str, ...], detail.get("notes", ())):
                failure.add_note(note)
            raise failure
        return MissionExecutionSummary(
            self._blueprint_actions_completed,
            self._blueprint_motions_completed,
            len(self._world_capture_evidence),
            sum(len(item.resources) for item in self._world_capture_evidence),
        )

    def _write_blueprint_artifact(
        self,
        runtime: BlueprintRuntime,
        directory: Path,
        *,
        finalization_error: BaseException | None = None,
    ) -> None:
        document = runtime.export_execution()
        document["blueprint_definition"] = thaw_value(runtime.blueprint.document)
        document["authored_inputs"] = thaw_value(self._blueprint_settings.inputs)
        document["evaluation_definition"] = None if self._evaluation is None else self._evaluation.program.to_document()
        document["mission_outcome"] = (
            runtime.state
            if finalization_error is None
            else "cancelled"
            if isinstance(finalization_error, asyncio.CancelledError)
            else "failed"
        )
        document["terminal_error"] = (
            None
            if finalization_error is None
            else {
                "type": type(finalization_error).__name__,
                "message": str(finalization_error)[:1024],
            }
        )
        payload = json.dumps(document, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8")
        temporary = directory / "execution.json.tmp"
        destination = directory / "execution.json"
        with temporary.open("xb") as stream:
            os.chmod(temporary, 0o600)
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, destination)
        self._publish(
            "mission.blueprint.report",
            {
                "identity": runtime.identity.to_dict(),
                "path": str(destination),
                "sha256": hashlib.sha256(payload).hexdigest(),
                "byte_size": len(payload),
                "execution_status": runtime.state,
                "mission_outcome": document["mission_outcome"],
                "evaluation": None
                if runtime.evaluation_report is None
                else {
                    "score": runtime.evaluation_report.score,
                    "passed": runtime.evaluation_report.passed,
                    "validity": runtime.evaluation_report.validity,
                },
            },
        )

    def _publish_blueprint_event(self, event: Mapping[str, object]) -> None:
        self._publish("mission.blueprint", event)

    async def _execute_action(
        self,
        task: AdmittedTask | AdmittedExecutionUnit,
        action: ExecutionUnit,
        action_ordinal: int,
    ) -> int:
        """Execute one recipe in the run-owned session, with Action-local pose state."""

        if self._settling is not None and not self._settling_started:
            await self._settle_action_boundary("startup")
            self._settling_started = True
        action_motion_count = 0
        pose_binding_selections: dict[int, str] = {}
        fluid_capture_group = (
            self._fluid_capture_group(action)
            if any(isinstance(motion, FluidMotion) for motion in action.motion_list)
            else None
        )
        self._publish(
            "mission.action.started",
            {
                "action": action.name,
                "robot": action.robot,
                "terminal_status": "running",
            },
        )
        for motion in action.motion_list:
            if self._blueprint is not None:
                current_session = self._session
                if current_session is None:
                    raise BlueprintExecutionError("CONTROL_UNAVAILABLE", "physical execution has no owned session")
                current = await current_session.observe(self._motion_timeout_s)
                if current.generation != self._blueprint_generation:
                    raise BlueprintExecutionError("GENERATION_CHANGED", "world generation changed during the execution")
            if not isinstance(
                motion,
                (
                    FluidMotion,
                    JointMotion,
                    NavigationMotion,
                    PoseMotion,
                    MultiPoseMotion,
                    RevoluteDoorMotion,
                    PhysicalAttachmentMotion,
                    CuroboAttachmentMotion,
                ),
            ):
                raise PluginContractError("admitted Mission Task contained an unsupported Motion")
            if isinstance(motion, FluidMotion):
                assert fluid_capture_group is not None
                group = fluid_capture_group
                target = self._targets.get((action.robot, group))
                if target is None:
                    raise PluginContractError(
                        f"Mission FluidMotion Action {action.name!r} lost its prepared "
                        f"capture target {action.robot!r}/{group!r}"
                    )
            else:
                target = self._target_for_motion(motion)
            pose_candidates: tuple[PoseEntry, ...] | Mapping[str, tuple[PoseEntry, ...]] | None = None
            grasp_collision_entity_id = self._grasp_collision_entity_id(
                action,
                motion,
            )
            pose_binding_index: int | None = None
            if isinstance(motion, MultiPoseMotion):
                frozen_targets: dict[str, tuple[PoseEntry, ...]] = {}
                for ee in motion.targets:
                    admitted_candidates = task.candidates_for(action.name, motion.name, ee=ee)
                    if isinstance(admitted_candidates, TaskErr):
                        raise PluginContractError(admitted_candidates.error.message)
                    if len(admitted_candidates.value) != 1:
                        raise PluginContractError("MultiPoseMotion requires exactly one frozen candidate per EE")
                    frozen_targets[ee] = admitted_candidates.value
                pose_candidates = frozen_targets
            if motion_pose_target(motion) is not None:
                admitted_candidates = task.candidates_for(action.name, motion.name)
                if isinstance(admitted_candidates, TaskErr):
                    raise PluginContractError(admitted_candidates.error.message)
                pose_candidates = admitted_candidates.value
                binding = task.binding_for_motion(action.name, motion.name)
                if binding is not None:
                    pose_binding_index = binding.index
                    selected = pose_binding_selections.get(binding.index)
                    allowed_names = (
                        frozenset((selected,)) if selected is not None else frozenset(binding.candidate_names)
                    )
                    pose_candidates = tuple(
                        candidate for candidate in pose_candidates if candidate.name in allowed_names
                    )
                    if not pose_candidates:
                        qualifier = (
                            f"selected candidate {selected!r}"
                            if selected is not None
                            else "its admitted common candidates"
                        )
                        raise PluginContractError(f"Mission pose binding {binding.index} lost {qualifier}")
            self._motion_ordinal += 1
            ordinal = self._motion_ordinal
            self._publish(
                "mission.motion.started",
                {
                    "ordinal": ordinal,
                    "action": action.name,
                    "motion": motion.name,
                    "actor": target.actor,
                    "entity_id": target.entity_id,
                    "group": target.group,
                },
            )
            if isinstance(motion, FluidMotion):
                await self._execute_fluid_motion(
                    action_name=action.name,
                    action_ordinal=action_ordinal,
                    motion_name=motion.name,
                    motion_ordinal=ordinal,
                    effect=motion.effect,
                    target=target,
                )
                self._publish(
                    "mission.motion.completed",
                    {
                        "ordinal": ordinal,
                        "action": action.name,
                        "motion": motion.name,
                        "actor": target.actor,
                        "entity_id": target.entity_id,
                        "group": target.group,
                        "terminal_status": "succeeded",
                        "target_positions_sha256": _sha256_json(target.positions),
                    },
                )
                action_motion_count += 1
                self._execution_state = MissionExecutionState.RUNNING
                continue
            if isinstance(motion, PhysicalAttachmentMotion):
                await self._execute_physical_attachment_motion(
                    action_name=action.name,
                    motion=motion,
                    target=target,
                    ordinal=ordinal,
                )
                self._publish(
                    "mission.motion.completed",
                    {
                        "ordinal": ordinal,
                        "action": action.name,
                        "motion": motion.name,
                        "actor": target.actor,
                        "entity_id": target.entity_id,
                        "group": target.group,
                        "terminal_status": "succeeded",
                    },
                )
                action_motion_count += 1
                self._execution_state = MissionExecutionState.RUNNING
                continue
            if isinstance(motion, CuroboAttachmentMotion):
                await self._execute_curobo_attachment_motion(
                    action_name=action.name,
                    motion=motion,
                    target=target,
                    ordinal=ordinal,
                )
                self._publish(
                    "mission.motion.completed",
                    {
                        "ordinal": ordinal,
                        "action": action.name,
                        "motion": motion.name,
                        "actor": target.actor,
                        "entity_id": target.entity_id,
                        "group": target.group,
                        "terminal_status": "succeeded",
                    },
                )
                action_motion_count += 1
                self._execution_state = MissionExecutionState.RUNNING
                continue
            control_result: ChunkResult | None = None
            is_withdrawal = isinstance(motion, (PoseMotion, JointMotion)) and motion.withdrawal
            if is_withdrawal:
                if self._client is None:
                    raise PluginContractError("withdrawal requires a fresh live collision-aware capture")
                self._publish("mission.withdrawal.started", {
                    "action": action.name, "motion": motion.name, "ordinal": ordinal,
                    "robot": motion.robot, "completion": "controller_done_then_observation",
                })
            control_observation: ControlObservationRef | None = None
            solver_postprocess: Mapping[str, object] | None = None
            postprocess_ee_goals: EndEffectorGoal | None = None
            interval_s: float | None = None
            if self._client is not None:
                if pose_candidates is None:
                    if grasp_collision_entity_id is None:
                        captured_outcome = await self._submit_captured_motion(
                            self._client,
                            target=target,
                            motion=motion,
                            ordinal=ordinal,
                        )
                    else:
                        captured_outcome = await self._submit_captured_motion(
                            self._client,
                            target=target,
                            motion=motion,
                            ordinal=ordinal,
                            grasp_collision_entity_id=(grasp_collision_entity_id),
                        )
                else:
                    if grasp_collision_entity_id is None:
                        captured_outcome = await self._submit_captured_motion(
                            self._client,
                            target=target,
                            motion=motion,
                            ordinal=ordinal,
                            pose_candidates=pose_candidates,
                        )
                    else:
                        captured_outcome = await self._submit_captured_motion(
                            self._client,
                            target=target,
                            motion=motion,
                            ordinal=ordinal,
                            pose_candidates=pose_candidates,
                            grasp_collision_entity_id=(grasp_collision_entity_id),
                        )
                commanded_positions = captured_outcome.positions
                control_observation = captured_outcome.control_observation
                solver_postprocess = captured_outcome.postprocess_payload
                postprocess_ee_goals = captured_outcome.ee_goals if isinstance(motion, MultiPoseMotion) else None
                if isinstance(motion, PoseMotion):
                    selected_candidate = captured_outcome.selected_pose_candidate
                    if selected_candidate is None:
                        raise PluginContractError(
                            f"Mission PoseMotion {motion.name!r} omitted its selected frozen candidate"
                        )
                    if pose_binding_index is not None:
                        previous = pose_binding_selections.setdefault(
                            pose_binding_index,
                            selected_candidate,
                        )
                        if previous != selected_candidate:
                            raise PluginContractError(
                                f"Mission pose binding {pose_binding_index} changed candidate "
                                f"from {previous!r} to {selected_candidate!r}"
                            )
            else:
                if isinstance(motion, JointMotion) and motion.completion == "all_frames_applied":
                    raise PluginContractError("all_frames_applied requires world_capture.enabled")
                session = self._session
                assert session is not None
                if self._blueprint is not None:
                    await self._refresh_blueprint_targets((target,))
                direct_joint_diagnostics: Mapping[str, object] | None = None
                if isinstance(motion, JointMotion):
                    if self._blueprint_scene_query is None:
                        raise PluginContractError("direct joint commands require scene.query bounds")
                    commanded_positions, policy, corrections = self._bounded_direct_joint_endpoint(
                        self._blueprint_scene_query.catalog(), target, motion, target.positions,
                    )
                    path = (target.positions, commanded_positions)
                    direct_joint_diagnostics = self._direct_joint_command_diagnostic(
                        target, path, policy, corrections,
                    )
                elif isinstance(motion, NavigationMotion):
                    if motion.solver_profile is None:
                        wrapped = self._navigation_joint_positions(target, motion)
                        commanded_positions = self._continuous_navigation_joint_positions(
                            target.positions,
                            (wrapped,),
                        )[0]
                        from fastsim_plugin_mission.task.motions.joint_policy import (
                            resolve_joint_policy,
                            validate_held_path,
                        )

                        policy = resolve_joint_policy(
                            dict(zip(target.joint_ids, target.positions, strict=True)),
                            free_joints=motion.free_joints,
                            unspecified_joints=motion.unspecified_joints,
                        )
                        path = (target.positions, commanded_positions)
                        validate_held_path(policy, target.joint_ids, path)
                    else:
                        raise PluginContractError(
                            "profiled navigation requires a live collision-aware planning capture"
                        )
                else:
                    raise PluginContractError("profiled PoseMotion requires a live collision-aware planning capture")
                control_result = await self._submit_direct_joint_motion(
                    session,
                    target=target,
                    path=path,
                    ordinal=ordinal,
                    motion_name=motion.name,
                    interval_s=interval_s,
                    joint_diagnostics=direct_joint_diagnostics,
                )
            self._execution_state = MissionExecutionState.POSTPROCESSING
            self._publish(
                "mission.motion.postprocess.started",
                {
                    "ordinal": ordinal,
                    "action": action.name,
                    "motion": motion.name,
                    "actor": target.actor,
                    "group": target.group,
                },
            )
            if self._client is None:
                assert control_result is not None
                positions, postprocess_payload = self._postprocess_direct_motion(
                    control_result,
                    target=target,
                    commanded_positions=commanded_positions,
                    motion_name=motion.name,
                )
            elif solver_postprocess is not None and control_observation is None:
                positions = commanded_positions
                postprocess_payload = dict(solver_postprocess)
            else:
                assert control_observation is not None
                positions, postprocess_payload = await self._postprocess_captured_motion(
                    self._client,
                    target=target,
                    commanded_positions=commanded_positions,
                    control_observation=control_observation,
                    motion_name=motion.name,
                    ee_goals=postprocess_ee_goals,
                    unchecked_joints=(
                        tuple(motion.joints)
                        if isinstance(motion, JointMotion) and motion.completion == "all_frames_applied"
                        else ()
                    ),
                )
                if solver_postprocess is not None:
                    postprocess_payload = {
                        **solver_postprocess,
                        **postprocess_payload,
                    }
            self._publish(
                "mission.motion.postprocessed",
                {
                    "ordinal": ordinal,
                    "action": action.name,
                    "motion": motion.name,
                    "actor": target.actor,
                    "entity_id": target.entity_id,
                    "group": target.group,
                    **postprocess_payload,
                },
            )
            self._publish(
                "mission.motion.completed",
                {
                    "ordinal": ordinal,
                    "action": action.name,
                    "motion": motion.name,
                    "actor": target.actor,
                    "entity_id": target.entity_id,
                    "group": target.group,
                    "terminal_status": "succeeded",
                    "target_positions_sha256": _sha256_json(positions),
                },
            )
            self._commit_target_positions(target, positions)
            if is_withdrawal:
                self._publish("mission.withdrawal.completed", {
                    "action": action.name, "motion": motion.name, "ordinal": ordinal,
                    "robot": motion.robot, "target_positions_sha256": _sha256_json(positions),
                    "next_entry": "requires_fresh_planning",
                })
            action_motion_count += 1
            self._execution_state = MissionExecutionState.RUNNING
        final_motion = action.motion_list[-1] if action.motion_list else None
        command_only_end = isinstance(final_motion, JointMotion) and final_motion.completion == "all_frames_applied"
        if self._settling is not None:
            if command_only_end:
                self._publish(
                    "mission.settling.skipped",
                    {
                        "action": action.name,
                        "reason": "explicit_all_frames_applied_completion",
                    },
                )
            else:
                await self._settle_action_boundary(action.name)
        self._publish(
            "mission.action.completed",
            {
                "action": action.name,
                "robot": action.robot,
                "motion_count": action_motion_count,
                "terminal_status": "succeeded",
            },
        )
        return action_motion_count

    async def _settle_action_boundary(self, action: str) -> None:
        if self._settling is None or self._blueprint_scene_query is None or self._settling_observations is None:
            raise PluginContractError("Action settling requires scene.query")
        self._publish("mission.settling.started", {"action": action})

        def publish_progress(payload: dict[str, object]) -> None:
            self._publish("mission.settling.progress", {"action": action, **payload})

        result = await wait_for_settling(
            self._blueprint_scene_query,
            self._settling,
            self._settling_observations,
            on_progress=publish_progress,
        )
        self._publish("mission.settling.completed", {"action": action, **result})

    def _blueprint_motion_target(self, unit: ExecutionUnit, motion: MotionConfig) -> _MissionTargetState:
        if isinstance(motion, FluidMotion):
            return self._targets[motion.robot, self._fluid_capture_group(unit)]
        return self._target_for_motion(motion)

    async def _refresh_blueprint_targets(self, targets: tuple[_MissionTargetState, ...]) -> None:
        """Read actual start joints after resource admission, including after cancellation."""

        service = self._blueprint_scene_query
        if service is None:
            raise BlueprintExecutionError("STATE_UNAVAILABLE", "Blueprint direct controls require scene.query")
        catalog = service.catalog()
        state = service.state()
        if not isinstance(state, SceneStateSnapshot) or state.run_id != self._run_id:
            raise BlueprintExecutionError("STATE_IDENTITY_MISMATCH", "direct control start state has a different Run")
        age_ns = time.monotonic_ns() - state.captured_monotonic_ns
        if age_ns < 0 or age_ns > 250_000_000:
            raise BlueprintExecutionError(
                "STATE_STALE", "direct control start state must be current within 0.25 seconds"
            )
        if self._blueprint_generation is not None and self._blueprint_generation != state.generation:
            raise BlueprintExecutionError("GENERATION_CHANGED", "a new world generation requires a new execution")
        try:
            validate_scene_state_against(catalog, state)
        except (SceneQueryError, TypeError, ValueError) as error:
            raise BlueprintExecutionError(
                "STATE_LAYOUT_MISMATCH", "live articulation state differs from its exact scene catalog"
            ) from error
        self._blueprint_generation = state.generation
        articulations = {item.entity_id: item for item in state.articulation_states}
        descriptors = {item.entity_id: item for item in catalog.articulations}
        projected: list[tuple[_MissionTargetState, tuple[float, ...]]] = []
        for target in targets:
            articulation = articulations.get(target.entity_id)
            if articulation is None:
                raise BlueprintExecutionError("STATE_UNAVAILABLE", f"missing live articulation {target.entity_id!r}")
            descriptor = descriptors[target.entity_id]
            values = dict(zip(articulation.joint_ids, articulation.positions, strict=True))
            units = dict(zip(articulation.joint_ids, articulation.position_units, strict=True))
            selected_positions: list[float] = []
            # Control axes are authored joint names. Scene state uses opaque
            # physical IDs, joined only through this entity's exact catalog.
            for axis, unit in zip(target.joint_ids, target.position_units, strict=True):
                matches = tuple(joint for joint in descriptor.joints if joint.authored_name == axis)
                if len(matches) != 1 or units.get(matches[0].joint_id) != unit:
                    raise BlueprintExecutionError(
                        "STATE_LAYOUT_MISMATCH", "live joints do not uniquely match admitted axis names and SI units"
                    )
                selected_positions.append(values[matches[0].joint_id])
            projected.append((target, tuple(selected_positions)))
        for target, positions in projected:
            self._commit_target_positions(target, positions)

    def _blueprint_resources(self, entries: tuple[AdmittedExecutionUnit, ...]) -> tuple[str, ...]:
        keys: set[str] = set()
        for entry in entries:
            for motion in entry.unit.motion_list:
                target = self._blueprint_motion_target(entry.unit, motion)
                keys.update(f"joint:{target.entity_id}:{axis}" for axis in target.joint_ids)
                keys.add(f"group:{target.entity_id}:{target.group}")
                profile = getattr(motion, "solver_profile", None)
                if profile is not None:
                    declaration = self._motion_solver(motion)
                    keys.add(f"solver:{entry.unit.robot}:{declaration.backend}")
                    if declaration.robot_model is not None:
                        # Captured holds on other groups are part of this plan's physical basis.
                        keys.update(f"joint:{target.entity_id}:{axis}" for axis in declaration.robot_model.joint_names)
                    # All possible payloads are frozen by admission. A preceding
                    # attachment node may change the current selection while
                    # this invocation waits for its solver reservation.
                    if self._task is not None:
                        for candidate in _program_units(self._task):
                            for attached in candidate.motion_list:
                                if isinstance(attached, CuroboAttachmentMotion) and attached.solver_profile == profile:
                                    keys.add(f"object:{self._attachment_entity_ids[attached.object]}")
                if isinstance(motion, (PhysicalAttachmentMotion, CuroboAttachmentMotion)):
                    keys.add(f"object:{self._attachment_entity_ids[motion.object]}")
                if isinstance(motion, PoseMotion) and motion.contact_exit is not None:
                    keys.add(f"object:{self._pose_entity_ids[motion.contact_exit.object]}")
                if isinstance(motion, RevoluteDoorMotion):
                    keys.add(f"object:{self._pose_entity_ids[motion.door.object]}")
                    keys.update(f"object:{self._pose_entity_ids[alias]}"
                                for alias in motion.robot_collision_exempt_objects)
                    release = self._external_door_release(motion)
                    if release is not None:
                        release_target = self._target_for_motion(release)
                        keys.add(f"group:{release_target.entity_id}:{release_target.group}")
                        keys.update(f"joint:{release_target.entity_id}:{axis}" for axis in release_target.joint_ids)
                pose_targets = tuple(motion_pose_targets(motion).values())
                if isinstance(motion, RevoluteDoorMotion) and motion_pose_target(motion) is not None:
                    pose_targets = (cast(PoseTarget, motion_pose_target(motion)),)
                for pose_target in pose_targets:
                    aliases = {item.from_object for item in pose_target.trans if item.from_object is not None}
                    if pose_target.pose.object is not None:
                        aliases.add(pose_target.pose.object)
                    keys.update(f"object:{self._pose_entity_ids[alias]}" for alias in aliases)
                if isinstance(motion, FluidMotion):
                    if isinstance(motion.effect, ConfiguredFluidEffect):
                        keys.add(f"emitter:{motion.effect.emitter_id}")
                    elif motion.effect.source.entity_alias is not None:
                        keys.add(f"object:{self._fluid_source_entity_ids[motion.effect.source.entity_alias]}")
        return tuple(sorted(keys))

    async def _execute_blueprint_entries(
        self,
        node: BlueprintNode,
        entries: tuple[AdmittedExecutionUnit, ...],
        invocation_id: str,
    ) -> Mapping[str, object]:
        token = self._invocation_context.set(invocation_id)
        try:
            if node.kind != "action" or len(entries) != 1 or not isinstance(entries[0].unit, ActionConfig):
                raise BlueprintExecutionError("ACTION_REQUIRED", "physical execution requires one admitted Action")
            entry = entries[0]
            for boundary, ordinal in self._checkpoint_boundaries:
                if boundary.before_node == node.id and (
                    self._resume_checkpoint_boundary is None or (boundary, ordinal) != self._resume_checkpoint_boundary
                ):
                    if not isinstance(entry.unit, ActionConfig):
                        raise PluginContractError("checkpoint boundary requires an Action")
                    await self._save_checkpoint_before_node(entry.unit, ordinal, boundary)
            count = await self._execute_action(entry, entry.unit, entry.ordinal)
            self._blueprint_motions_completed += count
            if isinstance(entry.unit, ActionConfig):
                self._blueprint_actions_completed += 1
            return {"motion_count": count}
        except (PlanningCaptureError, SceneCommandError) as error:
            raise BlueprintExecutionError(str(error.code), str(error)) from error
        except ControlSessionError as error:
            raise BlueprintExecutionError("CONTROL_SETTLEMENT_UNKNOWN", str(error)) from error
        except ControlValidationError as error:
            raise BlueprintExecutionError("CONTROL_REJECTED", str(error)) from error
        except FluidEffectExecutionError as error:
            code = (
                "GENERATION_CHANGED"
                if error.code.value == "generation_changed"
                else f"FLUID_{error.code.value.upper()}"
            )
            raise BlueprintExecutionError(code, str(error)) from error
        except VisualizationOverlayExecutionError as error:
            code = (
                "RESOURCE_SETTLEMENT_UNKNOWN"
                if error.code.value == "cleanup_failure"
                else f"OVERLAY_{error.code.value.upper()}"
            )
            raise BlueprintExecutionError(code, str(error)) from error
        except _CapturedControlError as error:
            failure = BlueprintExecutionError(error.code, str(error))
            for note in getattr(error, "__notes__", ()):
                failure.add_note(note)
            raise failure from error
        except PluginContractError as error:
            failure = BlueprintExecutionError("MOTION_EXECUTION_FAILED", str(error))
            for note in getattr(error, "__notes__", ()):
                failure.add_note(note)
            raise failure from error
        finally:
            self._invocation_context.reset(token)
            if invocation_id in self._blueprint_unsettled:
                raise BlueprintExecutionError(
                    "RESOURCE_SETTLEMENT_UNKNOWN", "an effect did not prove settlement; stop this execution"
                )

    def _publish_execution_terminal(
        self,
        topic: str,
        status: str,
        error: BaseException,
        *,
        details: Mapping[str, object] | None = None,
    ) -> None:
        try:
            self._publish(
                topic,
                {
                    "terminal_status": status,
                    "error_type": type(error).__name__,
                    "message": (str(error) or type(error).__name__)[:1024],
                    **({} if details is None else details),
                },
            )
        except BaseException as publish_error:
            error.add_note(
                f"additional Mission terminal-event publication failure: "
                f"{type(publish_error).__name__}: {publish_error}"
            )

    def _request_run_completion(
        self,
        *,
        outcome: RunCompletionOutcome,
        reason_code: str,
        summary: Mapping[str, object],
    ) -> None:
        if self._completion_requested:
            return
        lifecycle = self._lifecycle
        if lifecycle is None:
            raise PluginContractError("FastSim Mission run.lifecycle service is unavailable")
        request = RunCompletionRequest(
            request_id=f"{self._binding.instance}:mission-terminal",
            outcome=outcome,
            reason_code=reason_code,
            summary=summary,
        )
        receipt = lifecycle.request_completion(request)
        self._completion_requested = True
        # The Core admission can win before Record's required finalizer runs.
        # Persist its evidence without changing the established Run outcome.
        try:
            self._persist_completion_receipt(lifecycle, request, receipt)
        except Exception as error:
            self._completion_receipt_error = f"{type(error).__name__}: {error}"
            logging.getLogger(__name__).warning(
                "Mission completion admission artifact unavailable: %s", self._completion_receipt_error
            )

    def _persist_completion_receipt(
        self,
        lifecycle: _RunLifecycle,
        request: RunCompletionRequest,
        receipt: RunCompletionReceipt,
    ) -> None:
        if type(receipt) is not RunCompletionReceipt:
            raise PluginContractError("run.lifecycle returned no official RunCompletionReceipt")
        snapshot = lifecycle.snapshot
        if (
            self._run_id is None
            or self._plan_digest is None
            or (snapshot.run_id != self._run_id or snapshot.plan_digest != self._plan_digest)
        ):
            raise PluginContractError("completion lifecycle snapshot has a different Run identity")
        if receipt.request_id != request.request_id or receipt.requester_instance != self._binding.instance:
            raise PluginContractError("completion receipt has a different request or plugin identity")
        winner = snapshot.winning_request
        if not isinstance(winner, Mapping) or (
            winner.get("requester_instance") != receipt.winning_instance
            or winner.get("completion_sequence") != receipt.winning_sequence
        ):
            raise PluginContractError("completion receipt disagrees with the Core winning request")
        if receipt.won and (
            winner.get("request_id") != request.request_id
            or winner.get("outcome") != request.outcome.value
            or winner.get("reason_code") != request.reason_code
        ):
            raise PluginContractError("Mission completion request did not match the Core winner")
        directory = self._blueprint_directory
        if directory is None:
            raise PluginContractError("Mission completion has no prepared artifact directory")
        document = {
            "schema": "fastsim-mission-completion-admission/1",
            "run_id": self._run_id,
            "plan_digest": self._plan_digest,
            "plugin_instance": self._binding.instance,
            "request": {
                "request_id": request.request_id,
                "outcome": request.outcome.value,
                "reason_code": request.reason_code,
            },
            "receipt": {
                "schema": receipt.schema,
                "request_id": receipt.request_id,
                "requester_instance": receipt.requester_instance,
                "completion_sequence": receipt.completion_sequence,
                "won": receipt.won,
                "winning_instance": receipt.winning_instance,
                "winning_sequence": receipt.winning_sequence,
            },
            "winner": {
                "request_id": winner.get("request_id"),
                "requester_instance": winner.get("requester_instance"),
                "completion_sequence": winner.get("completion_sequence"),
                "outcome": winner.get("outcome"),
                "reason_code": winner.get("reason_code"),
            },
            "verification": {
                "run_identity_matches_lifecycle": True,
                "winner_matches_lifecycle": True,
                "core_final_outcome_verified": False,
                "recording_integrity_verified": False,
            },
            "meaning": "Core accepted this completion request; final Run outcome and Record integrity are separate.",
        }
        directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        destination = directory / "mission-completion-receipt.json"
        payload = json.dumps(document, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8")
        with tempfile.NamedTemporaryFile(dir=directory, prefix=destination.name + ".", delete=False) as stream:
            temporary = Path(stream.name)
            try:
                os.fchmod(stream.fileno(), 0o600)
                stream.write(payload)
                stream.flush()
                os.fsync(stream.fileno())
            except BaseException:
                temporary.unlink(missing_ok=True)
                raise
        try:
            os.replace(temporary, destination)
        except BaseException:
            temporary.unlink(missing_ok=True)
            raise

    def _request_completion_after_error(
        self,
        *,
        outcome: RunCompletionOutcome,
        reason_code: str,
        summary: Mapping[str, object],
        error: BaseException,
    ) -> None:
        try:
            self._request_run_completion(
                outcome=outcome,
                reason_code=reason_code,
                summary=summary,
            )
        except BaseException as completion_error:
            error.add_note(
                f"additional Mission run-completion failure: {type(completion_error).__name__}: {completion_error}"
            )

    def _complete_unscheduled_cancellation(self, stop_reason: str) -> None:
        error = asyncio.CancelledError(
            f"Mission stopped before its worker entered cancellation handling: {stop_reason}"
        )
        self._execution_state = MissionExecutionState.CANCELLED
        self._publish_execution_terminal(
            "mission.cancelled",
            "cancelled",
            error,
            details={"stop_reason": stop_reason},
        )
        self._request_completion_after_error(
            outcome=RunCompletionOutcome.CANCELLED,
            reason_code="MISSION_CANCELLED",
            summary={"stop_reason": stop_reason},
            error=error,
        )

    async def _submit_captured_motion(
        self,
        client: PluginClient,
        *,
        target: _MissionTargetState,
        motion: JointMotion | NavigationMotion | PoseMotion | MultiPoseMotion | RevoluteDoorMotion,
        ordinal: int,
        pose_candidates: tuple[PoseEntry, ...] | Mapping[str, tuple[PoseEntry, ...]] | None = None,
        grasp_collision_entity_id: str | None = None,
    ) -> _CapturedMotionOutcome:
        try:
            async with asyncio.timeout(self._motion_timeout_s):
                return await self._submit_captured_motion_bounded(
                    client,
                    target=target,
                    motion=motion,
                    ordinal=ordinal,
                    pose_candidates=pose_candidates,
                    grasp_collision_entity_id=grasp_collision_entity_id,
                )
        except TimeoutError as error:
            raise _CapturedControlError(
                "CONTROL_SETTLEMENT_UNKNOWN",
                f"Mission Motion {motion.name!r} exceeded its end-to-end motion_timeout_s={self._motion_timeout_s:g}",
            ) from error

    async def _submit_captured_motion_bounded(
        self,
        client: PluginClient,
        *,
        target: _MissionTargetState,
        motion: JointMotion | NavigationMotion | PoseMotion | MultiPoseMotion | RevoluteDoorMotion,
        ordinal: int,
        pose_candidates: tuple[PoseEntry, ...] | Mapping[str, tuple[PoseEntry, ...]] | None = None,
        grasp_collision_entity_id: str | None = None,
        physical_duration_s: float | None = None,
        physical_hold_joint_ids: tuple[str, ...] = (),
        physical_admission: Callable[[PlanningCaptureView, dict[str, float], float], Mapping[str, float]] | None = None,
        physical_expected_motion_entities: tuple[str, ...] = (),
        _release_reference_owner: object | None = None,
    ) -> _CapturedMotionOutcome:
        if _release_reference_owner is not None and (
            not isinstance(motion, JointMotion) or motion.solver_profile is not None
            or motion.goalset is not None or motion.completion != "all_frames_applied"
            or physical_admission is None or physical_duration_s is None
        ):
            raise PluginContractError("continuous release requires an explicit bounded physical jaw admission")
        if physical_duration_s is not None and (
            not isinstance(motion, JointMotion)
            or motion.solver_profile is not None
            or isinstance(physical_duration_s, bool)
            or not math.isfinite(physical_duration_s)
            or physical_duration_s <= 0
        ):
            raise PluginContractError("physical duration override requires a positive unprofiled joint motion")
        if physical_hold_joint_ids and (
            not isinstance(motion, JointMotion) or motion.solver_profile is not None or motion.goalset is not None
            or type(physical_hold_joint_ids) is not tuple
            or len(set(physical_hold_joint_ids)) != len(physical_hold_joint_ids)
            or not set(physical_hold_joint_ids) <= set(motion.joints)
        ):
            raise PluginContractError("physical captured holds require unique explicit unprofiled joint axes")
        if (physical_admission is not None or physical_expected_motion_entities) and (
            not isinstance(motion, JointMotion) or motion.solver_profile is not None or motion.goalset is not None
            or (physical_admission is not None and not callable(physical_admission))
            or type(physical_expected_motion_entities) is not tuple
            or any(type(name) is not str or not name or name != name.strip()
                   for name in physical_expected_motion_entities)
            or len(set(physical_expected_motion_entities)) != len(physical_expected_motion_entities)
            or (physical_expected_motion_entities and target.entity_id not in physical_expected_motion_entities)
        ):
            raise PluginContractError("physical admission requires unprofiled joints and exact motion entities")
        if isinstance(motion, PoseMotion) and motion.contact_exit is not None:
            if isinstance(pose_candidates, Mapping) or not pose_candidates or len(pose_candidates) != 1:
                raise PluginContractError("contact_exit requires exactly one admitted pose candidate")
            from ._contact_exit_runtime import run_contact_exit

            return await run_contact_exit(self, target=target, motion=motion, ordinal=ordinal,
                                          pose_candidates=pose_candidates)
        if isinstance(motion, RevoluteDoorMotion):
            if isinstance(pose_candidates, Mapping):
                raise PluginContractError("revolute_door cannot use multi-EE pose candidates")
            return await self._submit_revolute_door_bounded(
                target=target,
                motion=motion,
                ordinal=ordinal,
                pose_candidates=pose_candidates,
            )
        if isinstance(motion, (JointMotion, PoseMotion, MultiPoseMotion)) and motion.solver_profile is not None:
            if isinstance(motion, MultiPoseMotion) and self._solver_backends.get(motion.solver_profile) != "curobo":
                raise PluginContractError("MultiPoseMotion requires collision-aware curobo planning")
            if self._solver_backends.get(motion.solver_profile) == "lula":
                assert not isinstance(motion, MultiPoseMotion)
                if isinstance(pose_candidates, Mapping):
                    raise PluginContractError("Lula cannot use multi-EE pose candidates")
                return await self._submit_lula_arm_bounded(
                    client=client,
                    target=target,
                    motion=motion,
                    ordinal=ordinal,
                    pose_candidates=pose_candidates,
                    grasp_collision_entity_id=grasp_collision_entity_id,
                )
            return await self._submit_profiled_arm_bounded(
                target=target,
                motion=motion,
                ordinal=ordinal,
                pose_candidates=pose_candidates,
                grasp_collision_entity_id=grasp_collision_entity_id,
            )
        if isinstance(motion, NavigationMotion) and motion.solver_profile is not None:
            positions, observation = await self._submit_profiled_navigation_bounded(
                target=target,
                motion=motion,
                ordinal=ordinal,
            )
            return _CapturedMotionOutcome(positions, observation)

        if isinstance(motion, (PoseMotion, MultiPoseMotion)):
            raise PluginContractError(f"Mission PoseMotion {motion.name!r} requires an arm solver_profile")

        for attempt in range(_CAPTURE_STALE_RETRY_LIMIT + 1):
            source = await client.capture(
                target.actor,
                target.group,
                geometry=True if physical_admission is not None else self._direct_capture_geometry,
                timeout=self._motion_timeout_s,
            )
            try:
                live = source.view.target(target.actor, target.group)
                self._validate_captured_target(target, live)
                reference_session = self._session
                if _release_reference_owner is not None and (
                    physical_admission is None or not isinstance(motion, JointMotion)
                    or motion.completion != "all_frames_applied" or reference_session is None
                    or tuple(live.joint_ids) != target.joint_ids
                ):
                    raise PluginContractError("continuous release requires its complete bounded jaw transaction")
                evidence = await self._capture_evidence(
                    source,
                    live,
                    expected_geometry=True if physical_admission is not None else None,
                )
                path: tuple[tuple[float, ...], ...]
                continuous_direct = (
                    self._preserve_direct_joint_reference and isinstance(motion, JointMotion)
                    and motion.completion == "all_frames_applied" and motion.goalset is None
                    and physical_duration_s is None and not physical_hold_joint_ids
                    and physical_admission is None and _release_reference_owner is None
                )
                if isinstance(motion, JointMotion):
                    captured_motion = motion
                    if physical_hold_joint_ids:
                        # A hold replaces a previous drive target at this
                        # physical transaction's own observation, never at the
                        # preceding QP capture or its commanded aperture.
                        current = dict(zip(live.joint_ids, live.positions, strict=True))
                        captured_motion = replace(motion, joints={
                            **motion.joints, **{name: current[name] for name in physical_hold_joint_ids},
                        })
                    positions, direct_policy, hold_corrections = self._bounded_direct_joint_endpoint(
                        source.view.planning.scene_catalog, target, captured_motion, live.positions,
                        preserve_exact_holds=bool(
                            physical_hold_joint_ids or physical_admission is not None
                            or _release_reference_owner is not None
                        ),
                    )
                    path = (live.positions, positions)
                    if continuous_direct:
                        if reference_session is None:
                            raise PluginContractError("direct joint continuity requires the owned session")
                        references = self._control_references.positions(
                            source.view.planning.run_id, source.view.planning.generation,
                            reference_session.session_id, target.entity_id,
                        )
                        previous = {name: references[name] for name in motion.joints if name in references}
                        if previous:
                            if set(previous) != set(motion.joints):
                                raise PluginContractError("direct joint continuity requires complete owned references")
                            if any(not math.isfinite(value) for value in previous.values()):
                                raise PluginContractError("direct joint continuity requires finite owned references")
                            # Validate prior applied targets as explicit commands.
                            # Contact compression is not an arm tracking error.
                            self._bounded_direct_joint_endpoint(
                                source.view.planning.scene_catalog, target,
                                replace(motion, joints=previous), live.positions,
                            )
                            path = (tuple(previous.get(name, value) for name, value in zip(
                                live.joint_ids, live.positions, strict=True,
                            )), positions)
                else:
                    wrapped = self._navigation_joint_positions(target, motion)
                    positions = self._continuous_navigation_joint_positions(
                        live.positions,
                        (wrapped,),
                    )[0]
                    from fastsim_plugin_mission.task.motions.joint_policy import (
                        resolve_joint_policy,
                        validate_held_path,
                    )

                    policy = resolve_joint_policy(
                        dict(zip(live.joint_ids, live.positions, strict=True)),
                        free_joints=motion.free_joints,
                        unspecified_joints=motion.unspecified_joints,
                    )
                    path = (live.positions, positions)
                    validate_held_path(policy, live.joint_ids, path)
                clock = self._physical_joint_clock()
                requested_duration = self._motion_duration_s if physical_duration_s is None else physical_duration_s
                timing = physical_joint_path_timing(
                    source.view.planning.scene_catalog,
                    entity_id=target.entity_id,
                    axes=live.joint_ids,
                    position_units=live.position_units,
                    path=path,
                    requested_interval_s=requested_duration / (len(path) - 1),
                    physics_hz=clock.physics_hz,
                    rate_policy=clock.rate_policy,
                    max_command_rate_hz=target.descriptor.max_command_rate_hz,
                    timeout_s=self._motion_timeout_s,
                )
                if physical_admission is not None:
                    assert isinstance(motion, JointMotion)
                    requested_joints = dict(captured_motion.joints)
                    admission_duration = timing.scheduled_duration_s
                    admitted = await self._run_retained_thread(
                        f"physical-admission:{ordinal}:{attempt}", physical_admission,
                        source.view.planning, dict(requested_joints), admission_duration,
                    )
                    if (not isinstance(admitted, Mapping) or set(admitted) != set(requested_joints)
                            or any(isinstance(value, bool) or not isinstance(value, (int, float))
                                   or not math.isfinite(value) for value in admitted.values())):
                        raise PluginContractError("physical admission requires the same finite named joint targets")
                    admitted_joints = dict(admitted)
                    current_positions = dict(zip(live.joint_ids, live.positions, strict=True))
                    if any(not min(current_positions[name], requested_joints[name]) <= value
                           <= max(current_positions[name], requested_joints[name])
                           for name, value in admitted_joints.items()):
                        raise PluginContractError("physical admission targets exceeded the captured request segment")
                    if isinstance(admitted, _RetainedReleaseHoldTargets):
                        if admitted_joints != {name: current_positions[name] for name in requested_joints}:
                            raise PluginContractError("retained release hold requires full fresh actual holds")
                        # This decision leaves the retained worker normally.
                        # Raise only here, before any physical control frames;
                        # the capture still closes through the usual finally.
                        raise _AppliedReleaseHoldRetained
                    captured_motion = replace(captured_motion, joints=admitted_joints)
                    positions, direct_policy, hold_corrections = self._bounded_direct_joint_endpoint(
                        source.view.planning.scene_catalog, target, captured_motion, live.positions,
                        preserve_exact_holds=True,
                    )
                    path = (live.positions, positions)
                    if isinstance(admitted, _ReleaseReferenceTargets):
                        if (reference_session is None or self._session is not reference_session
                                or (self._run_id, self._plan_digest) != (
                                    source.view.planning.run_id, source.view.planning.plan_digest)):
                            raise PluginContractError("continuous release lost its session, Run or plan")
                        reference_scope = (
                            source.view.planning.run_id, source.view.planning.generation,
                            reference_session.session_id, target.entity_id,
                            source.view.planning.plan_digest, target.joint_ids,
                        )
                        first = _consume_release_reference(
                            admitted, owner=_release_reference_owner, view=source.view.planning,
                            scope=reference_scope, raw=live.positions, requested=requested_joints,
                            duration_s=admission_duration,
                            references=self._control_references.positions(*reference_scope[:4]),
                        )
                        path = first, positions
                    timing = physical_joint_path_timing(
                        source.view.planning.scene_catalog,
                        entity_id=target.entity_id, axes=live.joint_ids, position_units=live.position_units,
                        path=path, requested_interval_s=requested_duration / (len(path) - 1),
                        physics_hz=clock.physics_hz, rate_policy=clock.rate_policy,
                        max_command_rate_hz=target.descriptor.max_command_rate_hz, timeout_s=self._motion_timeout_s,
                    )
                    if timing.scheduled_duration_s > admission_duration + 1e-12:
                        raise PluginContractError("physical admission did not cover the scheduled command duration")
                    self._publish("mission.revolute_door.release.admitted", {
                        "ordinal": ordinal, "motion": motion.name, "attempt": attempt,
                        "capture_id": source.view.planning.capture_id,
                        "generation": source.view.planning.generation,
                        "sim_tick": source.view.planning.publication.sim_tick,
                        "sim_time_s": source.view.planning.observation_ref.sim_time_s,
                        "requested_joints": requested_joints, "joints": admitted_joints,
                        "admission_duration_s": admission_duration,
                        "scheduled_duration_s": timing.scheduled_duration_s,
                        "expected_motion_entities": physical_expected_motion_entities,
                        "first_frame_joints": dict(zip(live.joint_ids, path[0], strict=True)),
                        "continuous_applied_reference": isinstance(admitted, _ReleaseReferenceTargets),
                    })
                self._publish("mission.motion.time_parameterized", {
                    "ordinal": ordinal, "motion": motion.name, "entity_id": target.entity_id, "attempt": attempt,
                    "requested_duration_s": requested_duration,
                    "velocity_limited_duration_s": timing.velocity_limited_interval_s * (len(path) - 1),
                    "scheduled_duration_s": timing.scheduled_duration_s,
                    "physics_hz": clock.physics_hz, "rate_policy": clock.rate_policy,
                    "duration_s": timing.interval_s * (len(path) - 1),
                    "missing_velocity_limits": timing.missing_velocity_limits,
                    "missing_limit_policy": "authored-duration",
                    **({"direct_joint_command": self._direct_joint_command_diagnostic(
                        target, path, direct_policy, hold_corrections,
                        capture_id=source.view.planning.capture_id,
                        generation=source.view.planning.generation,
                        sim_tick=source.view.planning.publication.sim_tick,
                    )} if isinstance(motion, JointMotion) else {}),
                })
                dt = timing.interval_s
                result = await client.control.joints(
                    path,
                    source=source,
                    dt=dt,
                    motion_contract="physical-joints",
                    expected_motion_entities=physical_expected_motion_entities or (target.entity_id,),
                    wait_until_settled=not (isinstance(motion, JointMotion)
                                            and motion.completion == "all_frames_applied"),
                    timeout=self._motion_timeout_s,
                )
                if not result.ok:
                    failure = _CapturedControlError.from_result(
                        result,
                        f"Mission Motion {motion.name!r} public capture/control failed with "
                        f"{result.status}: {result.message}",
                    )
                    if failure.code in {"CONTROL_SETTLEMENT_UNKNOWN", "GENERATION_CHANGED"}:
                        raise failure
                    if result.status is PluginControlStatus.CAPTURE_STALE:
                        # The public facade can reject revalidation before it
                        # constructs or submits a chunk. This exact empty result
                        # proves no application without a terminal SDK receipt.
                        unsubmitted = (
                            type(result) is PluginControlResult
                            and result.chunk_id is None
                            and result.raw.admission is None
                            and result.raw.terminal is None
                            and result.track_results == ()
                        )
                        if (_release_reference_owner is not None or continuous_direct) and (
                            not unsubmitted and (result.raw.terminal is None or not self._is_safe_freshness_retry(
                                ControlValidationError(result.message), result.raw.terminal,
                            ))
                        ):
                            if continuous_direct and reference_session is not None:
                                self._control_references.forget_positions(
                                    source.view.planning.run_id, source.view.planning.generation,
                                    reference_session.session_id, target.entity_id, live.joint_ids,
                                )
                            raise PluginContractError(
                                "continuous release stale result did not prove zero application"
                                if _release_reference_owner is not None else
                                "continuous direct joint stale result did not prove zero application"
                            )
                        if attempt < _CAPTURE_STALE_RETRY_LIMIT:
                            continue
                        raise failure
                    if (
                        isinstance(motion, JointMotion) and motion.completion == "all_frames_applied"
                    ) or not self._accepts_controller_settle_timeout(result.raw.terminal):
                        raise failure
                if isinstance(motion, JointMotion) and motion.completion == "all_frames_applied":
                    terminal = result.raw.terminal
                    if terminal is None or terminal.status is not ChunkStatus.SUCCEEDED:
                        raise PluginContractError("bounded joint command did not complete successfully")
                    control_observation = terminal.final_observation
                    if not isinstance(control_observation, ControlObservationRef):
                        raise PluginContractError("bounded joint command omitted final observation")
                    if (_release_reference_owner is not None or continuous_direct) and (
                                reference_session is None or self._session is not reference_session
                                or any(isinstance(value, bool) or not isinstance(value, int)
                                       for value in (terminal.planned_frames, terminal.applied_frames))
                                or terminal.planned_frames != len(path)
                                or terminal.applied_frames != terminal.planned_frames
                                or isinstance(terminal.applied_batches, bool)
                                or not isinstance(terminal.applied_batches, int) or terminal.applied_batches <= 0
                                or control_observation.run_id != source.view.planning.run_id
                                or control_observation.generation != source.view.planning.generation
                                or (self._run_id, self._plan_digest) != (
                                    source.view.planning.run_id, source.view.planning.plan_digest)):
                        if continuous_direct and reference_session is not None:
                            self._control_references.forget_positions(
                                source.view.planning.run_id, source.view.planning.generation,
                                reference_session.session_id, target.entity_id, live.joint_ids,
                            )
                        raise PluginContractError(
                            "release reference requires exact complete actual frame application"
                            if _release_reference_owner is not None else
                            "direct joint reference requires exact complete actual frame application"
                        )
                else:
                    control_observation = self._require_controller_convergence(
                        result.raw.terminal,
                        motion_name=motion.name,
                    )
                if self._session is None:
                    raise PluginContractError("physical joint references require the owned control session")
                self._control_references.record_completed_positions(
                    control_observation.run_id,
                    control_observation.generation,
                    self._session.session_id,
                    target.entity_id,
                    dict(zip(live.joint_ids, positions, strict=True)),
                )
                self._world_capture_evidence.append(evidence)
                self._publish(
                    "mission.capture.completed",
                    {
                        "ordinal": ordinal,
                        "capture_id": evidence.capture_id,
                        "actor": evidence.actor,
                        "group": evidence.group,
                        "generation": evidence.generation,
                        "sim_tick": evidence.sim_tick,
                        "world_revision": evidence.world_revision,
                        "catalog_revision": evidence.catalog_revision,
                        "geometry_revision": evidence.geometry_revision,
                        "geometry_transform_revision": evidence.geometry_transform_revision,
                        "geometry_transform_count": evidence.geometry_transform_count,
                        "geometry_resource_reference_count": evidence.geometry_resource_reference_count,
                        "geometry_resource_count": len(evidence.resources),
                        "scene_state_sha256": evidence.scene_state_sha256,
                        "frame_transforms_sha256": evidence.frame_transforms_sha256,
                        "geometry_transforms_sha256": evidence.geometry_transforms_sha256,
                    },
                )
                return _CapturedMotionOutcome(positions, control_observation)
            finally:
                if not source.closed:
                    await source.close()
        raise AssertionError("bounded Mission capture-stale retry loop did not return")

    async def _submit_lula_arm_bounded(
        self,
        *,
        client: PluginClient,
        target: _MissionTargetState,
        motion: JointMotion | PoseMotion,
        ordinal: int,
        pose_candidates: tuple[PoseEntry, ...] | None,
        grasp_collision_entity_id: str | None,
    ) -> _CapturedMotionOutcome:
        """Plan one pose path with Lula and submit its sampled trajectory."""

        profile = motion.solver_profile
        solver_session = self._solver_session
        if profile is None or solver_session is None:
            raise PluginContractError("Lula planning requires a Task-owned solver session")
        if not isinstance(motion, PoseMotion):
            raise PluginContractError(f"Lula solver profile {profile!r} supports PoseMotion only")
        if not pose_candidates:
            raise PluginContractError(f"Mission PoseMotion {motion.name!r} has no frozen admitted pose candidates")
        if grasp_collision_entity_id is not None:
            raise PluginContractError(
                "Lula task-space trajectories are collision-unaware and cannot be used for collision-filtered grasp"
            )
        goal_candidates = tuple(
            candidate for candidate in pose_candidates for _ in range(motion.target.variants_per_root)
        )

        for attempt in range(_CAPTURE_STALE_RETRY_LIMIT + 1):
            source = await client.capture(
                target.actor,
                target.group,
                ee=(motion.ee if motion.target.pose.frame is PoseFrame.EE else None),
                geometry=False,
                timeout=self._motion_timeout_s,
            )
            try:
                live = source.view.target(target.actor, target.group)
                self._validate_captured_target(target, live)
                planning = source.view.planning
                if planning.profile != "static":
                    raise PluginContractError("Lula planning requires a static public planning capture")
                frame_id = FrameId.planning(
                    target.entity_id,
                    planning.scene_state.sequence,
                    planning.capture_id,
                )
                declaration = self._motion_solver(motion)
                assert declaration.robot_model is not None and declaration.motion is not None
                physical_start = self._captured_joint_state(
                    planning,
                    target,
                    declaration.robot_model.joint_names,
                    frame_id,
                )
                carrier = self._solver_carrier_for(profile, target)
                carrier_anchor: tuple[float, float, float] | None
                moving_xy = bool(carrier and set(carrier) - set(declaration.motion.lock_joints))
                if moving_xy:
                    start, carrier_anchor = self._translate_lula_carrier_state(
                        physical_start, carrier, declaration.motion.lock_joints,
                    )
                else:
                    start, carrier_anchor = self._rebase_arm_joint_state(physical_start, carrier)
                uncorrected_start = start
                start, hold_corrections = self._numerical_captured_hold_state(
                    planning, target, start, declaration.motion.lock_joints, carrier,
                )
                captured = dict(zip(physical_start.joint_names, physical_start.position, strict=True))
                self._validate_tree_holds(planning, target.entity_id, declaration.motion.lock_joints)
                numeric = declaration.motion.capture(dict(zip(start.joint_names, start.position, strict=True)))
                numeric = captured_lula_limits(
                    numeric, live, declaration.robot_model.joint_units, carrier,
                    translation_anchor=carrier_anchor if moving_xy else None,
                )
                applied = solver_session.configure_motion(profile, numeric)
                if isinstance(applied, SolverErr):
                    raise PluginContractError(f"Lula motion configuration failed: {applied.error.message}")
                self._publish_captured_hold_roundoff(
                    planning, target, physical_start, uncorrected_start, start, hold_corrections,
                    solver_profile=profile, ordinal=ordinal, backend="lula",
                )
                reference_link = declaration.robot_reference_link or declaration.robot_model.root_link
                robot_root = self._aligned_lula_robot_root(
                    solver_session,
                    profile,
                    planning,
                    target,
                    start,
                    reference_link,
                )
                request = PosePlanRequest(
                    start_state=start,
                    goals=self._captured_world_pose_goals(
                        planning,
                        (self._fastsim_pose_transform(
                            live.world_T_ee.target_T_source, self._captured_lula_world_frame(planning, target),
                        ) if motion.target.pose.frame is PoseFrame.EE and live.world_T_ee is not None else None),
                        target,
                        motion,
                        pose_candidates,
                        frame_id,
                        robot_root,
                    ),
                    robot_root=robot_root,
                )
                arm_context = ArmPlanningContext(
                    revision=planning.scene_state.sequence,
                    collision_world=CollisionWorld.empty(
                        frame_id,
                        revision=planning.scene_state.sequence,
                    ),
                    robot_root=robot_root,
                    attachments=RobotAttachmentState.empty(
                        target.entity_id,
                        revision=planning.scene_state.sequence,
                    ),
                )
                context_result = solver_session.apply_arm_context(profile, arm_context)
                if isinstance(context_result, SolverErr):
                    raise PluginContractError(f"Mission Lula context update failed: {context_result.error.message}")
                plan = await self._run_retained_thread(
                    f"lula-plan:{ordinal:08d}:{attempt:04d}",
                    self._plan_profiled_arm,
                    profile,
                    request,
                    on_cancel=partial(self._cancel_active_solver, profile),
                )
                trajectory = plan.trajectory
                if plan.status is not PlanStatus.SUCCESS or trajectory is None:
                    raise PluginContractError(f"Mission Lula solver {profile!r} failed with status {plan.status.value}")
                expected_generator = plan.diagnostics.get("generator")
                if type(expected_generator) is not str or expected_generator not in {
                    "CapturedKinematics+LulaCSpace", "CapturedKinematics+BoundedQuintic",
                }:
                    raise PluginContractError(
                        f"Mission Lula solver {profile!r} did not identify the required captured C-space generator"
                    )
                if plan.diagnostics.get("collision_checked") is not False:
                    raise PluginContractError(
                        f"Mission Lula solver {profile!r} reported invalid collision-checking semantics"
                    )
                self._validate_profiled_arm_trajectory(
                    trajectory,
                    target=target,
                    start=start,
                    goal=None,
                    solver_profile=profile,
                    tolerance=1.0e-5,
                )
                if trajectory.dt is None:
                    raise PluginContractError(f"Mission Lula solver {profile!r} trajectory omitted dt")
                solver_trajectory_dt = trajectory.dt
                solver_trajectory = trajectory
                if carrier_anchor is not None:
                    trajectory = self._restore_planar_base_trajectory(trajectory, carrier_anchor)
                trajectory = self._control_trajectory(
                    trajectory,
                    target,
                    {name: captured[name] for name in declaration.motion.lock_joints},
                )
                trajectory = self._resample_lula_trajectory(
                    trajectory,
                    max_command_rate_hz=live.descriptor.max_command_rate_hz,
                )
                if trajectory.dt is None:
                    raise AssertionError("resampled Mission Lula trajectory omitted dt")
                trajectory_dt = trajectory.dt
                recovery_intervals = plan.diagnostics.get("captured_start_recovery_intervals", 0)
                if recovery_intervals:
                    if type(recovery_intervals) is not int or recovery_intervals != 1:
                        raise PluginContractError("Lula reported an invalid captured-start recovery interval count")
                    clock = self._physical_joint_clock()
                    trajectory = admit_lula_start_recovery(
                        trajectory, live, solver_dt=solver_trajectory_dt,
                        physics_hz=clock.physics_hz, rate_policy=clock.rate_policy,
                    )
                selected_goal_index = plan.selected_goal_index
                if selected_goal_index is None and len(goal_candidates) == 1:
                    selected_goal_index = 0
                if (
                    type(selected_goal_index) is not int
                    or selected_goal_index < 0
                    or selected_goal_index >= len(goal_candidates)
                ):
                    raise PluginContractError(
                        f"Mission Lula solver {profile!r} omitted a valid selected pose-goal index"
                    )
                selected_pose_candidate = goal_candidates[selected_goal_index].name
                evidence = self._capture_evidence_from_view(planning, target, live.positions)
                same_state = not recovery_intervals and all(
                    abs(value - expected) <= 1.0e-5
                    for waypoint in trajectory.position
                    for value, expected in zip(waypoint, live.positions, strict=True)
                )
                common_postprocess = {
                    "verification_mode": "lula_task_space_trajectory",
                    "carrier_coordinates": "translated_physical_xy" if moving_xy else "held_rebased",
                    "physical_base_control_submission": "atomic_with_arm" if moving_xy else "none",
                    "collision_checked": False,
                    "control_submission": ("none_same_state" if same_state else "fastsim_easy_joint_path"),
                    "solver_profile": profile,
                    "solver_operation": "plan_to_pose",
                    "trajectory_generator": expected_generator,
                    "captured_start_recovery_intervals": recovery_intervals,
                    "trajectory_waypoint_count": len(trajectory.position),
                    "trajectory_dt_s": trajectory_dt,
                    "trajectory_duration_s": trajectory_dt * (len(trajectory.position) - 1),
                    "trajectory_sha256": _sha256_json(trajectory.position),
                    "solver_trajectory_waypoint_count": len(solver_trajectory.position),
                    "solver_trajectory_dt_s": solver_trajectory_dt,
                    "solver_trajectory_duration_s": solver_trajectory_dt * (len(solver_trajectory.position) - 1),
                    "verified_target_positions_sha256": _sha256_json(trajectory.position[-1]),
                    "selected_pose_candidate": selected_pose_candidate,
                    "capture_id": planning.capture_id,
                    "generation": planning.generation,
                    "sim_tick": planning.publication.sim_tick,
                    "position_units": target.position_units,
                }
                if same_state:
                    self._world_capture_evidence.append(evidence)
                    self._publish_lula_capture_completed(
                        evidence,
                        target=target,
                        solver_profile=profile,
                        ordinal=ordinal,
                        trajectory=trajectory,
                        generator=expected_generator,
                    )
                    return _CapturedMotionOutcome(
                        trajectory.position[-1],
                        None,
                        postprocess_payload=common_postprocess,
                        selected_pose_candidate=selected_pose_candidate,
                    )

                reference_session = self._session
                # A Lula-only Mission can use the public client before this
                # plugin opens its own QP/cuRobo session. There is no earlier
                # owned drive reference to replace in that case.
                reference_scope = (None if reference_session is None else (
                    planning.run_id, planning.generation, reference_session.session_id, target.entity_id))
                try:
                    result = await client.control.joints(
                        trajectory.position,
                        source=source,
                        dt=trajectory_dt,
                        expected_motion_entities=(target.entity_id,),
                        wait_until_settled=True,
                        timeout=self._motion_timeout_s,
                    )
                except BaseException:
                    if reference_scope is not None:
                        self._control_references.forget_positions(*reference_scope, target.joint_ids)
                    raise
                if not result.ok:
                    if reference_scope is not None and getattr(result.raw.terminal, "applied_frames", None) != 0:
                        self._control_references.forget_positions(*reference_scope, target.joint_ids)
                    message = (
                        f"Mission Lula Motion {motion.name!r} capture/control remained stale: {result.message}"
                        if result.status is PluginControlStatus.CAPTURE_STALE
                        else f"Mission Lula Motion {motion.name!r} public control failed with "
                        f"{result.status}: {result.message}"
                    )
                    failure = _CapturedControlError.from_result(result, message)
                    if failure.code in {"CONTROL_SETTLEMENT_UNKNOWN", "GENERATION_CHANGED"}:
                        raise failure
                    if result.status is PluginControlStatus.CAPTURE_STALE:
                        if attempt < _CAPTURE_STALE_RETRY_LIMIT:
                            continue
                        raise failure
                    if not self._accepts_controller_settle_timeout(result.raw.terminal):
                        raise failure
                try:
                    terminal = result.raw.terminal
                    control_observation = self._require_controller_convergence(terminal, motion_name=motion.name)
                    if self._session is not reference_session:
                        raise PluginContractError("Lula drive reference lost its owned session")
                    if reference_scope is not None and (terminal is None
                            or any(isinstance(value, bool) or not isinstance(value, int)
                                   for value in (getattr(terminal, "planned_frames", None),
                                                 getattr(terminal, "applied_frames", None)))
                            or terminal.planned_frames != len(trajectory.position)
                            or terminal.applied_frames != terminal.planned_frames
                            or control_observation.run_id != planning.run_id
                            or control_observation.generation != planning.generation):
                        raise PluginContractError("Lula drive reference requires complete owned frame application")
                    if reference_scope is not None:
                        self._control_references.record_completed_positions(
                            *reference_scope, dict(zip(target.joint_ids, trajectory.position[-1], strict=True)),
                        )
                except BaseException:
                    if reference_scope is not None:
                        self._control_references.forget_positions(*reference_scope, target.joint_ids)
                    raise
                self._world_capture_evidence.append(evidence)
                self._publish_lula_capture_completed(
                    evidence,
                    target=target,
                    solver_profile=profile,
                    ordinal=ordinal,
                    trajectory=trajectory,
                    generator=expected_generator,
                )
                return _CapturedMotionOutcome(
                    trajectory.position[-1],
                    control_observation,
                    postprocess_payload=common_postprocess,
                    selected_pose_candidate=selected_pose_candidate,
                )
            finally:
                if not source.closed:
                    await source.close()
        raise AssertionError("bounded Mission Lula capture-stale retry loop did not return")

    @staticmethod
    def _resample_lula_trajectory(
        trajectory: JointTrajectory,
        *,
        max_command_rate_hz: float,
    ) -> JointTrajectory:
        """Resample a Lula path onto the target's exact control cadence."""

        if trajectory.dt is None:
            raise PluginContractError("Mission Lula trajectory omitted dt")
        if (
            type(max_command_rate_hz) not in (int, float)
            or not math.isfinite(float(max_command_rate_hz))
            or float(max_command_rate_hz) <= 0.0
        ):
            raise PluginContractError("Mission Lula target has an invalid maximum command rate")
        source_dt = Fraction(str(trajectory.dt))
        cadence = Fraction(str(float(max_command_rate_hz)))
        destination_dt = 1 / cadence
        source_duration = source_dt * (len(trajectory.position) - 1)
        destination_interval_count = max(1, (source_duration * cadence).__ceil__())
        positions: list[tuple[float, ...]] = []
        for index in range(destination_interval_count + 1):
            sample_time = min(index * destination_dt, source_duration)
            if sample_time >= source_duration:
                positions.append(trajectory.position[-1])
                continue
            source_index, remainder = divmod(sample_time, source_dt)
            alpha = float(remainder / source_dt)
            start = trajectory.position[source_index]
            end = trajectory.position[source_index + 1]
            positions.append(
                tuple(
                    start_value + alpha * (end_value - start_value)
                    for start_value, end_value in zip(start, end, strict=True)
                )
            )
        return JointTrajectory(
            frame_id=trajectory.frame_id,
            joint_names=trajectory.joint_names,
            position=tuple(positions),
            dt=float(destination_dt),
        )

    @staticmethod
    def _aligned_lula_robot_root(
        session: UniSolverSession,
        profile: str,
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        start: JointState,
        reference_link: str,
    ) -> RobotRootState:
        reference = MissionPlugin._captured_lula_robot_root(
            planning,
            target,
            start.frame_id,
            robot_root_frame=reference_link,
        )
        result = session.solve_fk(
            profile,
            FkRequest(
                start,
                (reference_link,),
                RobotRootState.identity(start.robot_id, start.frame_id, revision=start.revision),
            ),
        )
        if isinstance(result, SolverErr):
            raise PluginContractError(f"Lula reference-link FK failed: {result.error.message}")
        local = result.value.link_poses.get(reference_link)
        if local is None or local.frame_id != start.frame_id:
            raise PluginContractError(f"Lula FK omitted a valid reference link {reference_link!r}")
        return replace(reference, pose=reference.pose.compose(local.transform.inverse()))

    @staticmethod
    def _captured_lula_robot_root(
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        frame_id: FrameId,
        *,
        robot_root_frame: str | None,
    ) -> RobotRootState:
        if robot_root_frame is None:
            entity_states = tuple(
                item for item in planning.scene_state.entity_states if item.entity_id == target.entity_id
            )
            if len(entity_states) != 1:
                raise PluginContractError("public planning capture omitted the Lula robot root pose")
            pose = entity_states[0].pose
        else:
            links = tuple(
                item
                for item in planning.scene_catalog.links
                if item.entity_id == target.entity_id and item.authored_name == robot_root_frame
            )
            if len(links) != 1:
                raise PluginContractError(f"public planning capture omitted unique Lula root link {robot_root_frame!r}")
            link_states = tuple(item for item in planning.scene_state.link_states if item.link_id == links[0].link_id)
            if len(link_states) != 1:
                raise PluginContractError(f"public planning capture omitted live Lula root link {robot_root_frame!r}")
            pose = link_states[0].pose
        if pose.frame_id != MissionPlugin._captured_lula_world_frame(planning, target):
            raise PluginContractError("public planning Lula root pose differs from the robot world frame")
        x, y, z, w = pose.quat_xyzw
        return RobotRootState(
            target.entity_id,
            SolverPose(frame_id, pose.xyz_m, (w, x, y, z)),
            revision=planning.scene_state.sequence,
        )

    def _captured_world_pose_goals(
        self,
        planning: PlanningCaptureView,
        world_T_ee: Transform | None,
        target: _MissionTargetState,
        motion: PoseMotion,
        candidates: tuple[PoseEntry, ...],
        frame_id: FrameId,
        robot_root: RobotRootState,
    ) -> tuple[EndEffectorGoal, ...]:
        pose = motion.target.pose
        frame = pose.frame
        base = Transform()
        expected_world_frame = self._captured_lula_world_frame(planning, target)
        if frame is PoseFrame.ROBOT:
            base = robot_root.pose.transform
        elif frame in {PoseFrame.OBJECT, PoseFrame.OBJECT_LINK}:
            object_alias = pose.object
            assert object_alias is not None
            entity_id = self._pose_entity_ids.get(object_alias)
            if entity_id is None:
                raise PluginContractError(
                    f"Mission pose object {object_alias!r} has no frozen Scenario entity identity"
                )
            if frame is PoseFrame.OBJECT:
                object_states = tuple(
                    item for item in planning.scene_state.entity_states if item.entity_id == entity_id
                )
                if len(object_states) != 1:
                    raise PluginContractError(
                        f"public planning capture omitted unique pose state for object {object_alias!r}"
                    )
                base = self._fastsim_pose_transform(
                    object_states[0].pose,
                    expected_world_frame,
                )
            else:
                assert pose.link is not None
                links = tuple(
                    item
                    for item in planning.scene_catalog.links
                    if item.entity_id == entity_id and item.authored_name == pose.link
                )
                if len(links) != 1:
                    raise PluginContractError(
                        f"public planning capture omitted unique link {pose.link!r} for object {object_alias!r}"
                    )
                link_states = tuple(
                    item for item in planning.scene_state.link_states if item.link_id == links[0].link_id
                )
                if len(link_states) != 1:
                    raise PluginContractError(
                        f"public planning capture omitted live link pose {pose.link!r} for object {object_alias!r}"
                    )
                base = self._fastsim_pose_transform(
                    link_states[0].pose,
                    expected_world_frame,
                )
        elif frame is PoseFrame.EE:
            if world_T_ee is None:
                raise PluginContractError(
                    f"public planning capture omitted the live EE transform for arm {motion.ee!r}"
                )
            base = world_T_ee
        elif frame is not PoseFrame.WORLD:
            raise PluginContractError(f"Mission PoseMotion uses unsupported frame {frame.value!r}")

        goals = tuple(base.compose(Transform(candidate.position, candidate.quaternion)) for candidate in candidates)
        goals = self._apply_pose_target_trans(planning, target, motion, goals)
        return tuple(
            EndEffectorGoal({motion.ee: SolverPose(frame_id, goal.position, goal.quaternion)}) for goal in goals
        )

    @staticmethod
    def _captured_lula_world_frame(
        planning: PlanningCaptureView,
        target: _MissionTargetState,
    ) -> str:
        states = tuple(item for item in planning.scene_state.entity_states if item.entity_id == target.entity_id)
        if len(states) != 1:
            raise PluginContractError("public planning capture omitted the Lula robot root pose")
        return states[0].pose.frame_id

    @staticmethod
    def _fastsim_pose_transform(pose: Pose, expected_world_frame: str) -> Transform:
        if pose.frame_id != expected_world_frame:
            raise PluginContractError("public planning pose differs from its declared target frame")
        x, y, z, w = pose.quat_xyzw
        return Transform(pose.xyz_m, (w, x, y, z))

    def _apply_pose_target_trans(
        self,
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        motion: PoseMotion | PoseTarget,
        roots: tuple[Transform, ...],
    ) -> tuple[Transform, ...]:
        """Evaluate the solver-independent named target transform chain."""

        def relations_for(item: PoseTrans) -> tuple[Transform, ...]:
            if item.quaternion is not None:
                assert item.position is not None and item.quaternion is not None
                return (Transform(item.position, item.quaternion),)
            if item.rotation_axis is not None:
                assert item.position is not None and item.samples is not None
                return tuple(
                    Transform(
                        item.position,
                        (
                            math.cos(math.pi * index / item.samples),
                            0.0,
                            0.0,
                            math.sin(math.pi * index / item.samples),
                        ),
                    )
                    for index in range(item.samples)
                )
            assert item.from_object is not None and item.to_link is not None
            child_entity_id = self._pose_entity_ids.get(item.from_object)
            if child_entity_id is None:
                raise PluginContractError(
                    f"Mission target trans object {item.from_object!r} has no frozen Scenario entity identity"
                )
            link_id = self._captured_target_link_id(
                planning,
                target,
                item.to_link,
            )
            attachments = tuple(
                attachment
                for attachment in planning.scene_state.attachments
                if attachment.parent_entity_id == target.entity_id
                and attachment.child_entity_id == child_entity_id
                and attachment.parent_link_id == link_id
            )
            if len(attachments) != 1:
                if not attachments and not any(
                    item.child_entity_id == child_entity_id
                    for item in planning.scene_state.attachments
                ):
                    bindings = tuple(
                        binding for binding in self._logical_payload_bindings(planning, target)
                        if binding.selection.object_entity_id == child_entity_id
                    )
                    if bindings:
                        if {binding.owner_link_id for binding in bindings} != {link_id}:
                            raise PluginContractError(
                                f"Mission target trans {item.name!r} differs from its logical payload anchor"
                            )
                        return (self._captured_object_to_target_link(
                            planning, target, child_entity_id, item.to_link, link_id,
                        ),)
                raise PluginContractError(
                    f"Mission target trans {item.name!r} requires exactly one captured relation; "
                    f"found {len(attachments)}"
                )
            attachment = attachments[0]
            return (
                self._fastsim_pose_transform(
                    attachment.parent_T_child,
                    attachment.parent_frame_id,
                )
                .inverse()
                .compose(self._captured_target_link_offset(planning, target, item.to_link, link_id)),
            )

        pose_target = motion.target if isinstance(motion, PoseMotion) else motion
        return evaluate_target_chain(
            pose_target, roots, relations_for,
            world_offset_transform=lambda position: Transform(position),
        )

    def _logical_payload_bindings(
        self, planning: PlanningCaptureView, target: _MissionTargetState,
        *, selections: Mapping[str, CuroboAttachmentSelection] | None = None,
    ) -> tuple[_LogicalPayloadBinding, ...]:
        """Resolve Task-owned selections without inventing physical attachments."""
        bindings = []
        selected = self._curobo_attachment_selections if selections is None else selections
        for key, selection in sorted(selected.items()):
            profile = _payload_profile(key)
            bound = self._curobo_profile_targets.get((profile, target.actor))
            if bound is None:
                declaration = next(
                    (item for item in self._solver_configuration.solvers if item.key == profile), None,
                )
                if declaration is None or declaration.robot_model is None:
                    raise PluginContractError("logical payload has no prepared solver robot")
                if declaration.robot_model.alias != target.actor:
                    continue
                raise PluginContractError("logical payload has no prepared target for its robot")
            if bound.entity_id != target.entity_id or bound.actor != target.actor:
                raise PluginContractError("logical payload robot identity differs from its prepared target")
            if selection.object_entity_id == target.entity_id:
                raise PluginContractError("a robot cannot be its own logical payload")
            anchor = selection.robot_link or self._arm_alignment_source(profile).attachment_link
            if anchor is None:
                raise PluginContractError("logical payload solver omitted its attachment anchor")
            owner = self._captured_target_link_id(planning, target, anchor)
            bindings.append(_LogicalPayloadBinding(profile, selection, anchor, owner))
        owners: dict[str, str] = {}
        for binding in bindings:
            object_id = binding.selection.object_entity_id
            if owners.setdefault(object_id, binding.owner_link_id) != binding.owner_link_id:
                raise PluginContractError("logical payload has incompatible robot attachment anchors")
        return tuple(bindings)

    def _retain_logical_payload_fence(self, target: _MissionTargetState) -> None:
        key = (target.actor, target.entity_id)
        if key in self._logical_payload_transitions:
            raise PluginContractError("planning conflicts with an unsettled Task logical payload transition")
        self._logical_payload_fences[key] += 1

    def _release_logical_payload_fence(self, target: _MissionTargetState) -> None:
        key = (target.actor, target.entity_id)
        if self._logical_payload_fences[key] <= 0:
            raise PluginContractError("Task logical payload planning fence is unbalanced")
        self._logical_payload_fences[key] -= 1
        if not self._logical_payload_fences[key]:
            del self._logical_payload_fences[key]

    @classmethod
    def _captured_object_to_target_link(
        cls, planning: PlanningCaptureView, target: _MissionTargetState,
        object_entity_id: str, selector: str, owner_link_id: str,
    ) -> Transform:
        objects = tuple(
            item.pose for item in planning.scene_state.entity_states
            if item.entity_id == object_entity_id
        )
        owners = tuple(
            item.pose for item in planning.scene_state.link_states if item.link_id == owner_link_id
        )
        if len(objects) != 1 or len(owners) != 1:
            raise PluginContractError("logical payload requires unique captured object and anchor poses")
        named_links = tuple(
            item for item in planning.scene_catalog.links
            if item.entity_id == target.entity_id and item.authored_name == selector
        )
        named_frames = tuple(
            item for item in planning.frame_catalog.frames
            if item.owner_entity_id == target.entity_id and item.name == selector
        )
        if (len(named_links) > 1 or len(named_frames) > 1
                or cls._captured_target_link_id(planning, target, selector) != owner_link_id):
            raise PluginContractError("logical payload anchor selector is missing or ambiguous")
        world = owners[0].frame_id
        if named_links and named_frames:
            # A component may expose the physical link again as a semantic frame.
            # Accept that alias only when its captured pose proves identity.
            poses = tuple(
                item.target_T_source for item in planning.frame_transforms
                if item.source_frame == named_frames[0].frame_id and item.target_frame == world
            )
            if len(poses) != 1:
                raise PluginContractError("logical payload link alias lacks a unique captured transform")
            delta = cls._fastsim_pose_transform(owners[0], world).inverse().compose(
                cls._fastsim_pose_transform(poses[0], world),
            )
            if (any(abs(value) > 1e-9 for value in delta.position)
                    or any(abs(value) > 1e-9 for value in delta.quaternion[1:])):
                raise PluginContractError("logical payload link alias has a conflicting captured pose")
        world_T_anchor = cls._fastsim_pose_transform(owners[0], world).compose(
            cls._captured_target_link_offset(planning, target, selector, owner_link_id),
        )
        return cls._fastsim_pose_transform(objects[0], world).inverse().compose(world_T_anchor)

    def _captured_logical_payload_witnesses(
        self, planning: PlanningCaptureView, target: _MissionTargetState,
        bindings: tuple[_LogicalPayloadBinding, ...],
    ) -> tuple[_LogicalPayloadWitness, ...]:
        witnesses = []
        for binding in bindings:
            records = tuple(
                item for item in planning.scene_state.attachments
                if item.child_entity_id == binding.selection.object_entity_id
            )
            if records:
                if any(item.parent_entity_id != target.entity_id
                       or item.parent_link_id != binding.owner_link_id for item in records):
                    raise PluginContractError("logical payload conflicts with captured physical ownership")
                continue
            relation = self._captured_object_to_target_link(
                planning, target, binding.selection.object_entity_id,
                binding.anchor, binding.owner_link_id,
            )
            witnesses.append(_LogicalPayloadWitness(binding, relation.inverse()))
        return tuple(witnesses)

    def _validate_logical_payload_witnesses(
        self, planned: PlanningCaptureView, validated: PlanningCaptureView,
        target: _MissionTargetState, bindings: tuple[_LogicalPayloadBinding, ...],
        witnesses: tuple[_LogicalPayloadWitness, ...],
    ) -> None:
        if not bindings:
            if self._logical_payload_bindings(validated, target):
                raise PluginContractError("Task logical payload selection changed during planning")
            return
        if any(not hasattr(view, "object_angular_tolerances") for view in (planned, validated)):
            raise PluginContractError("logical payload handoff requires FastSim capture object angular policies")
        identity_fields = (
            "run_id", "plan_digest", "generation", "session_id", "plugin_instance_id",
            "authorization_digest", "profile",
            "object_angular_tolerances",
        )
        if any(getattr(planned, name) != getattr(validated, name) for name in identity_fields):
            raise PluginContractError("logical payload handoff crossed its capture authority or epoch")
        if validated.publication.sim_tick < planned.publication.sim_tick:
            raise PluginContractError("logical payload handoff observed backwards simulation time")
        current = self._logical_payload_bindings(validated, target)
        if len(current) != len(bindings) or any(
            new.solver_profile != old.solver_profile or new.selection is not old.selection
            or new.anchor != old.anchor or new.owner_link_id != old.owner_link_id
            for old, new in zip(bindings, current, strict=True)
        ):
            raise PluginContractError("Task logical payload selection changed during planning")
        fresh = self._captured_logical_payload_witnesses(validated, target, current)
        if tuple(item.binding.solver_profile for item in fresh) != tuple(
            item.binding.solver_profile for item in witnesses
        ):
            raise PluginContractError("logical payload physical attachment authority changed during planning")
        for old, new in zip(witnesses, fresh, strict=True):
            delta = old.anchor_T_object.inverse().compose(new.anchor_T_object)
            angular = 2.0 * math.atan2(
                math.sqrt(sum(value * value for value in delta.quaternion[1:])),
                abs(delta.quaternion[0]),
            )
            angular_limit = dict(planned.object_angular_tolerances).get(
                old.binding.selection.object_entity_id, _LOGICAL_PAYLOAD_ANGULAR_ABS_TOL_RAD,
            )
            if angular_limit == 0.0:
                angular_changed = old.anchor_T_object.quaternion != new.anchor_T_object.quaternion and (
                    old.anchor_T_object.quaternion != tuple(-value for value in new.anchor_T_object.quaternion)
                )
            else:
                angular_changed = angular > angular_limit
            if (math.dist(old.anchor_T_object.position, new.anchor_T_object.position)
                    > _LOGICAL_PAYLOAD_POSITION_ABS_TOL_M
                    or angular_changed):
                raise PlanningCaptureError(
                    "CAPTURE_STALE", "logical payload slipped relative to its captured robot anchor",
                )

    @staticmethod
    def _navigation_logical_payloads(
        target: _MissionTargetState, witnesses: tuple[_LogicalPayloadWitness, ...],
    ) -> tuple[NavigationLogicalPayload, ...]:
        return tuple(NavigationLogicalPayload(
            target.entity_id, item.binding.selection.object_entity_id,
            item.binding.owner_link_id, item.binding.solver_profile, item.binding.selection,
        ) for item in witnesses)

    @classmethod
    def _captured_target_link_offset(
        cls,
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        selector: str,
        owner_link_id: str,
    ) -> Transform:
        """Keep a named TCP's offset from the physical attachment parent."""
        if any(
            item.entity_id == target.entity_id and item.link_id == owner_link_id and item.authored_name == selector
            for item in planning.scene_catalog.links
        ):
            return Transform()
        frames = tuple(
            item
            for item in planning.frame_catalog.frames
            if item.owner_entity_id == target.entity_id
            and item.owner_link_id == owner_link_id
            and item.name == selector
        )
        owners = tuple(item.pose for item in planning.scene_state.link_states if item.link_id == owner_link_id)
        if len(frames) != 1 or len(owners) != 1:
            raise PluginContractError(f"target link {selector!r} lacks a unique captured frame or owner pose")
        world = owners[0].frame_id
        poses = tuple(
            item.target_T_source
            for item in planning.frame_transforms
            if item.source_frame == frames[0].frame_id and item.target_frame == world
        )
        if len(poses) != 1:
            raise PluginContractError(f"target link {selector!r} lacks a unique captured world transform")
        return (
            cls._fastsim_pose_transform(owners[0], world)
            .inverse()
            .compose(cls._fastsim_pose_transform(poses[0], world))
        )

    @staticmethod
    def _captured_target_link_id(
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        selector: str,
    ) -> str:
        robot_links = tuple(item for item in planning.scene_catalog.links if item.entity_id == target.entity_id)
        links_by_id = {item.link_id: item for item in robot_links}
        candidate_ids = {item.link_id for item in robot_links if item.authored_name == selector}
        candidate_ids.update(
            item.owner_link_id
            for item in planning.frame_catalog.frames
            if item.owner_entity_id == target.entity_id and item.name == selector and item.owner_link_id in links_by_id
        )
        if len(candidate_ids) != 1:
            raise PluginContractError(
                f"Mission target link {selector!r} does not resolve uniquely as a robot semantic frame or authored link"
            )
        return next(iter(candidate_ids))

    def _publish_lula_capture_completed(
        self,
        evidence: MissionWorldCaptureEvidence,
        *,
        target: _MissionTargetState,
        solver_profile: str,
        ordinal: int,
        trajectory: JointTrajectory,
        generator: str = "LulaTaskSpaceTrajectoryGenerator",
    ) -> None:
        self._publish(
            "mission.lula.capture.completed",
            {
                "schema_version": "fastsim-mission-lula-capture/1",
                "ordinal": ordinal,
                "solver_profile": solver_profile,
                "generator": generator,
                "collision_checked": False,
                "capture_id": evidence.capture_id,
                "generation": evidence.generation,
                "sim_tick": evidence.sim_tick,
                "actor": target.actor,
                "entity_id": target.entity_id,
                "group": target.group,
                "joint_ids": trajectory.joint_names,
                "trajectory_waypoint_count": len(trajectory.position),
                "trajectory_dt_s": trajectory.dt,
                "trajectory_sha256": _sha256_json(trajectory.position),
                "scene_state_sha256": evidence.scene_state_sha256,
                "frame_transforms_sha256": evidence.frame_transforms_sha256,
            },
        )

    def _captured_door_secondary_goals(
        self,
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        pose_target: PoseTarget,
        candidates: tuple[PoseEntry, ...],
        state: WholeBodyState,
    ) -> tuple[Transform, ...]:
        """Resolve the shared PoseTarget once, from the first revalidated capture."""
        pose = pose_target.pose
        base = Transform()
        if pose.frame is PoseFrame.ROBOT:
            base = model_transform(state.world_from_model)
        elif pose.frame is PoseFrame.EE:
            if state.secondary_pose is None:
                raise PluginContractError("wholebody capture omitted the secondary EE pose")
            base = model_transform(state.secondary_pose)
        elif pose.frame in {PoseFrame.OBJECT, PoseFrame.OBJECT_LINK}:
            assert pose.object is not None
            entity_id = self._pose_entity_ids.get(pose.object)
            if entity_id is None:
                raise PluginContractError(f"secondary pose object {pose.object!r} has no frozen entity identity")
            world_frames = tuple(
                item.frame_id for item in planning.frame_catalog.frames if item.kind is FrameKind.WORLD
            )
            if len(world_frames) != 1:
                raise PluginContractError("secondary pose requires exactly one captured world frame")
            if pose.frame is PoseFrame.OBJECT:
                poses = tuple(item.pose for item in planning.scene_state.entity_states if item.entity_id == entity_id)
            else:
                links = tuple(
                    item
                    for item in planning.scene_catalog.links
                    if item.entity_id == entity_id and item.authored_name == pose.link
                )
                if len(links) != 1:
                    raise PluginContractError("secondary pose requires a unique captured object link")
                poses = tuple(
                    item.pose for item in planning.scene_state.link_states if item.link_id == links[0].link_id
                )
            if len(poses) != 1:
                raise PluginContractError("secondary pose requires a unique captured object or link pose")
            base = self._fastsim_pose_transform(poses[0], world_frames[0])
        elif pose.frame is not PoseFrame.WORLD:
            raise PluginContractError(f"secondary pose has unsupported frame {pose.frame.value!r}")
        roots = tuple(base.compose(Transform(item.position, item.quaternion)) for item in candidates)
        return self._apply_pose_target_trans(planning, target, pose_target, roots)

    def _captured_door_secondary_anchor(
        self,
        planning: PlanningCaptureView,
        pose_target: PoseTarget,
    ) -> tuple[str, Transform]:
        pose = pose_target.pose
        assert pose.object is not None
        entity = self._pose_entity_ids.get(pose.object)
        links = tuple(
            link
            for link in planning.scene_catalog.links
            if link.entity_id == entity and link.authored_name == pose.link
        )
        if len(links) != 1:
            raise PluginContractError("attached target requires one admitted anchor link")
        poses = tuple(item.pose for item in planning.scene_state.link_states if item.link_id == links[0].link_id)
        worlds = tuple(item.frame_id for item in planning.frame_catalog.frames if item.kind is FrameKind.WORLD)
        if len(poses) != 1 or len(worlds) != 1:
            raise PluginContractError("attached target requires a coherent world link pose")
        return links[0].link_id, self._fastsim_pose_transform(poses[0], worlds[0])

    async def _capture_robot_world_step(
        self,
        *,
        capture: _PreparedGeometryCapture,
        target_entity_id: str,
        scene_entity_id: str,
        resources: AsyncExitStack,
        robot_collision_exempt_entities: tuple[str, ...] = (),
    ) -> PlanningRevalidationLease:
        """Acquire a fresh QP observation before advancing numerical execution."""
        planning, session = self._planning, self._session
        if planning is None or session is None:
            raise PluginContractError("wholebody capture requires planning and control services")
        for attempt in range(_CAPTURE_STALE_RETRY_LIMIT + 1):
            async with AsyncExitStack() as pending:
                lease = await planning.capture(
                    session_id=session.session_id,
                    geometry=True,
                    timeout=self._motion_timeout_s,
                )
                heartbeat = asyncio.create_task(self._heartbeat_planning_lease(lease))
                pending.push_async_callback(self._close_planning_lease, heartbeat, lease)
                try:
                    await capture.prepare(lease)
                    revalidation = await lease.revalidate(
                        expected_motion_entities=tuple(sorted(
                            {target_entity_id, scene_entity_id, *robot_collision_exempt_entities}, key=str.encode,
                        )),
                        timeout=self._motion_timeout_s,
                    )
                except PlanningCaptureError as error:
                    if error.code != "CAPTURE_STALE" or attempt == _CAPTURE_STALE_RETRY_LIMIT:
                        raise
                    continue
                heartbeat = asyncio.create_task(self._heartbeat_planning_lease(revalidation))
                pending.push_async_callback(self._close_planning_lease, heartbeat, revalidation)
                resources.push_async_callback(pending.pop_all().aclose)
                return revalidation
        raise AssertionError("wholebody capture retry budget exhausted without an outcome")

    async def _capture_wholebody_step(
        self, *, capture: WholeBodyCapture, target_entity_id: str, door_entity_id: str,
        resources: AsyncExitStack, robot_collision_exempt_entities: tuple[str, ...] = (),
    ) -> PlanningRevalidationLease:
        return await self._capture_robot_world_step(
            capture=capture, target_entity_id=target_entity_id, scene_entity_id=door_entity_id,
            resources=resources, robot_collision_exempt_entities=robot_collision_exempt_entities,
        )

    async def _submit_revolute_door_bounded(
        self,
        *,
        target: _MissionTargetState,
        motion: RevoluteDoorMotion,
        ordinal: int,
        pose_candidates: tuple[PoseEntry, ...] | None = None,
    ) -> _CapturedMotionOutcome:
        for attempt in range(_CAPTURE_STALE_RETRY_LIMIT + 1):
            try:
                return await self._submit_revolute_door_attempt(
                    target=target,
                    motion=motion,
                    ordinal=ordinal,
                    pose_candidates=pose_candidates,
                    attempt=attempt,
                )
            except _WholeBodyStartStale as error:
                if attempt == _CAPTURE_STALE_RETRY_LIMIT:
                    raise error.original from error
        raise AssertionError("wholebody start retry budget exhausted without an outcome")

    async def _submit_revolute_door_attempt(
        self,
        *,
        target: _MissionTargetState,
        motion: RevoluteDoorMotion,
        ordinal: int,
        pose_candidates: tuple[PoseEntry, ...] | None,
        attempt: int,
    ) -> _CapturedMotionOutcome:
        planning, session, solvers = self._planning, self._session, self._solver_session
        if planning is None or session is None or solvers is None:
            raise PluginContractError("revolute_door requires owned planning, control and wholebody services")
        if motion.secondary_ee is not None and not pose_candidates:
            raise PluginContractError("revolute_door secondary EE has no frozen admitted pose candidates")
        backend = solvers.wholebody_backend(motion.solver_profile)
        if isinstance(backend, SolverErr):
            raise PluginContractError(backend.error.message)
        declaration = self._motion_solver(motion)
        config = declaration.config
        if not isinstance(config, WholeBodyQPConfig) or declaration.motion is None:
            raise PluginContractError("revolute_door requires a numeric WholeBodyQP profile")
        from .task.motions.door_execution_mode import door_execution_config

        config = door_execution_config(
            config, motion, external_release=self._external_door_release(motion) is not None,
        )
        config = replace(
            config,
            held_joints=declaration.motion.lock_joints,
            joint_motion={
                name: {**dict(config.joint_motion.get(name, {})), "speed_limit": speed}
                for name, speed in declaration.motion.limits["velocity"].items()
            },
        )
        if declaration.robot_reference_link is None:
            raise PluginContractError("revolute_door requires robot.reference_link from Mission robot assets")
        door_entity = self._pose_entity_ids[motion.door.object]
        capture_key = (motion.solver_profile, target.entity_id, door_entity)
        capture = self._wholebody_captures.get(capture_key)
        if capture is None:
            capture = await self._run_retained_thread(
                f"wholebody-capture-model:{ordinal}",
                WholeBodyCapture,
                config,
                motion,
                target.entity_id,
                door_entity,
                declaration.robot_reference_link,
            )
            self._wholebody_captures[capture_key] = capture
        capture.config = config
        collision_exempt_entities = tuple(
            self._pose_entity_ids[alias] for alias in motion.robot_collision_exempt_objects
        )
        capture.begin_motion(
            motion, self._solver_carrier_for(motion.solver_profile, target),
            **({"robot_collision_exempt_entities": collision_exempt_entities} if collision_exempt_entities else {}),
        )
        from fastsim_wholebody_qp import JointMotion, SolverConfig

        from .task.motions.door_execution import (
            DoorRevalidationRequired,
            RevoluteDoorExecution,
            _DeferredDoorEntryCommand,
            _DeferredDoorQuietCommand,
            _FreshReleaseReferenceStopTargets,
            _UnsubmittedDoorEntryCommand,
        )
        from .task.motions.serial_handoff import _SerialDoorQuietPause

        execution: RevoluteDoorExecution | None = None
        window_frame_period_s: float | None = None
        max_window_s: float | None = None
        release_motion = self._external_door_release(motion)
        if motion.handoff is not None and motion.handoff.order == "release_then_enter":
            from .task.unisolver.solver_versions import require_solver_version

            require_solver_version("fastsim-kinematics")
        release_aperture_held = False
        release_pause_held = False
        release_pause_reference: dict[str, float] | None = None
        release_pause_identity: tuple[str, int, str, str] | None = None
        carrier_drive_scope: _CarrierDriveScope | None = None
        release_drive_scope: _ReleaseReferenceScope | None = None
        release_drive_targets: dict[str, float] | None = None
        release_reference_owner = object()
        secondary_binding = None
        step_budget = max(1, math.ceil(self._motion_timeout_s / config.dt))
        single_stale_retries = 0
        try:
            for step in range(step_budget + 1):
                async with AsyncExitStack() as resources:
                    revalidation = await self._capture_wholebody_step(
                        capture=capture,
                        target_entity_id=target.entity_id,
                        door_entity_id=door_entity,
                        resources=resources,
                        **({"robot_collision_exempt_entities": collision_exempt_entities}
                           if collision_exempt_entities else {}),
                    )
                    revalidated_at = time.perf_counter()
                    view = revalidation.validated_at
                    if target.descriptor not in view.targets or revalidation.submission is None:
                        raise PluginContractError("wholebody capture lost its exact grant or sealed submission handle")
                    # The QP consumes the revalidated observation itself. It does
                    # not plan from C0 and assume a passively moving door stayed still.
                    self._validate_tree_holds(view, target.entity_id, declaration.motion.lock_joints)
                    state_started_at = time.perf_counter()
                    state = await self._run_retained_thread(f"wholebody-state:{ordinal}:{step}", capture.state, view)
                    state_wall_s = time.perf_counter()-state_started_at
                    if step == 0:
                        references = self._control_references.positions(
                            view.run_id,
                            view.generation,
                            session.session_id,
                            target.entity_id,
                        )
                        initial_command = (
                            capture.solver_positions(capture.physical_positions(state.positions) | references)
                            if references
                            else None
                        )
                        motion_configuration = declaration.motion.capture(state.positions)
                        applied = solvers.configure_motion(motion.solver_profile, motion_configuration)
                        if isinstance(applied, SolverErr):
                            raise PluginContractError(f"QP motion configuration failed: {applied.error.message}")
                        numerical = await self._run_retained_thread(f"wholebody-start:{ordinal}", backend.value.start)
                        try:
                            transfer_limits = None
                            if motion.handoff is not None and motion.handoff.order == "release_then_enter":
                                if declaration.robot_model is None:
                                    raise PluginContractError("serial door transfer requires robot construction limits")
                                transfer_limits = {
                                    **declaration.robot_model.limits,
                                    "velocity": motion_configuration.velocity_limits,
                                }
                            execution = RevoluteDoorExecution(
                                config,
                                motion,
                                capture.robot,
                                numerical,
                                SolverConfig(
                                    **({"velocity_smoothing_scale": config.velocity_smoothing_scale}
                                       if config.velocity_smoothing_scale != 1.0 else {}),
                                    joint_motion={
                                        key: JointMotion(**dict(value)) for key, value in config.joint_motion.items()
                                    }
                                ),
                                initial_command,
                                planning_velocity_limits=motion_configuration.velocity_limits,
                                revalidate_after_planning=True,
                                transfer_limits=transfer_limits,
                                transfer_duration_budget_s=self._motion_timeout_s,
                                **({"external_release": True} if release_motion is not None else {}),
                            )
                            if execution.serial_handoff:
                                execution._bind_owned_captured_holds(
                                    owned_joint_ids=tuple(target.joint_ids),
                                    captured_hold_positions=motion_configuration.held_positions,
                                    planar_joint_ids=self._solver_carrier_for(motion.solver_profile, target),
                                    to_physical=capture.physical_positions, to_model=capture.solver_positions,
                                )
                                execution._enable_entry_command_transactions()
                                clock = self._physical_joint_clock()
                                playback_period = self._select_continuous_entry_reference_period(
                                    config.dt, physics_hz=clock.physics_hz, rate_policy=clock.rate_policy,
                                    max_command_rate_hz=target.descriptor.max_command_rate_hz,
                                )
                                legacy_period = self._select_entry_reference_period(
                                    config.dt, physics_hz=clock.physics_hz, rate_policy=clock.rate_policy,
                                    max_command_rate_hz=target.descriptor.max_command_rate_hz,
                                )
                                execution._set_entry_reference_period(
                                    playback_period, legacy_reference_period_s=legacy_period,
                                )
                                max_window_s = None
                                window_frame_period_s = self._select_reference_window_frame_period(
                                    config.dt, physics_hz=clock.physics_hz, rate_policy=clock.rate_policy,
                                    max_command_rate_hz=target.descriptor.max_command_rate_hz,
                                    required=False, reference_period_s=playback_period,
                                )
                                if window_frame_period_s is not None:
                                    max_window_s = min(.1, config.dt, 15*window_frame_period_s)
                                    execution._enable_reference_windows(
                                        frame_period_s=window_frame_period_s, max_window_s=max_window_s,
                                    )
                                self._publish("mission.revolute_door.reference_window_selected", {
                                    "ordinal": ordinal, "motion": motion.name,
                                    "mode": "single_point" if window_frame_period_s is None else "window",
                                    "reason": ("no_legal_physical_interval" if window_frame_period_s is None
                                               else "physical_clock_and_rate_admitted"),
                                    "frame_period_s": window_frame_period_s,
                                    "max_window_s": max_window_s,
                                    "physics_hz": clock.physics_hz,
                                    "max_command_rate_hz": target.descriptor.max_command_rate_hz,
                                })
                        except BaseException:
                            numerical.close()
                            raise
                    if step == 0 and motion.secondary_ee is not None:
                        assert pose_candidates is not None
                        goals = await self._run_retained_thread(
                            f"wholebody-secondary:{ordinal}",
                            self._captured_door_secondary_goals,
                            view,
                            target,
                            motion.secondary_ee,
                            pose_candidates,
                            state,
                        )
                        state = replace(state, secondary_goals=goals)
                        if motion.handoff is not None:
                            anchor_id, anchor = self._captured_door_secondary_anchor(view, motion.secondary_ee)
                            secondary_binding = (anchor_id, tuple(anchor.inverse().compose(goal) for goal in goals))
                    elif motion.handoff is not None:
                        assert secondary_binding is not None and motion.secondary_ee is not None
                        anchor_id, anchor = self._captured_door_secondary_anchor(view, motion.secondary_ee)
                        if anchor_id != secondary_binding[0]:
                            raise PluginContractError("attached secondary target anchor identity changed")
                        state = replace(
                            state,
                            secondary_goals=tuple(anchor.compose(goal) for goal in secondary_binding[1]),
                        )
                    assert execution is not None
                    if config.full_trajectory_duration_s:
                        from ._single_door_full_trajectory import run_single_door_full_trajectory

                        return await run_single_door_full_trajectory(
                            self, execution=execution, capture=capture, target=target, motion=motion,
                            declaration=declaration, config=config, session=session, ordinal=ordinal,
                            attempt=attempt, initial_revalidation=revalidation, initial_state=state,
                            initial_resources=resources, step_budget=step_budget,
                            collision_exempt_entities=collision_exempt_entities,
                        )
                    if config.continuation_horizon_s:
                        from ._single_door_continuation import run_single_door_continuation

                        return await run_single_door_continuation(
                            self, execution=execution, capture=capture, target=target, motion=motion,
                            declaration=declaration, config=config, session=session, ordinal=ordinal,
                            attempt=attempt, initial_revalidation=revalidation, initial_state=state,
                            initial_resources=resources, step_budget=step_budget,
                            collision_exempt_entities=collision_exempt_entities,
                        )
                    if config.pipelined_execution:
                        from ._single_door_pipeline import run_single_door_pipeline

                        return await run_single_door_pipeline(
                            self, execution=execution, capture=capture, target=target, motion=motion,
                            declaration=declaration, config=config, session=session, ordinal=ordinal,
                            attempt=attempt, initial_revalidation=revalidation, initial_state=state,
                            initial_resources=resources, step_budget=step_budget,
                            collision_exempt_entities=collision_exempt_entities,
                        )
                    grasp_reference_captured = False
                    if execution.serial_handoff:
                        execution.handoff.swept_obstacle_names = capture.swept_obstacle_names
                        carrier_identity = (view.run_id, view.generation, session.session_id, target.entity_id,
                                            view.plan_digest, target.joint_ids)
                        if carrier_drive_scope is not None and carrier_drive_scope != carrier_identity:
                            raise PluginContractError("carrier reference lost its established control identity")
                        if release_drive_scope is not None:
                            scope = (view.run_id, view.generation, session.session_id, target.entity_id,
                                     view.plan_digest, release_drive_scope[-1])
                            applied_release = _release_reference_positions(
                                self._control_references.positions(*scope[:4]), scope, release_drive_scope,
                            )
                            if applied_release != release_drive_targets:
                                raise PluginContractError(
                                    "release reference changed outside its completed Motion command",
                                )
                        requires_grasp_reference = execution._requires_grasp_drive_reference()
                        accepts_pull_reference = (not requires_grasp_reference and execution.handoff.phase == "pull"
                                                  and execution.handoff._release_drive_preparation_enabled)
                        accepts_release_observation = (
                            not requires_grasp_reference and execution.handoff.phase == "release"
                            and execution.handoff._release_drive_preparation_enabled
                            and not execution.handoff.primary_cleared and not execution.handoff.release_unloading
                            and not execution.handoff._release_reserve_pending
                        )
                        if requires_grasp_reference or accepts_pull_reference or accepts_release_observation:
                            if (self._session is not session
                                    or (self._run_id, self._plan_digest) != (view.run_id, view.plan_digest)):
                                raise PluginContractError("grasp preparation lost its exact session, Run or plan")
                            references = self._control_references.positions(
                                view.run_id, view.generation, session.session_id, target.entity_id,
                            )
                            if accepts_release_observation:
                                _capture_grasp_drive_reference(
                                    execution, capture, state, references, target.joint_ids, _release_observation=True,
                                )
                            elif requires_grasp_reference:
                                _capture_grasp_drive_reference(execution, capture, state, references, target.joint_ids)
                                carrier_drive_scope = carrier_identity
                                grasp_reference_captured = True
                            else:
                                carrier_drive_scope = _capture_carrier_drive_reference(
                                    execution, capture, state, references, target.joint_ids,
                                    carrier_identity, carrier_drive_scope,
                                )
                                grasp_reference_captured = carrier_drive_scope is not None
                    def advance_door(
                        active_execution: RevoluteDoorExecution, captured_state: WholeBodyState,
                    ) -> (
                        WholeBodyCommand | _RejectedDoorPreflight | _PausedDoorControl
                        | _UnsubmittedDoorEntryCommand | None
                    ):
                        try:
                            return active_execution.step(captured_state)
                        except _SerialDoorQuietPause as pause:
                            return _PausedDoorControl(pause)
                        except DoorRevalidationRequired:
                            # This is a normal planning outcome. It must not
                            # escape the retained worker as a task failure.
                            return None
                        except RuntimeError as preflight_error:
                            diagnostics = active_execution._failed_preflight_diagnostics
                            if diagnostics is None:
                                raise
                            # A tracked worker failure revokes publication. Keep
                            # this fatal outcome as data until its evidence is sent.
                            return _RejectedDoorPreflight(preflight_error, diagnostics)

                    checkpoint_single = getattr(execution, "_checkpoint_single_command", None)
                    single_checkpoint = checkpoint_single() if checkpoint_single is not None else None
                    command_started_at = time.perf_counter()
                    command = await self._run_retained_thread(
                        f"wholebody-step:{ordinal}:{step}", advance_door, execution, state,
                    )
                    if grasp_reference_captured:
                        execution.diagnostics["grasp_drive_applied_axes"] = list(target.joint_ids)
                        if isinstance(command, _RejectedDoorPreflight):
                            command.diagnostics["grasp_drive_applied_axes"] = list(target.joint_ids)
                    if isinstance(command, WholeBodyCommand):
                        execution.diagnostics.update({
                            "c0_state_wall_s": state_wall_s,
                            "c0_command_wall_s": time.perf_counter()-command_started_at,
                        })
                    if isinstance(command, _UnsubmittedDoorEntryCommand):
                        # No submit helper has been called for this capture.
                        # Verify the real owned ACK before restoring only the
                        # unpublished numerical transaction, then wait a tick.
                        if (command.origin != "C0" or command.diagnostics.get("origin") != "C0"
                                or command.diagnostics.get("never_submitted") is not True
                                or command.phase != "enter" or command.timestamp != state.timestamp
                                or self._session is not session
                                or (self._run_id, self._plan_digest) != (view.run_id, view.plan_digest)
                                or target.descriptor not in view.targets):
                            raise PluginContractError("unsubmitted entry lost its exact session, Run, plan or grant")
                        references = self._control_references.positions(
                            view.run_id, view.generation, session.session_id, target.entity_id,
                        )
                        previous = execution._command_positions(command.transaction.previous_command_q, state)
                        physical_previous = capture.physical_positions(previous)
                        if any(name not in references or not math.isclose(
                            references[name], physical_previous[name], rel_tol=0., abs_tol=1e-12,
                        ) for name in target.joint_ids):
                            raise PluginContractError("unsubmitted entry lost its previously applied drive reference")
                        if command.reference_window is None:
                            await self._run_retained_thread(
                                f"wholebody-entry-restore-c0:{ordinal}:{step}",
                                execution._restore_deferred_entry_command, command, state, previous,
                            )
                        else:
                            await self._run_retained_thread(
                                f"wholebody-window-restore-c0:{ordinal}:{step}",
                                execution._restore_unapplied_reference_window, state, previous,
                            )
                        execution.diagnostics["capture_to_command_wall_s"] = time.perf_counter()-revalidated_at
                        await resources.aclose()
                        pause_payload, contexts = _door_failure_event_payloads({
                            "ordinal": ordinal, "motion": motion.name, "control_steps": step,
                            "next": "fresh_capture", "reason": "entry_steady_drive_reserve",
                            "origin": "C0", "never_submitted": True,
                            "capture_id": view.capture_id, "run_id": view.run_id,
                            "generation": view.generation, "plan_digest": view.plan_digest,
                            "sim_tick": view.publication.sim_tick, "diagnostics": execution.diagnostics,
                        })
                        self._publish("mission.revolute_door.preflight", pause_payload)
                        for context in contexts:
                            self._publish("mission.revolute_door.preflight.context", context)
                        await self._wait_for_door_quiet_tick(view, command, session_id=session.session_id)
                        continue
                    if isinstance(command, _PausedDoorControl):
                        if self._session is not session or target.descriptor not in view.targets:
                            raise PluginContractError("serial pause lost its exact session or grant")
                        references = self._control_references.positions(
                            view.run_id, view.generation, session.session_id, target.entity_id,
                        )
                        previous = capture.physical_positions(execution._command_positions(execution.command_q, state))
                        if any(name not in references or abs(references[name]-previous[name]) > 1e-12
                               for name in target.joint_ids):
                            raise PluginContractError("serial pause lost its acknowledged applied drive reference")
                        self._publish("mission.revolute_door.preflight", {
                            "ordinal": ordinal, "motion": motion.name, "control_steps": step,
                            "next": "state_pause", "capture_id": view.capture_id,
                            "run_id": view.run_id, "generation": view.generation,
                            "plan_digest": view.plan_digest, "sim_tick": view.publication.sim_tick,
                            "sim_time_s": command.pause.timestamp, "handoff_phase": command.pause.phase,
                            "diagnostics": execution.diagnostics,
                        })
                        # Close the unused submission before waiting; keep the
                        # already applied session references and jaw ACK intact.
                        await resources.aclose()
                        await self._wait_for_door_quiet_tick(view, command.pause, session_id=session.session_id)
                        continue
                    if isinstance(command, _RejectedDoorPreflight):
                        error = command.error
                        try:
                            diagnostics = deepcopy(command.diagnostics)
                            diagnostics["capture_to_command_wall_s"] = time.perf_counter()-revalidated_at
                            failure_payload, contexts = _door_failure_event_payloads({
                                "ordinal": ordinal, "motion": motion.name,
                                "control_steps": step, "next": "failed",
                                "capture_id": view.capture_id, "run_id": view.run_id,
                                "generation": view.generation, "plan_digest": view.plan_digest,
                                "sim_tick": view.publication.sim_tick,
                                "physical_positions": dict(capture.physical_positions(state.positions)),
                                "diagnostics": diagnostics,
                            })
                            self._publish("mission.revolute_door.preflight", failure_payload)
                            for context in contexts:
                                self._publish("mission.revolute_door.preflight.context", context)
                        except Exception as evidence_error:
                            error.add_note(
                                "additional Mission door preflight failure evidence error: "
                                f"{type(evidence_error).__name__}: {evidence_error}"
                            )
                        raise error
                    execution.diagnostics["capture_to_command_wall_s"] = time.perf_counter()-revalidated_at
                    if command is None:
                        # A bounded multi-step preflight may outlive this seal.
                        # Discard the unused submission, recapture, and compute
                        # the live command from that new observation. Numerical
                        # control history has not advanced and is not reset.
                        self._publish("mission.revolute_door.preflight", {
                            "ordinal": ordinal, "motion": motion.name,
                            "control_steps": step, "next": "fresh_capture",
                            "diagnostics": execution.diagnostics,
                        })
                        continue
                    physical_state = capture.physical_positions(state.positions)
                    physical_command = capture.physical_positions(command.positions)
                    if execution.serial_handoff:
                        physical_command = execution._canonicalize_owned_physical_holds(physical_command)
                    references = self._control_references.positions(
                        view.run_id,
                        view.generation,
                        session.session_id,
                        target.entity_id,
                    )
                    physical_window = self._physical_reference_window(
                        command, capture.physical_positions, basis_timestamp_s=state.timestamp,
                        frame_period_s=window_frame_period_s, max_window_s=max_window_s,
                        active_joint_ids=target.joint_ids,
                    )
                    if physical_window is not None:
                        if not execution.serial_handoff or command.phase not in {"withdraw", "enter"}:
                            raise PluginContractError("reference windows require physical serial body exit or entry")
                        physical_window = replace(physical_window, frames=(physical_window.frames[0], *(
                            replace(frame, positions=execution._canonicalize_owned_physical_holds(frame.positions))
                            for frame in physical_window.frames[1:]
                        )))
                        if any(name not in references or not math.isclose(
                            physical_window.frames[0].positions[name], references[name], rel_tol=0., abs_tol=1e-12,
                        ) for name in target.joint_ids):
                            raise PluginContractError("reference window must start at the acknowledged drive reference")
                        # Model/physical inversion may round a baseline by one
                        # ULP. Once its identity is proven above, retain the real
                        # applied physical literals as this window's authority.
                        first = physical_window.frames[0]
                        physical_window = replace(physical_window, frames=(
                            replace(first, positions={
                                **first.positions, **{name: references[name] for name in target.joint_ids},
                            }), *physical_window.frames[1:],
                        ))
                    self._publish(
                        "mission.revolute_door.progress",
                        {
                            "ordinal": ordinal,
                            "motion": motion.name,
                            "control_steps": step,
                            "measured_angle_rad": command.measured_angle,
                            "target_angle_rad": motion.door.target_angle_rad,
                            "angle_goal_reached": command.done,
                            "grasp_error_m": command.grasp_error_m,
                            "minimum_distance_m": (
                                command.minimum_distance if math.isfinite(command.minimum_distance) else None
                            ),
                            "maximum_joint_command_delta": max(
                                abs(physical_command[name] - physical_state[name]) for name in target.joint_ids
                            ),
                            "secondary_error_m": command.secondary_error_m,
                            "secondary_goal_index": command.secondary_goal_index,
                            "handoff_phase": command.phase,
                            "diagnostics": execution.diagnostics,
                        },
                    )
                    if command.done:
                        return _CapturedMotionOutcome(
                            tuple(physical_state[name] for name in target.joint_ids),
                            view.observation_ref,
                            postprocess_payload={
                                "verification_mode": "measured_door_joint_angle",
                                "measured_angle_rad": command.measured_angle,
                                "target_angle_rad": motion.door.target_angle_rad,
                                "secondary_error_m": command.secondary_error_m,
                                "secondary_goal_index": command.secondary_goal_index,
                                "handoff_phase": command.phase,
                            },
                        )
                    if step == step_budget:
                        raise PluginContractError("revolute_door exhausted the timeout-derived command budget")
                    capture_identity = (view.run_id, view.generation, view.plan_digest)
                    retained_positions: tuple[dict[str, float], dict[str, float], dict[str, float]] | None = None
                    entry_deferred = False
                    quiet_recaptures = 0
                    quiet_after: tuple[PlanningCaptureView, _DeferredDoorQuietCommand] | None = None
                    # A later stale admission keeps one already-computed command.
                    # It can only retry after the public helper drained a rejected,
                    # unapplied submission; every retry needs fresh domain guards.
                    for freshness_attempt in range(_CAPTURE_STALE_RETRY_LIMIT + 1):
                        suffix = f"{ordinal:08d}-{attempt:04d}-{step:08d}-{freshness_attempt:04d}"
                        chunk = ControlChunk(
                            run_id=view.run_id,
                            chunk_id=f"mission-wholebody-chunk-{suffix}",
                            session_id=session.session_id,
                            generation=view.generation,
                            dependency=revalidation.result.dependency,
                            observation=view.observation_ref,
                            tracks=(
                                ControlTrack(
                                    track_id=f"mission-wholebody-track-{suffix}",
                                    resource=ActuatorResource(
                                        EntityId(target.entity_id), ResourceGroupId(target.group),
                                    ),
                                    controller=ControllerId(target.controller_id),
                                    command_space=CommandSpaceId(target.command_space_id),
                                    frames=tuple(
                                        ControlFrame(
                                            frame.time_from_start_s, target.joint_ids,
                                            tuple(frame.positions[name] for name in target.joint_ids),
                                            target.position_units,
                                        ) for frame in physical_window.frames
                                    ) if physical_window is not None else (
                                        ControlFrame(
                                            0.0,
                                            target.joint_ids,
                                            tuple(references.get(name, physical_state[name])
                                                  for name in target.joint_ids),
                                            target.position_units,
                                        ),
                                        ControlFrame(
                                            config.dt,
                                            target.joint_ids,
                                            tuple(physical_command[name] for name in target.joint_ids),
                                            target.position_units,
                                        ),
                                    ),
                                    interpolation=InterpolationMode.LINEAR,
                                ),
                            ),
                            execution=ChunkExecutionPolicy(completion=CompletionPolicy.ALL_FRAMES_APPLIED),
                            provenance=ControlProvenance(
                                producer=PLUGIN_ID,
                                producer_version=PLUGIN_VERSION,
                                trace_id=f"mission-wholebody-{suffix}",
                                details={
                                    "fastsim.mission_schema": "fastsim-mission-wholebody-control/1",
                                    "fastsim.planning_dependency": revalidation.provenance_details,
                                    "solver_profile": motion.solver_profile,
                                },
                            ),
                        )
                        try:
                            result = await self._submit_sealed_arm_control(
                                session,
                                chunk,
                                planning_submission=revalidation.submission,
                                motion_name=motion.name,
                            )
                            break
                        except PlanningCaptureError as error:
                            if error.code != "CAPTURE_STALE":
                                raise
                            if step == 0:
                                raise _WholeBodyStartStale(error) from error
                            if single_checkpoint is not None and isinstance(error, _UnappliedSealedCaptureStale):
                                if single_stale_retries == _CAPTURE_STALE_RETRY_LIMIT:
                                    raise
                                if (self._session is not session
                                        or (self._run_id, self._plan_digest) != (view.run_id, view.plan_digest)
                                        or target.descriptor not in view.targets):
                                    raise PluginContractError("single door retry lost its Run, plan, session or grant") from error
                                previous = capture.physical_positions(execution._command_positions(
                                    single_checkpoint.values["command_q"], state,
                                ))
                                applied = self._control_references.positions(
                                    view.run_id, view.generation, session.session_id, target.entity_id,
                                )
                                if any(name not in applied or not math.isclose(
                                    previous[name], applied[name], rel_tol=0., abs_tol=1e-10,
                                ) for name in target.joint_ids):
                                    raise PluginContractError("single door retry lost its acknowledged drive reference") from error
                                await self._run_retained_thread(
                                    f"wholebody-discard-unapplied:{ordinal}:{step}",
                                    execution._restore_single_command, single_checkpoint,
                                )
                                single_stale_retries += 1
                                self._publish("mission.revolute_door.command_discarded", {
                                    "ordinal": ordinal, "motion": motion.name, "control_steps": step,
                                    "capture_id": view.capture_id, "sim_tick": view.publication.sim_tick,
                                    "reason": "unapplied_sealed_capture_stale", "sdk_zero_applied": True,
                                    "next": "fresh_capture_and_solve", "consecutive_retries": single_stale_retries,
                                })
                                entry_deferred = True
                                break
                            if (not execution.serial_handoff
                                    or not isinstance(error, _UnappliedSealedCaptureStale)
                                    or freshness_attempt == _CAPTURE_STALE_RETRY_LIMIT):
                                raise
                            if retained_positions is None:
                                prepared = execution._prepared_revalidation_positions()
                                if prepared is None:
                                    raise PluginContractError(
                                        "stale serial command has no retained validation facts",
                                    ) from error
                                retained_positions = (
                                    execution._canonicalize_owned_physical_holds(capture.physical_positions(prepared[0])),
                                    execution._canonicalize_owned_physical_holds(capture.physical_positions(prepared[1])),
                                    capture.physical_positions(prepared[2]),
                                )
                                if any(retained_positions[0][name] != physical_command[name]
                                       for name in target.joint_ids):
                                    raise PluginContractError(
                                        "retained serial command changed its physical target",
                                    ) from error
                                if physical_window is not None:
                                    first_positions = physical_window.frames[0].positions
                                    if any(not math.isclose(
                                        retained_positions[2][name], first_positions[name], rel_tol=0., abs_tol=1e-12,
                                    ) for name in target.joint_ids):
                                        raise PluginContractError(
                                            "retained serial command changed its previously applied drive reference",
                                        ) from error
                                    retained_positions[2].update({
                                        name: first_positions[name] for name in target.joint_ids
                                    })
                            while True:
                                old_capture_id = view.capture_id
                                await resources.aclose()
                                revalidation = await self._capture_wholebody_step(
                                    capture=capture, target_entity_id=target.entity_id,
                                    door_entity_id=door_entity, resources=resources,
                                )
                                revalidated_at = time.perf_counter()
                                view = revalidation.validated_at
                                if (view.run_id, view.generation, view.plan_digest) != capture_identity:
                                    raise PluginContractError(
                                        "retained serial command capture identity changed",
                                    ) from error
                                if self._session is not session or target.descriptor not in view.targets:
                                    raise PluginContractError(
                                        "retained serial command lost its exact session or grant",
                                    ) from error
                                if revalidation.submission is None:
                                    raise PluginContractError(
                                        "retained serial command has no fresh sealed submission",
                                    ) from error
                                if quiet_after is not None:
                                    prior_view, prior_pause = quiet_after
                                    if (view.capture_id == prior_view.capture_id
                                            or view.publication.sim_tick <= prior_view.publication.sim_tick
                                            or view.observation_ref.sim_time_s <= prior_pause.timestamp):
                                        raise PluginContractError(
                                            "retained quiet retry did not obtain a newer capture",
                                        ) from error
                                self._validate_tree_holds(view, target.entity_id, declaration.motion.lock_joints)
                                state = await self._run_retained_thread(
                                    f"wholebody-fresh-state:{ordinal}:{step}:{freshness_attempt}", capture.state, view,
                                )
                                if quiet_after is not None and state.timestamp <= quiet_after[1].timestamp:
                                    raise PluginContractError(
                                        "retained quiet retry reused its numerical observation time",
                                    ) from error
                                assert secondary_binding is not None and motion.secondary_ee is not None
                                anchor_id, anchor = self._captured_door_secondary_anchor(view, motion.secondary_ee)
                                if anchor_id != secondary_binding[0]:
                                    raise PluginContractError(
                                        "retained serial command secondary anchor identity changed",
                                    ) from error
                                state = replace(
                                    state, secondary_goals=tuple(anchor.compose(goal) for goal in secondary_binding[1]),
                                )
                                candidate, reference, previous = (
                                    capture.solver_positions(row) for row in retained_positions
                                )
                                model_window = None if physical_window is None else WholeBodyReferenceWindow(
                                    basis_timestamp_s=physical_window.basis_timestamp_s,
                                    frames=tuple(WholeBodyReferenceFrame(
                                        frame.time_from_start_s, capture.solver_positions(frame.positions),
                                    ) for frame in physical_window.frames),
                                )
                                def revalidate_command(
                                    active_execution: RevoluteDoorExecution, captured_state: WholeBodyState,
                                    candidate_positions: dict[str, float], reference_positions: dict[str, float],
                                    previous_positions: dict[str, float],
                                    reference_window: WholeBodyReferenceWindow | None,
                                ) -> WholeBodyCommand | _DeferredDoorEntryCommand | _DeferredDoorQuietCommand:
                                    if reference_window is None:
                                        return active_execution._revalidate_prepared_command(
                                            captured_state, candidate_positions=candidate_positions,
                                            reference_positions=reference_positions,
                                            previous_positions=previous_positions,
                                        )
                                    return active_execution._revalidate_prepared_command(
                                        captured_state, candidate_positions=candidate_positions,
                                        reference_positions=reference_positions, previous_positions=previous_positions,
                                        reference_window=reference_window,
                                    )

                                fresh_command = await self._run_retained_thread(
                                    f"wholebody-revalidate:{ordinal}:{step}:{freshness_attempt}",
                                    revalidate_command, execution, state, candidate, reference, previous, model_window,
                                )
                                quiet_pause = None
                                if isinstance(fresh_command, _DeferredDoorQuietCommand):
                                    quiet_pause = fresh_command
                                    if execution._prepared_command is not quiet_pause.prepared:
                                        raise PluginContractError(
                                            "retained quiet retry lost its prepared owner",
                                        ) from error
                                    fresh_command = quiet_pause.command
                                if isinstance(fresh_command, _DeferredDoorEntryCommand):
                                    deferred_window = fresh_command.reference_window
                                    if (deferred_window is None) != (physical_window is None):
                                        raise PluginContractError(
                                            "deferred entry changed its reference window identity",
                                        ) from error
                                    if deferred_window is not None and physical_window is not None:
                                        self._validate_retained_reference_window(
                                            physical_window, self._physical_reference_window(
                                                replace(command, positions=deferred_window.frames[-1].positions,
                                                        reference_window=deferred_window),
                                                capture.physical_positions,
                                                basis_timestamp_s=physical_window.basis_timestamp_s,
                                                frame_period_s=window_frame_period_s, max_window_s=max_window_s,
                                                active_joint_ids=target.joint_ids,
                                            ), target.joint_ids,
                                        )
                                    # This branch follows only a drained, zero-applied
                                    # stale submission and precedes any fresh submit.
                                    if self._session is not session or target.descriptor not in view.targets:
                                        raise PluginContractError(
                                            "deferred entry lost its exact session or grant",
                                        ) from error
                                    references = self._control_references.positions(
                                        view.run_id, view.generation, session.session_id, target.entity_id,
                                    )
                                    if any(name not in references or not math.isclose(
                                        references[name], retained_positions[2][name], rel_tol=0., abs_tol=1e-12,
                                    ) for name in target.joint_ids):
                                        raise PluginContractError(
                                            "deferred entry lost its previously applied drive reference",
                                        ) from error
                                    if physical_window is None:
                                        await self._run_retained_thread(
                                            f"wholebody-entry-restore:{ordinal}:{step}:{freshness_attempt}",
                                            execution._restore_deferred_entry_command, fresh_command, state, previous,
                                        )
                                    else:
                                        await self._run_retained_thread(
                                            f"wholebody-window-restore:{ordinal}:{step}:{freshness_attempt}",
                                            execution._restore_unapplied_reference_window, state, previous,
                                        )
                                    await resources.aclose()
                                    self._publish("mission.revolute_door.preflight", {
                                        "ordinal": ordinal, "motion": motion.name, "control_steps": step,
                                        "next": "fresh_capture", "reason": "entry_steady_drive_reserve",
                                        "capture_id": view.capture_id, "run_id": view.run_id,
                                        "generation": view.generation, "plan_digest": view.plan_digest,
                                        "sim_tick": view.publication.sim_tick, "sdk_zero_applied": True,
                                        "diagnostics": execution.diagnostics,
                                    })
                                    await self._wait_for_door_quiet_tick(
                                        view, fresh_command, session_id=session.session_id,
                                    )
                                    entry_deferred = True
                                    break
                                if physical_window is not None and fresh_command.phase != command.phase:
                                    raise PluginContractError(
                                        "retained serial validation changed its reference window phase",
                                    ) from error
                                if fresh_command.done:
                                    raise PluginContractError(
                                        "retained serial validation advanced command completion",
                                    ) from error
                                validated_positions = capture.physical_positions(fresh_command.positions)
                                if any(not math.isclose(validated_positions[name], retained_positions[0][name],
                                                        rel_tol=0., abs_tol=1e-12) for name in target.joint_ids):
                                    raise PluginContractError(
                                        "retained serial validation changed an actuator target",
                                    ) from error
                                self._validate_retained_reference_window(
                                    physical_window, self._physical_reference_window(
                                        fresh_command, capture.physical_positions,
                                        basis_timestamp_s=(state.timestamp if physical_window is None
                                                           else physical_window.basis_timestamp_s),
                                        frame_period_s=window_frame_period_s, max_window_s=max_window_s,
                                        active_joint_ids=target.joint_ids,
                                    ), target.joint_ids,
                                )
                                references = self._control_references.positions(
                                    view.run_id, view.generation, session.session_id, target.entity_id,
                                )
                                if any(name not in references or not math.isclose(
                                    references[name], retained_positions[2][name], rel_tol=0., abs_tol=1e-12,
                                ) for name in target.joint_ids):
                                    raise PluginContractError(
                                        "retained serial command lost its previously applied drive reference",
                                    ) from error
                                if quiet_pause is not None:
                                    if fresh_command.phase != command.phase:
                                        raise PluginContractError("retained quiet retry changed its phase") from error
                                    if quiet_recaptures == _CAPTURE_STALE_RETRY_LIMIT:
                                        raise RuntimeError(
                                            "retained command exhausted its bounded quiet recaptures",
                                        ) from error
                                    quiet_recaptures += 1
                                    quiet_after = view, quiet_pause
                                    await resources.aclose()
                                    self._publish("mission.revolute_door.preflight", {
                                        "ordinal": ordinal, "motion": motion.name, "control_steps": step,
                                        "next": "fresh_capture", "reason": "retained_door_quiet_budget",
                                        "capture_id": view.capture_id, "run_id": view.run_id,
                                        "generation": view.generation, "plan_digest": view.plan_digest,
                                        "sim_tick": view.publication.sim_tick, "sdk_zero_applied": True,
                                        "quiet_recaptures": quiet_recaptures, "diagnostics": quiet_pause.diagnostics,
                                    })
                                    await self._wait_for_door_quiet_tick(
                                        view, quiet_pause, session_id=session.session_id,
                                    )
                                    continue
                                command = fresh_command
                                physical_state = capture.physical_positions(state.positions)
                                # Model-coordinate conversion is only for validation.
                                # Submit the exact original physical actuator values.
                                physical_command = retained_positions[0]
                                execution.diagnostics["capture_to_command_wall_s"] = time.perf_counter()-revalidated_at
                                self._publish("mission.revolute_door.command_revalidated", {
                                    "ordinal": ordinal, "motion": motion.name, "control_steps": step,
                                    "freshness_attempt": freshness_attempt + 1,
                                    "source_capture_id": old_capture_id, "capture_id": view.capture_id,
                                    "target_status": "requested", "diagnostics": execution.diagnostics,
                                })
                                break
                            if entry_deferred:
                                break
                    if entry_deferred:
                        continue
                    if result.status is not ChunkStatus.SUCCEEDED or not isinstance(
                        result.final_observation, ControlObservationRef
                    ):
                        if physical_window is not None:
                            self._control_references.invalidate(chunk)
                        raise PluginContractError("wholebody segment did not complete with a measured observation")
                    single_stale_retries = 0
                    if physical_window is not None:
                        self._acknowledge_reference_window(
                            execution, session, chunk, result, target=target,
                        )
                    elif execution.serial_handoff and command.phase == "enter":
                        if result.applied_frames != result.planned_frames:
                            raise PluginContractError(
                                "entry transaction requires successful application of every body frame",
                            )
                        execution._acknowledge_entry_command()
                    release_joints = {}
                    release_hold_joint_ids: tuple[str, ...] = ()
                    hold_aperture = False
                    if release_motion is not None and execution.handoff is not None:
                        separate_release = execution.serial_handoff and not (
                            set(release_motion.joints) & set(target.joint_ids)
                        )
                        hold_aperture = execution.handoff.primary_cleared and not release_aperture_held
                        if hold_aperture and separate_release and release_pause_held:
                            # The separate jaw resource still owns the last
                            # successfully applied pause reference. Recapturing
                            # another actual hold would ratchet its servo target
                            # under load. Measured geometry is checked each step.
                            release_aperture_held = True
                        elif hold_aperture:
                            # The closure has a separate physical control group.
                            # Replacing its last opening reference requires an
                            # actual hold command, not only a zero QP velocity.
                            release_joints = {name: physical_state[name] for name in release_motion.joints}
                            release_hold_joint_ids = tuple(release_motion.joints)
                        elif command.phase == "release":
                            release_targets = dict(execution.handoff.release_targets)
                            if not set(release_targets) <= set(release_motion.joints):
                                raise PluginContractError("door release requested an undeclared physical closure axis")
                            if execution.serial_handoff and (
                                (execution.handoff.release_unloading
                                 and not execution.handoff.release_clearance_opening)
                                or not execution.handoff.door_stationary
                            ):
                                # These policy states request actual aperture
                                # holds, rather than another opening increment.
                                release_targets = {}
                            # Empty targets pause opening. They still require a
                            # physical hold to stop the old outward reference;
                            # unrequested axes also hold in a multi-axis jaw.
                            if release_targets or not (separate_release and release_pause_held):
                                release_joints = {
                                    name: release_targets[name] if name in release_targets else physical_state[name]
                                    for name in release_motion.joints
                                }
                                release_hold_joint_ids = tuple(
                                    name for name in release_motion.joints if name not in release_targets
                                )
                    if release_joints:
                        # End the QP capture before taking a separate physical-joints
                        # transaction. The next iteration must recapture the closure.
                        await resources.aclose()
                        if self._client is None:
                            raise PluginContractError("door release requires the public physical control client")
                        assert release_motion is not None
                        release_increment = replace(release_motion, joints=release_joints)
                        if execution.serial_handoff:
                            # Admission covers this bounded model segment.
                            # Observe tracking/contact again as soon as its
                            # frames apply instead of extending that horizon
                            # through an unbounded controller-settling tail.
                            release_increment = replace(release_increment, completion="all_frames_applied")
                        release_target = self._target_for_motion(release_increment)
                        release_admission: Callable[
                            [PlanningCaptureView, dict[str, float], float], Mapping[str, float]
                        ] | None = None
                        release_entities: tuple[str, ...] = ()
                        admitted_release_hold: bool | None = None
                        admitted_release_targets: dict[str, float] | None = None
                        admitted_release_identity: tuple[str, int, str, str] | None = None
                        admitted_reference_scope: _ReleaseReferenceScope | None = None
                        continuous_release = bool(
                            execution.serial_handoff and execution.handoff._release_drive_preparation_enabled
                            and separate_release
                        )
                        if execution.serial_handoff:
                            def admit_release(
                                view: PlanningCaptureView, joints: dict[str, float], duration_s: float,
                                *, active_execution: RevoluteDoorExecution = execution,
                                separate_resources: bool = separate_release,
                                acknowledged_pause: bool = release_pause_held,
                                acknowledged_identity: tuple[str, int, str, str] | None = release_pause_identity,
                                acknowledged_targets: dict[str, float] | None = (
                                    None if release_pause_reference is None else dict(release_pause_reference)
                                ),
                                continuous: bool = continuous_release,
                                jaw_target: _MissionTargetState = release_target,
                                previous_scope: _ReleaseReferenceScope | None = release_drive_scope,
                                previous_targets: dict[str, float] | None = (
                                    None if release_drive_targets is None else dict(release_drive_targets)
                                ),
                            ) -> Mapping[str, float]:
                                nonlocal admitted_release_hold, admitted_release_targets, admitted_release_identity
                                nonlocal admitted_reference_scope
                                admitted_state = capture.state(view)
                                previous_reference = None
                                if continuous:
                                    if (self._session is not session
                                            or (self._run_id, self._plan_digest) != (view.run_id, view.plan_digest)
                                            or set(joints) != set(jaw_target.joint_ids)):
                                        raise PluginContractError(
                                            "continuous release requires its exact owned jaw axes",
                                        )
                                    admitted_reference_scope = (
                                        view.run_id, view.generation, session.session_id, jaw_target.entity_id,
                                        view.plan_digest, jaw_target.joint_ids,
                                    )
                                    previous_reference = _release_reference_positions(
                                        self._control_references.positions(*admitted_reference_scope[:4]),
                                        admitted_reference_scope, previous_scope,
                                    )
                                    if previous_reference is not None and previous_reference != previous_targets:
                                        raise PluginContractError(
                                            "release reference changed outside its completed jaw command",
                                        )
                                if previous_reference is None:
                                    admitted = active_execution.admit_physical_release(
                                        admitted_state, view.scene_catalog, joints, duration_s,
                                    )
                                else:
                                    admitted = active_execution._admit_physical_release_reference(
                                        admitted_state, view.scene_catalog, joints, duration_s,
                                        previous_positions=previous_reference,
                                    )
                                fresh_stop = isinstance(admitted, _FreshReleaseReferenceStopTargets)
                                if fresh_stop and (
                                    not continuous or previous_reference is None
                                    or set(admitted) != set(joints) or set(admitted) != set(jaw_target.joint_ids)
                                    or any(isinstance(value, bool) or not isinstance(value, (int, float))
                                           or not math.isfinite(value) or value != admitted_state.positions[name]
                                           for name, value in admitted.items())
                                ):
                                    raise PluginContractError(
                                        "fresh release stop requires the complete literal current captured jaw",
                                    )
                                admitted_release_hold = all(math.isclose(
                                    admitted[name], admitted_state.positions[name], rel_tol=0., abs_tol=1e-12,
                                ) for name in joints)
                                identity = (view.run_id, view.generation, session.session_id, target.entity_id)
                                admitted_release_targets, admitted_release_identity = dict(admitted), identity
                                retain_hold = bool(separate_resources and acknowledged_pause and admitted_release_hold
                                                   and not fresh_stop)
                                if retain_hold:
                                    if (self._session is not session or acknowledged_identity != identity
                                            or acknowledged_targets is None
                                            or set(acknowledged_targets) != set(joints)):
                                        raise PluginContractError(
                                            "retained release hold lost its acknowledged identity",
                                        )
                                    references = self._control_references.positions(*identity)
                                    if any(name not in references or not math.isclose(
                                        references[name], acknowledged_targets[name], rel_tol=0., abs_tol=1e-12,
                                    ) for name in joints):
                                        raise PluginContractError(
                                            "retained release hold lost its acknowledged reference",
                                        )
                                self._publish("mission.revolute_door.release.checked", {
                                    "ordinal": ordinal, "motion": motion.name,
                                    "capture_id": view.capture_id, "generation": view.generation,
                                    "sim_time_s": admitted_state.timestamp,
                                    "requested_joints": dict(joints), "admitted_joints": dict(admitted),
                                    "target_status": "reference_retained" if retain_hold else "requested",
                                    "retained_joints": dict(acknowledged_targets or {}) if retain_hold else {},
                                    "release_opening_status": active_execution.diagnostics.get(
                                        "release_opening_status"),
                                    "release_opening_model_intervals": active_execution.diagnostics.get(
                                        "release_opening_model_intervals"),
                                    "release_opening_refinement_count": active_execution.diagnostics.get(
                                        "release_opening_refinement_count"),
                                })
                                if retain_hold:
                                    return _RetainedReleaseHoldTargets(admitted)
                                if (previous_reference is not None and admitted_reference_scope is not None
                                        and all(not math.isclose(admitted[name], admitted_state.positions[name],
                                                                 rel_tol=0., abs_tol=1e-12) for name in joints)):
                                    axes = admitted_reference_scope[-1]
                                    return _ReleaseReferenceTargets(admitted, _ReleaseReferenceAdmission(
                                        release_reference_owner, view, view.capture_id, admitted_reference_scope,
                                        duration_s, tuple(admitted_state.positions[name] for name in axes),
                                        tuple(joints[name] for name in axes),
                                        tuple(previous_reference[name] for name in axes),
                                        tuple(admitted[name] for name in axes),
                                    ))
                                return admitted

                            release_admission = admit_release
                            release_entities = tuple(dict.fromkeys(
                                (target.entity_id, door_entity, *collision_exempt_entities),
                            ))
                        self._publish("mission.revolute_door.release", {
                            "ordinal": ordinal, "motion": motion.name,
                            "group": release_target.group, "joints": dict(release_increment.joints),
                            "motion_contract": "physical-joints",
                            "captured_hold_joint_ids": release_hold_joint_ids,
                            "target_status": "requested",
                        })
                        try:
                            release_outcome = await self._submit_captured_motion_bounded(
                                self._client, target=release_target, motion=release_increment, ordinal=ordinal,
                                physical_duration_s=config.dt,
                                physical_hold_joint_ids=release_hold_joint_ids,
                                physical_admission=release_admission,
                                physical_expected_motion_entities=release_entities,
                                _release_reference_owner=release_reference_owner if continuous_release else None,
                            )
                        except _AppliedReleaseHoldRetained:
                            # The existing successful hold keeps ownership.
                            # No new ACK, drive target or progress is recorded.
                            continue
                        if continuous_release:
                            if (admitted_reference_scope is None or self._session is not session
                                    or release_outcome.control_observation is None
                                    or (release_outcome.control_observation.run_id,
                                        release_outcome.control_observation.generation) != admitted_reference_scope[:2]
                                    or (self._run_id, self._plan_digest) != (
                                        admitted_reference_scope[0], admitted_reference_scope[4])):
                                raise PluginContractError("release reference lost its completed Motion authority")
                            completed = _release_reference_positions(
                                self._control_references.positions(*admitted_reference_scope[:4]),
                                admitted_reference_scope, admitted_reference_scope,
                            )
                            assert completed is not None
                            if (tuple(completed[name] for name in admitted_reference_scope[-1])
                                    != release_outcome.positions):
                                raise PluginContractError(
                                    "release reference did not retain its literal applied endpoint",
                                )
                            release_drive_scope = admitted_reference_scope
                            release_drive_targets = dict(completed)
                        release_pause_held = (admitted_release_hold if admitted_release_hold is not None
                                              else set(release_hold_joint_ids) == set(release_motion.joints))
                        release_pause_reference = admitted_release_targets if release_pause_held else None
                        release_pause_identity = admitted_release_identity if release_pause_held else None
                        execution.diagnostics["release_applied_kind"] = "hold" if release_pause_held else "opening"
                        if hold_aperture:
                            release_aperture_held = True
            raise PluginContractError("revolute_door exhausted its command budget before measured angle completion")
        finally:
            if execution is not None:
                await self._run_retained_thread(f"wholebody-close:{ordinal}", execution.close)

    async def _wait_for_door_quiet_tick(
        self, after: PlanningCaptureView,
        pause: _SerialDoorQuietPause | _DeferredDoorEntryCommand | _DeferredDoorQuietCommand, *, session_id: str,
    ) -> None:
        """Wait for a committed tick, including ticks with no scene-state delta."""
        observations, scene = self._door_tick_observations, self._blueprint_scene_query
        if observations is None or scene is None:
            raise PluginContractError("serial door waiting requires observations and scene.query")
        subscription = observations.subscribe(capacity=16)
        deadline = asyncio.get_running_loop().time()+self._motion_timeout_s
        try:
            async with asyncio.timeout_at(deadline):
                while True:
                    if self._session is None or self._session.session_id != session_id:
                        raise PluginContractError("serial door wait changed its owned session")
                    if (self._run_id, self._plan_digest) != (after.run_id, after.plan_digest):
                        raise PluginContractError("serial door wait crossed a Run or plan boundary")
                    current = scene.state()
                    if (current.run_id, current.generation) != (after.run_id, after.generation):
                        raise PluginContractError("serial door wait crossed a Run or generation boundary")
                    if current.sim_tick < after.publication.sim_tick or current.sim_time_s < pause.timestamp:
                        raise PluginContractError("serial door wait observed backwards simulation time")
                    if current.sim_time_s > pause.phase_deadline_s:
                        raise RuntimeError(f"serial handoff {pause.phase} stalled before its measured waypoint")
                    if (pause.tracking_deadline_s is not None
                            and current.sim_time_s >= pause.tracking_deadline_s):
                        raise RuntimeError("joint path tracking timeout")
                    if current.sim_tick > after.publication.sim_tick and current.sim_time_s > pause.timestamp:
                        return
                    notification = await subscription.get_async(
                        timeout=max(0., deadline-asyncio.get_running_loop().time()),
                    )
                    if (notification.run_id, notification.generation) != (after.run_id, after.generation):
                        raise PluginContractError("serial door wait notification changed identity")
        except TimeoutError as error:
            raise PluginContractError("serial door wait timed out before simulation progress") from error
        finally:
            subscription.close()

    async def _submit_profiled_arm_bounded(
        self,
        *,
        target: _MissionTargetState,
        motion: JointMotion | PoseMotion | MultiPoseMotion,
        ordinal: int,
        pose_candidates: tuple[PoseEntry, ...] | Mapping[str, tuple[PoseEntry, ...]] | None = None,
        grasp_collision_entity_id: str | None = None,
    ) -> _CapturedMotionOutcome:
        history = None
        if motion.solver_profile is not None and self._blueprint_scene_query is not None:
            backend = self._motion_solver(motion)
            if backend.motion is not None:
                names = self._controlled_carrier_for(motion.solver_profile, target, backend.motion.lock_joints)
                if names:
                    if len(names) != 3:
                        raise PluginContractError("Planned carrier requires exactly three ordered axes")
                    if self._carrier_observations is None:
                        raise PluginContractError("Planned carrier history requires the prepared observation service")
                    history = CarrierSceneHistory(self._blueprint_scene_query, target.entity_id,
                                                  (names[0], names[1], names[2]), self._motion_timeout_s,
                                                  observations=self._carrier_observations)
        pause = self._planning_pause
        if pause is not None and history is not None:
            raise PluginContractError("paused arm planning does not support a moving carrier")
        async with pause.hold(self._motion_timeout_s) if pause is not None else nullcontext():
            try:
                if history is not None:
                    await history.start()
                return await self._submit_profiled_arm_observed(
                    target=target, motion=motion, ordinal=ordinal, pose_candidates=pose_candidates,
                    grasp_collision_entity_id=grasp_collision_entity_id, carrier_history=history,
                )
            finally:
                if history is not None:
                    await history.close()

    async def _submit_profiled_arm_observed(
        self,
        *,
        target: _MissionTargetState,
        motion: JointMotion | PoseMotion | MultiPoseMotion,
        ordinal: int,
        pose_candidates: tuple[PoseEntry, ...] | Mapping[str, tuple[PoseEntry, ...]] | None = None,
        grasp_collision_entity_id: str | None = None,
        carrier_history: CarrierSceneHistory | None = None,
    ) -> _CapturedMotionOutcome:
        self._retain_logical_payload_fence(target)
        try:
            approach = await self._submit_profiled_arm_fenced(
                target=target, motion=motion, ordinal=ordinal, pose_candidates=pose_candidates,
                grasp_collision_entity_id=grasp_collision_entity_id, carrier_history=carrier_history,
            )
            if not isinstance(motion, JointMotion) or motion.transition is None:
                return approach
            evidence = (approach.postprocess_payload or {}).get("transition")
            if not isinstance(evidence, Mapping):
                raise PluginContractError("transition completed without planning evidence")
            if evidence.get("selected_via") is None:
                return approach
            self._publish("mission.transition.approach.completed", {
                "ordinal": ordinal, "motion": motion.name, "evidence": evidence,
                "positions_sha256": _sha256_json(approach.positions),
            })
            # Keep the payload fence for the entire transaction. Do not reuse the
            # predicted departure or retry the already completed approach.
            departure = await self._submit_profiled_arm_fenced(
                target=target, motion=replace(motion, transition=None, allow_boundary_collision="none"),
                ordinal=ordinal, carrier_history=carrier_history,
                attempt_base=_CAPTURE_STALE_RETRY_LIMIT + 1,
            )
            return replace(departure, postprocess_payload={
                **(departure.postprocess_payload or {}), "transition": evidence,
                "transition_handoff": "controller_done_then_recapture",
                "transition_approach": approach.postprocess_payload,
            })
        finally:
            self._release_logical_payload_fence(target)

    async def _submit_profiled_arm_fenced(
        self,
        *,
        target: _MissionTargetState,
        motion: JointMotion | PoseMotion | MultiPoseMotion,
        ordinal: int,
        pose_candidates: tuple[PoseEntry, ...] | Mapping[str, tuple[PoseEntry, ...]] | None = None,
        grasp_collision_entity_id: str | None = None,
        carrier_history: CarrierSceneHistory | None = None,
        attempt_base: int = 0,
    ) -> _CapturedMotionOutcome:
        profile = motion.solver_profile
        planning_service = self._planning
        control_session = self._session
        solver_session = self._solver_session
        mesh_root = self._curobo_mesh_root
        if (
            profile is None
            or planning_service is None
            or control_session is None
            or solver_session is None
            or mesh_root is None
        ):
            raise PluginContractError(
                "profiled arm planning requires Mission-owned planning, control, solver, and mesh services"
            )
        if isinstance(motion, PoseMotion) and not pose_candidates:
            raise PluginContractError(f"Mission PoseMotion {motion.name!r} has no frozen admitted pose candidates")
        if isinstance(motion, PoseMotion) and isinstance(pose_candidates, Mapping):
            raise PluginContractError("PoseMotion requires a single-EE candidate sequence")
        if isinstance(motion, MultiPoseMotion) and not isinstance(pose_candidates, Mapping):
            raise PluginContractError("MultiPoseMotion requires frozen candidates keyed by EE")
        withdrawal = isinstance(motion, (PoseMotion, JointMotion)) and motion.withdrawal
        boundary_collision = (
            motion.allow_boundary_collision if isinstance(motion, (PoseMotion, JointMotion)) else "none"
        )
        if withdrawal and grasp_collision_entity_id is not None:
            raise PluginContractError("withdrawal cannot exclude a grasp object from collision planning")
        if grasp_collision_entity_id is not None and (not isinstance(motion, PoseMotion) or motion.name != "grasp"):
            raise PluginContractError("Mission grasp collision target may only be bound to the grasp PoseMotion")
        solver_backend = self._motion_solver(motion)
        if withdrawal and solver_backend.backend != "curobo":
            raise PluginContractError("withdrawal requires collision-aware curobo planning")
        assert solver_backend.motion is not None
        planned_carrier_joint_ids = self._controlled_carrier_for(profile, target, solver_backend.motion.lock_joints)
        solver_carrier_joint_ids = self._solver_carrier_for(profile, target)
        curobo_config = cast(CuroboConfig, solver_backend.config)
        motion_plan_options = MotionPlanOptions(
            max_attempts=curobo_config.motion_plan_max_attempts,
            timeout_s=self._motion_timeout_s,
            check_start_validity=withdrawal and boundary_collision == "none",
        )
        carrier_mode = "planned" if planned_carrier_joint_ids else "frozen"
        physical_base_control_submission = "atomic_with_arm" if planned_carrier_joint_ids else "none"
        mesh_store = self._curobo_mesh_store
        if mesh_store is None:
            mesh_store = await self._run_retained_thread(
                f"curobo-mesh-store:{ordinal:08d}",
                DirectoryMeshArtifactStore,
                mesh_root,
            )
            self._curobo_mesh_store = mesh_store
        retry_limit = (_CAPTURE_STALE_RETRY_LIMIT if self._arm_capture_stale_retries is None
                       else self._arm_capture_stale_retries)
        settle_after: ControlObservationRef | None = None
        for retry in range(retry_limit + 1):
            if settle_after is not None:
                await self._wait_for_carrier_settle(settle_after)
                settle_after = None
            attempt = attempt_base + retry
            try:
                lease, heartbeat, planning, locked_evidence = await self._capture_profiled_arm_source(
                    planning_service=planning_service,
                    control_session=control_session,
                    target=target,
                    solver_profile=profile,
                    planned_carrier_joint_ids=planned_carrier_joint_ids,
                    numeric_profile=solver_backend.motion,
                    carrier_history=carrier_history,
                )
            except _PlannedCarrierMoving as error:
                # A controller terminal receipt can precede the last physics
                # settling transient. Release the capture, then wait on committed
                # simulation progress; fast cached captures must not exhaust the
                # retry budget against the same physics tick.
                if retry >= retry_limit:
                    raise
                self._publish(
                    "mission.curobo.carrier.settling",
                    {
                        "ordinal": ordinal,
                        "solver_profile": profile,
                        "attempt": attempt,
                        "message": str(error),
                        "phase": "C0",
                        "sim_tick": None if error.observation is None else error.observation.sim_tick,
                        "sim_time_s": None if error.observation is None else error.observation.sim_time_s,
                    },
                )
                if error.observation is None:
                    raise PluginContractError("cuRobo settling source omitted its observation") from error
                settle_after = error.observation
                continue
            revalidation: PlanningRevalidationLease | None = None
            revalidation_heartbeat: asyncio.Task[None] | None = None
            primary: BaseException | None = None
            try:
                source = await self._run_retained_thread(
                    f"curobo-alignment-source:{ordinal:08d}:{attempt:04d}",
                    self._arm_alignment_source,
                    profile,
                )
                logical_bindings = self._logical_payload_bindings(planning, target)
                logical_witnesses = self._captured_logical_payload_witnesses(
                    planning, target, logical_bindings,
                )
                expected_motion_entities = tuple(sorted({
                    target.entity_id,
                    *(item.binding.selection.object_entity_id for item in logical_witnesses),
                }, key=str.encode))
                self._publish_curobo_locked_state_verified(
                    planning,
                    target,
                    locked_evidence,
                    solver_profile=profile,
                    ordinal=ordinal,
                    attempt=attempt,
                )
                projection = await capture_curobo_projection(
                    planning,
                    lease,
                    self._entity_scales,
                    robot_entity_id=target.entity_id,
                    alignment_source=source,
                    mesh_store=mesh_store,
                    resource_cache=self._curobo_resource_mesh_cache,
                    projection_cache=self._curobo_projection_cache,
                    attachment_selections=(
                        tuple(item.selection if item.solver_profile == profile else
                              replace(item.selection, robot_link=item.anchor) for item in logical_bindings)
                    ),
                    world_filter_link=solver_backend.robot_reference_link,
                    timeout=self._motion_timeout_s,
                )
                physical_start = self._captured_arm_joint_state(planning, target, source, projection)
                planned_carrier_c0_evidence = (
                    self._planned_carrier_stationary_evidence(
                        physical_start,
                        target,
                        planned_carrier_joint_ids,
                        phase="C0",
                        carrier_history=carrier_history, planning=planning,
                    )
                    if planned_carrier_joint_ids
                    else None
                )
                carrier_anchor: tuple[float, float, float] | None = None
                if solver_carrier_joint_ids:
                    projection, start, carrier_anchor = self._rebase_curobo_planar_base(
                        projection,
                        physical_start,
                        source,
                        solver_carrier_joint_ids,
                    )
                else:
                    start = physical_start
                uncorrected_start = start
                start, hold_corrections = self._numerical_captured_hold_state(
                    planning, target, start, solver_backend.motion.lock_joints, solver_carrier_joint_ids,
                )
                hold_corrections = tuple({
                    item.joint_id: item
                    for item in (*locked_evidence.roundoff_corrections, *hold_corrections)
                }.values())
                projection = self._bind_curobo_numerical_hold_alignment(
                    projection, uncorrected_start, start, hold_corrections,
                )
                self._publish_captured_hold_roundoff(
                    planning, target, physical_start, uncorrected_start, start, hold_corrections,
                    solver_profile=profile, ordinal=ordinal, backend="curobo",
                    locked_evidence=locked_evidence,
                )
                numerical_physical_positions = dict(zip(
                    physical_start.joint_names, physical_start.position, strict=True,
                ))
                numerical_physical_positions.update({
                    item.joint_id: item.corrected_position for item in hold_corrections
                })
                physical_reference_positions = tuple(
                    numerical_physical_positions[name] for name in physical_start.joint_names
                )
                physical_yaw_bounds = None
                if carrier_anchor is not None:
                    from .task.planar_bounds import local_yaw_bounds

                    yaw_name = solver_carrier_joint_ids[2]
                    yaw_joints = tuple(
                        joint for catalog in planning.scene_catalog.articulations
                        if catalog.entity_id == target.entity_id for joint in catalog.joints
                        if joint.joint_id == yaw_name or joint.authored_name == yaw_name
                    )
                    if len(yaw_joints) != 1 or yaw_joints[0].position_unit != "rad":
                        raise PluginContractError("manipulation yaw requires exact captured joint and rad units")
                    yaw_joint = yaw_joints[0]
                    if yaw_joint.lower is not None or yaw_joint.upper is not None:
                        if yaw_joint.lower is None or yaw_joint.upper is None:
                            raise PluginContractError("one-sided manipulation yaw limits are unsupported")
                        physical_yaw_bounds = (yaw_joint.lower, yaw_joint.upper)
                        bounds = local_yaw_bounds(*physical_yaw_bounds, carrier_anchor[2])
                        numeric = solver_backend.motion.capture(
                            dict(zip(start.joint_names, start.position, strict=True)),
                        )
                        authored_yaw_bounds = numeric.position_bounds.get(yaw_name, bounds)
                        bounds = (max(bounds[0], authored_yaw_bounds[0]), min(bounds[1], authored_yaw_bounds[1]))
                        if self._solver_session is None:
                            raise PluginContractError("Mission arm solver session is unavailable")
                        applied = await self._configure_runtime_arm_motion(
                            profile, replace(numeric,
                                             position_bounds=dict(numeric.position_bounds) | {yaw_name: bounds}),
                        )
                        if isinstance(applied, SolverErr):
                            raise PluginContractError(f"manipulation yaw limits rejected: {applied.error.message}")
                physical_motion_configuration = solver_backend.motion.capture(
                    dict(zip(start.joint_names, start.position, strict=True)),
                )
                if physical_yaw_bounds is not None:
                    physical_motion_configuration = replace(
                        physical_motion_configuration,
                        position_bounds=dict(physical_motion_configuration.position_bounds) | {yaw_name: bounds},
                    )
                derivative_projection = await self._configure_planar_derivative_configuration(
                    profile, physical_motion_configuration, start.joint_names,
                    solver_carrier_joint_ids, carrier_anchor,
                )
                # Every next C0 capture reinstalls the immutable authored profile
                # through _captured_locked_joint_evidence before deriving its box.
                selected_candidates: tuple[PoseEntry, ...] = ()
                goal: JointState | None = None
                request: JointPlanRequest | PosePlanRequest
                collision_policy = self._grasp_collision_policy(
                    projection,
                    grasp_collision_entity_id,
                )
                if isinstance(motion, PoseMotion) and motion.stationary_contact_links:
                    collision_policy = replace(
                        collision_policy, stationary_contact_links=motion.stationary_contact_links,
                    )
                posture_plan = None
                if isinstance(motion, JointMotion):
                    authored = dict(motion.joints)
                    physical_goal_positions = tuple(
                        authored.get(joint_id, current)
                        for joint_id, current in zip(
                            physical_start.joint_names,
                            physical_reference_positions,
                            strict=True,
                        )
                    )
                    goal_positions = (
                        self._curobo_planar_base_to_solver(
                            physical_goal_positions,
                            carrier_anchor,
                        )
                        if carrier_anchor is not None
                        else physical_goal_positions
                    )
                    goal = JointState(
                        robot_id=start.robot_id,
                        frame_id=start.frame_id,
                        joint_names=start.joint_names,
                        position=goal_positions,
                        revision=start.revision,
                    )
                    from fastsim_plugin_mission.task.motions.joint_policy import resolve_joint_motion

                    rows, joint_policy = resolve_joint_motion(
                        motion, physical_start.joint_names, physical_reference_positions,
                        base_mapping=PlanarMapping((*target.spawn_xyz_m[:2], target.spawn_yaw)),
                        base_joints=planned_carrier_joint_ids,
                        configured_locks=solver_backend.motion.lock_joints if solver_backend.motion is not None else (),
                    )
                    if motion.requires_goalset_planning or joint_policy.held_positions or joint_policy.free_joints:
                        from fastsim_plugin_mission.task.motions.joint_policy import solver_joint_masks
                        from fastsim_plugin_mission.task.unisolver.arm.types import PosturePlan

                        solver_free, held = solver_joint_masks(
                            joint_policy,
                            base_joints=planned_carrier_joint_ids,
                            base_yaw=carrier_anchor[2] if carrier_anchor is not None else 0.0,
                        )
                        posture_plan = PosturePlan(
                            goals=tuple(
                                replace(
                                    goal,
                                    position=(
                                        self._curobo_planar_base_to_solver(row, carrier_anchor)
                                        if carrier_anchor is not None
                                        else row
                                    ),
                                )
                                for row in rows
                            ),
                            free_joints=solver_free,
                            held_joints=held,
                            tolerance=motion.tolerance,
                            max_initial_penetration=motion.max_initial_penetration,
                            contact_scope=motion.contact_scope,
                        )
                    request = JointPlanRequest(
                        start_state=start,
                        posture=posture_plan,
                        goal_state=goal,
                        options=motion_plan_options,
                        robot_root=projection.robot_root,
                        hold_axis=self._captured_axis_hold(planning, projection, target, motion),
                        allow_boundary_collision=motion.allow_boundary_collision,
                    )
                elif isinstance(motion, MultiPoseMotion):
                    assert isinstance(pose_candidates, Mapping)
                    request = PosePlanRequest(
                        start_state=start,
                        goals=(self._captured_multi_pose_goal(
                            planning, projection, target, motion, pose_candidates,
                        ),),
                        collision_policy=collision_policy,
                        options=motion_plan_options,
                        robot_root=projection.robot_root,
                    )
                else:
                    assert isinstance(pose_candidates, tuple)
                    selected_candidates = tuple(
                        candidate for candidate in pose_candidates for _ in range(motion.target.variants_per_root)
                    )
                    goals = self._captured_pose_goals(
                        planning,
                        projection,
                        target,
                        motion,
                        selected_candidates,
                    )
                    request = PosePlanRequest(
                        start_state=start,
                        goals=goals,
                        collision_policy=collision_policy,
                        options=motion_plan_options,
                        robot_root=projection.robot_root,
                        hold_axis=self._captured_axis_hold(planning, projection, target, motion),
                        allow_boundary_collision=motion.allow_boundary_collision,
                    )
                curobo_facts = await self._run_retained_thread(
                    f"curobo-apply-align:{ordinal:08d}:{attempt:04d}",
                    self._apply_arm_context_and_capture_alignment,
                    profile,
                    projection,
                    FkRequest(
                        request.start_state,
                        tuple(fact.link_id for fact in projection.planning_alignment.link_world_poses),
                        projection.robot_root,
                        collision_policy=request.collision_policy,
                    ),
                    on_cancel=partial(self._cancel_active_solver, profile),
                )
                sample = AlignmentSample(
                    f"{planning.capture_id}:{profile}:{ordinal:08d}:{attempt:04d}",
                    projection.planning_alignment,
                    curobo_facts,
                )
                report, render = await self._run_retained_thread(
                    f"curobo-evaluate-align:{ordinal:08d}:{attempt:04d}",
                    self._evaluate_curobo_alignment,
                    sample,
                )
                await self._observe_curobo_alignment(profile, sample, report, render)
                if not report.accepted:
                    issue_codes = ", ".join(sorted({issue.code.value for issue in report.issues}))
                    raise PluginContractError(
                        f"cuRobo alignment sample {sample.sample_id!r} failed fixed acceptance thresholds: "
                        f"{issue_codes or 'unknown alignment error'}"
                    )
                try:
                    if isinstance(motion, JointMotion) and motion.transition is not None:
                        assert isinstance(request, JointPlanRequest)
                        plan = await self._plan_captured_joint_transition(
                            profile, motion, request, physical_reference_positions,
                            frozenset(joint_policy.held_positions), carrier_anchor, ordinal, attempt,
                            1.0 / target.descriptor.max_command_rate_hz,
                        )
                    else:
                        plan = await self._run_retained_thread(
                            f"curobo-plan:{ordinal:08d}:{attempt:04d}",
                            self._plan_profiled_arm,
                            profile,
                            request,
                            on_cancel=partial(self._cancel_active_solver, profile),
                        )
                except BaseException as error:
                    try:
                        await self._clear_curobo_alignment(sample.sample_id)
                    except BaseException as visualization_cleanup_error:
                        error.add_note(
                            "additional Mission cuRobo visualization cleanup failure: "
                            f"{type(visualization_cleanup_error).__name__}: "
                            f"{visualization_cleanup_error}"
                        )
                    raise
                await self._clear_curobo_alignment(sample.sample_id)
                solver_trajectory = plan.trajectory
                if plan.status is not PlanStatus.SUCCESS or solver_trajectory is None:
                    pose_detail = (
                        ""
                        if not isinstance(motion, PoseMotion)
                        else " targeting pose candidates "
                        + repr(tuple(candidate.name for candidate in selected_candidates))
                    )
                    failure = (_ArmPlanInfeasible if plan.status is PlanStatus.INFEASIBLE else PluginContractError)(
                        f"Mission arm solver {profile!r} for motion {motion.name!r} "
                        f"failed with status {plan.status.value}{pose_detail}"
                    )
                    try:
                        self._publish_curobo_plan_failure(
                            planning,
                            projection,
                            request,
                            plan,
                            target=target,
                            motion=motion,
                            solver_profile=profile,
                            ordinal=ordinal,
                            alignment_sample_id=sample.sample_id,
                        )
                    except Exception as evidence_error:
                        failure.add_note(
                            "additional Mission cuRobo planning failure evidence error: "
                            f"{type(evidence_error).__name__}: {evidence_error}"
                        )
                    raise failure
                tolerance = 1.0e-5
                self._validate_profiled_arm_trajectory(
                    solver_trajectory,
                    target=target,
                    start=start,
                    goal=goal if posture_plan is None else None,
                    solver_profile=profile,
                    planned_carrier_joint_ids=planned_carrier_joint_ids,
                    locked_joint_ids=solver_backend.motion.lock_joints,
                    tolerance=tolerance,
                )
                reference_start: JointState | None = None
                drive_references: dict[str, float] = {}
                reference_evidence: dict[str, object] = {}
                if self._preserve_drive_reference and any(
                    abs(value - expected) > tolerance
                    for row in solver_trajectory.position
                    for value, expected in zip(row, start.position, strict=True)
                ):
                    if planned_carrier_joint_ids or (isinstance(motion, JointMotion) and motion.transition is not None):
                        raise PluginContractError(
                            "drive reference continuity requires an ordinary frozen-carrier arm motion"
                        )
                    continuation = self._arm_drive_reference_start(
                        planning, target, start,
                        frozenset(solver_backend.motion.lock_joints)
                        | (frozenset(joint_policy.held_positions) if isinstance(motion, JointMotion) else frozenset()),
                    )
                    if continuation is not None:
                        reference_start, drive_references = continuation
                        reference_evidence = {
                            "measured_start": start.position,
                            "drive_start": reference_start.position,
                            "measured_plan_sha256": _sha256_json(solver_trajectory.position),
                        }
                        request = replace(request, start_state=reference_start)
                        plan = await self._run_retained_thread(
                            f"curobo-reference-plan:{ordinal:08d}:{attempt:04d}",
                            self._plan_profiled_arm, profile, request,
                            on_cancel=partial(self._cancel_active_solver, profile),
                        )
                        if plan.status is not PlanStatus.SUCCESS or plan.trajectory is None:
                            raise PluginContractError(
                                f"drive reference continuity arm plan failed for {motion.name!r}: "
                                f"{plan.status.value}; {plan.diagnostics!r}"
                            )
                        solver_trajectory = plan.trajectory
                        self._validate_profiled_arm_trajectory(
                            solver_trajectory, target=target, start=reference_start,
                            goal=goal if posture_plan is None else None,
                            solver_profile=profile, tolerance=tolerance,
                        )
                trajectory = (
                    self._restore_planar_base_trajectory(
                        solver_trajectory,
                        carrier_anchor,
                    )
                    if carrier_anchor is not None
                    else solver_trajectory
                )
                physical_derivative_validation = self._validate_planar_physical_derivatives(
                    trajectory, physical_motion_configuration, solver_carrier_joint_ids, carrier_anchor,
                )
                control_trajectory = self._control_trajectory(
                    trajectory,
                    target,
                    dict(zip(locked_evidence.joint_ids, locked_evidence.positions, strict=True)),
                )
                if physical_yaw_bounds is not None:
                    from .task.planar_bounds import validate_yaw_path

                    yaw_index = trajectory.joint_names.index(solver_carrier_joint_ids[2])
                    validate_yaw_path((row[yaw_index] for row in trajectory.position), physical_yaw_bounds)
                if isinstance(motion, JointMotion):
                    for row in trajectory.position:
                        observed = dict(zip(trajectory.joint_names, row, strict=True))
                        if any(abs(observed[n] - v) > motion.tolerance for n, v in joint_policy.held_positions.items()):
                            raise PluginContractError("planned trajectory moved a hold_current joint")
                selected_pose_candidate: str | None = None
                ee_goals = (
                    cast(EndEffectorGoal, request.goals[0])
                    if isinstance(motion, MultiPoseMotion) and isinstance(request, PosePlanRequest)
                    else None
                )
                if isinstance(motion, PoseMotion):
                    selected_goal_index = plan.selected_goal_index
                    if selected_goal_index is None and len(selected_candidates) == 1:
                        selected_goal_index = 0
                    if (
                        type(selected_goal_index) is not int
                        or selected_goal_index < 0
                        or selected_goal_index >= len(selected_candidates)
                    ):
                        raise PluginContractError(
                            f"Mission arm solver {profile!r} omitted a valid selected pose-goal index"
                        )
                    selected_pose_candidate = selected_candidates[selected_goal_index].name
                same_state = all(
                    abs(value - expected) <= tolerance
                    for waypoint in trajectory.position
                    for value, expected in zip(waypoint, physical_start.position, strict=True)
                )
                evidence = self._capture_evidence_from_view(
                    planning, target,
                    tuple(physical_start.position[physical_start.joint_names.index(name)] for name in target.joint_ids)
                    if reference_start is not None else control_trajectory.position[0],
                )
                common_postprocess = {
                    **({"drive_reference_continuity": reference_evidence} if reference_evidence else {}),
                    "transition": plan.diagnostics.get("transition"),
                    "collision_policy": self._collision_policy_evidence(request.collision_policy),
                    "allow_boundary_collision": request.allow_boundary_collision,
                    "planar_derivative_projection": derivative_projection,
                    "physical_derivative_validation": physical_derivative_validation,
                    "carrier_mode": carrier_mode,
                    "physical_base_control_submission": physical_base_control_submission,
                    "solver_joint_ids": trajectory.joint_names,
                    "planned_carrier_joint_ids": planned_carrier_joint_ids,
                    "planned_carrier_position_units": (target.position_units[: len(planned_carrier_joint_ids)]),
                    "planned_carrier_stationary_velocity_abs_tolerance_si_per_s": (
                        planned_carrier_c0_evidence.velocity_abs_tolerance_si_per_s
                        if planned_carrier_c0_evidence is not None
                        else None
                    ),
                    "planned_carrier_c0_velocities": (
                        planned_carrier_c0_evidence.velocities if planned_carrier_c0_evidence is not None else ()
                    ),
                    "planned_carrier_c0_measured_rest": (
                        planned_carrier_c0_evidence.measured_rest if planned_carrier_c0_evidence is not None else None
                    ),
                    "planned_carrier_c0_state_sha256": (
                        planned_carrier_c0_evidence.state_sha256 if planned_carrier_c0_evidence is not None else None
                    ),
                    "planned_carrier_c1_state_sha256": None,
                    "planned_carrier_trajectory_sha256": (
                        self._planned_carrier_trajectory_sha256(
                            trajectory,
                            planned_carrier_joint_ids,
                        )
                        if planned_carrier_joint_ids
                        else None
                    ),
                    "planned_carrier_start_state_sha256": (
                        _sha256_json(tuple(trajectory.position[0][:3])) if planned_carrier_joint_ids else None
                    ),
                    "planned_carrier_final_state_sha256": (
                        _sha256_json(tuple(trajectory.position[-1][:3])) if planned_carrier_joint_ids else None
                    ),
                    "locked_joint_ids": locked_evidence.joint_ids,
                    "locked_joint_state_sha256": locked_evidence.state_sha256,
                    "locked_position_overlay_verified": True,
                    "locked_position_model_bound": True,
                    "backend_reported_velocity_semantics": "diagnostic_only",
                    "non_carrier_velocity_diagnostic_abs_tolerance_si_per_s": (
                        _CUROBO_LOCKED_NON_CARRIER_VELOCITY_DIAGNOSTIC_ABS_TOL_SI
                    ),
                    "non_carrier_velocity_diagnostic_outlier_joint_ids": (
                        locked_evidence.non_carrier_velocity_diagnostic_outlier_joint_ids
                    ),
                    "frozen_carrier_joint_ids": locked_evidence.carrier_joint_ids,
                    "frozen_carrier_position_units": locked_evidence.carrier_position_units,
                    "frozen_carrier_state_sha256": locked_evidence.carrier_state_sha256,
                    "frozen_carrier_exact_zero": bool(locked_evidence.carrier_joint_ids)
                    and all(
                        locked_evidence.positions[locked_evidence.joint_ids.index(n)] == 0.0
                        for n in locked_evidence.carrier_joint_ids
                    ),
                    "robot_root_world_position_m": projection.robot_root.pose.position,
                    "robot_root_world_quaternion_wxyz": projection.robot_root.pose.quaternion,
                    "planned_capture_id": planning.capture_id,
                    "capture_id": planning.capture_id,
                    "generation": planning.generation,
                    "planned_sim_tick": planning.publication.sim_tick,
                    "sim_tick": planning.publication.sim_tick,
                    "solver_profile": profile,
                    "solver_operation": (
                        "plan_to_joint_goalset"
                        if isinstance(motion, JointMotion) and motion.goalset is not None
                        else "plan_to_pose"
                        if isinstance(motion, (PoseMotion, MultiPoseMotion))
                        else "plan_to_joints"
                    ),
                    "selected_pose_candidate": selected_pose_candidate,
                    **({
                        "simultaneous_ee_targets": {
                            ee: {"position_m": pose.position, "quaternion_wxyz": pose.quaternion,
                                 "frame_id": pose.frame_id.value}
                            for ee, pose in cast(EndEffectorGoal, request.goals[0]).poses.items()
                        },
                        "selected_pose_candidates": {
                            ee: candidates[0].name
                            for ee, candidates in cast(Mapping[str, tuple[PoseEntry, ...]], pose_candidates).items()
                        },
                    } if isinstance(motion, MultiPoseMotion) and isinstance(request, PosePlanRequest) else {}),
                    "alignment_sample_id": sample.sample_id,
                    "alignment_disposition": report.disposition.value,
                    "trajectory_waypoint_count": len(trajectory.position),
                    "trajectory_sha256": _sha256_json(trajectory.position),
                    "verified_target_positions_sha256": _sha256_json(trajectory.position[-1]),
                    "position_units": target.position_units,
                }
                if same_state:
                    if ee_goals is not None:
                        common_postprocess["ee_pose_verification"] = self._verify_captured_ee_goals(
                            planning, target, ee_goals,
                        )
                    self._world_capture_evidence.append(evidence)
                    self._publish_curobo_capture_completed(
                        evidence,
                        projection,
                        target=target,
                        solver_profile=profile,
                        solver_joint_ids=trajectory.joint_names,
                        locked_evidence=locked_evidence,
                        planned_carrier_start_evidence=planned_carrier_c0_evidence,
                        ordinal=ordinal,
                        collision_policy=request.collision_policy,
                    )
                    return _CapturedMotionOutcome(
                        positions=control_trajectory.position[-1],
                        control_observation=planning.observation_ref if ee_goals is not None else None,
                        postprocess_payload={
                            **common_postprocess,
                            "verification_mode": "curobo_solver_same_state",
                            "control_submission": "none_same_state",
                        },
                        selected_pose_candidate=selected_pose_candidate,
                        ee_goals=ee_goals,
                    )

                revalidation_started_ns = time.monotonic_ns()
                try:
                    revalidation = await lease.revalidate(
                        expected_motion_entities=expected_motion_entities,
                        timeout=self._motion_timeout_s,
                    )
                except PlanningCaptureError:
                    raise
                finally:
                    logging.getLogger(__name__).info(
                        "cuRobo stage label=revalidate:%08d:%04d elapsed_s=%.6f",
                        ordinal, attempt, (time.monotonic_ns() - revalidation_started_ns) / 1e9,
                    )
                if not isinstance(revalidation, PlanningRevalidationLease):
                    raise PluginContractError("profiled arm planning requires a public planning revalidation lease")
                revalidation_heartbeat = asyncio.create_task(self._heartbeat_planning_lease(revalidation))
                validated = revalidation.validated_at
                submission_handle = revalidation.submission
                if submission_handle is None:
                    raise PluginContractError("profiled arm revalidation omitted its one-shot submission handle")
                self._validate_arm_revalidation(
                    planning,
                    validated,
                    revalidation,
                    control_session=control_session,
                    target=target,
                    expected_motion_entities=expected_motion_entities,
                )
                self._validate_logical_payload_witnesses(
                    planning, validated, target, logical_bindings, logical_witnesses,
                )
                try:
                    validated_locked_evidence = self._captured_locked_joint_evidence(
                        validated,
                        target,
                        profile,
                        numeric_profile=solver_backend.motion,
                    )
                except _LockedJointPositionChanged as error:
                    if validated.observation_ref.sim_time_s <= planning.observation_ref.sim_time_s:
                        raise
                    # No control has been submitted. Rebuild from fresh physical
                    # evidence through the existing bounded stale-capture loop.
                    raise PlanningCaptureError("CAPTURE_STALE", str(error)) from error
                locked_handoff_evidence = self._locked_joint_handoff_evidence(
                    planning,
                    validated,
                    locked_evidence,
                    validated_locked_evidence,
                    target=target,
                )
                if not locked_handoff_evidence.verified:
                    raise PluginContractError(
                        "profiled arm sealed handoff projects a non-carrier locked joint outside "
                        "its fixed position overlay over one target command interval: "
                        f"joint_ids={locked_handoff_evidence.outlier_joint_ids!r}, "
                        "maximum_projected_position_envelope_si="
                        f"{locked_handoff_evidence.maximum_projected_position_envelope_si!r}, "
                        "position_abs_tolerance_si="
                        f"{locked_handoff_evidence.position_abs_tolerance_si!r}"
                    )
                validated_start = self._captured_arm_joint_state(
                    validated,
                    target,
                    source,
                    projection,
                )
                planned_carrier_c1_evidence = (
                    self._planned_carrier_stationary_evidence(
                        validated_start,
                        target,
                        planned_carrier_joint_ids,
                        phase="C1",
                        carrier_history=carrier_history, planning=validated,
                    )
                    if planned_carrier_joint_ids
                    else None
                )
                if any(
                    abs(actual - expected) > _CUROBO_TRAJECTORY_START_REVALIDATION_ABS_TOL_SI
                    for actual, expected in zip(
                        physical_start.position if reference_start is not None else trajectory.position[0],
                        validated_start.position,
                        strict=True,
                    )
                ):
                    raise PlanningCaptureError(
                        "CAPTURE_STALE",
                        "arm trajectory start changed before sealed submission",
                    )
                if drive_references:
                    current_references = self._control_references.positions(
                        planning.run_id, planning.generation, planning.session_id, target.entity_id,
                    )
                    if any(current_references.get(name) != value for name, value in drive_references.items()):
                        raise PlanningCaptureError("CAPTURE_STALE", "owned arm drive reference changed during planning")
                chunk = self._arm_control_chunk(
                    control_session,
                    revalidation,
                    target=target,
                    trajectory=control_trajectory,
                    solver_profile=profile,
                    locked_evidence=validated_locked_evidence,
                    locked_handoff_evidence=locked_handoff_evidence,
                    planned_carrier_c0_evidence=planned_carrier_c0_evidence,
                    planned_carrier_c1_evidence=planned_carrier_c1_evidence,
                    ordinal=ordinal,
                    attempt=attempt,
                    completion=(CompletionPolicy.CONTROLLER_DONE),
                )
                result = await self._submit_sealed_arm_control(
                    control_session,
                    chunk,
                    planning_submission=submission_handle,
                    motion_name=motion.name,
                )
                control_observation = self._require_controller_convergence(result, motion_name=motion.name)
                self._world_capture_evidence.append(evidence)
                self._publish_curobo_capture_completed(
                    evidence,
                    projection,
                    target=target,
                    solver_profile=profile,
                    solver_joint_ids=trajectory.joint_names,
                    locked_evidence=locked_evidence,
                    planned_carrier_start_evidence=planned_carrier_c0_evidence,
                    ordinal=ordinal,
                    collision_policy=request.collision_policy,
                )
                return _CapturedMotionOutcome(
                    positions=control_trajectory.position[-1],
                    control_observation=control_observation,
                    postprocess_payload={
                        **common_postprocess,
                        "control_submission": "fastsim_sealed_arm_trajectory",
                        "non_carrier_handoff_envelope_verified": (locked_handoff_evidence.verified),
                        "non_carrier_handoff_elapsed_s": locked_handoff_evidence.elapsed_s,
                        "non_carrier_handoff_projection_horizon_s": (locked_handoff_evidence.projection_horizon_s),
                        "non_carrier_handoff_position_abs_tolerance_si": (
                            locked_handoff_evidence.position_abs_tolerance_si
                        ),
                        "non_carrier_handoff_maximum_position_drift_si": (
                            locked_handoff_evidence.maximum_position_drift_si
                        ),
                        "non_carrier_handoff_maximum_observed_secant_drift_rate_si_per_s": (
                            locked_handoff_evidence.maximum_observed_secant_drift_rate_si_per_s
                        ),
                        "non_carrier_handoff_maximum_projected_position_envelope_si": (
                            locked_handoff_evidence.maximum_projected_position_envelope_si
                        ),
                        "planned_carrier_c1_velocities": (
                            planned_carrier_c1_evidence.velocities if planned_carrier_c1_evidence is not None else ()
                        ),
                        "planned_carrier_c1_measured_rest": (
                            planned_carrier_c1_evidence.measured_rest
                            if planned_carrier_c1_evidence is not None else None
                        ),
                        "planned_carrier_c1_state_sha256": (
                            planned_carrier_c1_evidence.state_sha256
                            if planned_carrier_c1_evidence is not None
                            else None
                        ),
                        "non_carrier_handoff_evidence_sha256": (locked_handoff_evidence.evidence_sha256),
                        "validated_capture_id": validated.capture_id,
                        "validated_sim_tick": validated.publication.sim_tick,
                        "validated_locked_joint_state_sha256": (validated_locked_evidence.state_sha256),
                        "validated_frozen_carrier_state_sha256": (validated_locked_evidence.carrier_state_sha256),
                        "planning_revalidation_sha256": revalidation.result.revalidation_digest,
                        "planning_submission_handle_id": submission_handle.handle_id,
                    },
                    selected_pose_candidate=selected_pose_candidate,
                    ee_goals=ee_goals,
                )
            except _PlannedCarrierMoving as error:
                if retry >= retry_limit or revalidation is None:
                    primary = error
                    raise
                settle_after = revalidation.validated_at.observation_ref
                self._publish(
                    "mission.curobo.carrier.settling",
                    {
                        "ordinal": ordinal,
                        "solver_profile": profile,
                        "attempt": attempt,
                        "phase": "C1",
                        "message": str(error),
                        "sim_tick": settle_after.sim_tick,
                        "sim_time_s": settle_after.sim_time_s,
                    },
                )
                # finally closes both captures before the next iteration waits.
                # This trajectory is discarded and never reaches submission.
                continue
            except PlanningCaptureError as error:
                if error.code == "CAPTURE_STALE" and retry < retry_limit:
                    logging.getLogger(__name__).warning(
                        "cuRobo arm capture retry ordinal=%s profile=%s attempt=%s capture=%s code=%s reason=%s",
                        ordinal, profile, attempt, planning.capture_id, error.code, error.message,
                    )
                    continue
                wrapped = PluginContractError(f"Mission arm sealed handoff failed ({error.code}): {error.message}")
                primary = wrapped
                raise wrapped from error
            except BaseException as error:
                primary = error
                raise
            finally:
                cleanup_error: BaseException | None = None
                if revalidation is not None:
                    assert revalidation_heartbeat is not None
                    try:
                        await self._close_planning_lease(revalidation_heartbeat, revalidation)
                    except BaseException as error:
                        cleanup_error = error
                try:
                    await self._close_planning_lease(heartbeat, lease)
                except BaseException as error:
                    if cleanup_error is None:
                        cleanup_error = error
                    else:
                        cleanup_error.add_note(f"additional cuRobo planning lease cleanup failure: {error}")
                if cleanup_error is not None:
                    if primary is None:
                        raise cleanup_error
                    primary.add_note(f"additional cuRobo planning lease cleanup failure: {cleanup_error}")
        raise AssertionError("bounded Mission arm capture-stale retry loop did not return")

    @staticmethod
    def _grasp_collision_policy(
        projection: CuroboCaptureProjection,
        entity_id: str | None,
    ) -> CollisionPolicy:
        if entity_id is None:
            return CollisionPolicy()
        objects = tuple(item for item in projection.collision_world.objects if item.object_id == entity_id)
        if len(objects) != 1:
            raise PluginContractError(
                f"Mission grasp target {entity_id!r} must map to exactly one collision object; found {len(objects)}"
            )
        collision_ids = tuple(collision.collision_id for link in objects[0].links for collision in link.collisions)
        if not collision_ids:
            raise PluginContractError(f"Mission grasp target {entity_id!r} has no collision IDs in the captured world")
        if len(collision_ids) != len(set(collision_ids)):
            raise PluginContractError(f"Mission grasp target {entity_id!r} has ambiguous collision IDs")
        # A grasp target is still a physical obstacle. Binding its identity
        # validates geometry availability; it does not authorize excluding the
        # entire object from the approach trajectory's collision checks.
        return CollisionPolicy()

    @staticmethod
    def _collision_policy_evidence(
        policy: CollisionPolicy,
    ) -> dict[str, object]:
        collision_ids = tuple(sorted(policy.disabled_collision_ids))
        return {
            "schema_version": "fastsim-mission-collision-policy/1",
            "scope": "request_only",
            "disabled_collision_id_count": len(collision_ids),
            "disabled_collision_ids_sample": collision_ids[:_CUROBO_PLAN_FAILURE_ID_SAMPLE_LIMIT],
            "disabled_collision_ids_sample_truncated": (len(collision_ids) > _CUROBO_PLAN_FAILURE_ID_SAMPLE_LIMIT),
            "disabled_collision_ids_sha256": _sha256_json(collision_ids),
            **({"stationary_contact_links": policy.stationary_contact_links,
                "stationary_contact_max_initial_penetration_m": 0.002,
                "stationary_contact_numerical_tolerance_m": 1.0e-5}
               if policy.stationary_contact_links else {}),
        }

    async def _wait_for_carrier_settle(self, after: ControlObservationRef | None) -> None:
        """Give the held base 50 ms of simulation time before another capture."""

        service = self._blueprint_scene_query
        if service is None or after is None:
            raise PluginContractError("cuRobo settling requires a measured source and scene.query")
        subscription = service.subscribe(capacity=16)
        deadline = asyncio.get_running_loop().time() + self._motion_timeout_s
        try:
            async with asyncio.timeout_at(deadline):
                while True:
                    state = service.state()
                    if state.run_id != after.run_id or state.generation != after.generation:
                        raise PluginContractError("cuRobo settling crossed a Run or generation boundary")
                    if state.sim_tick > after.sim_tick and state.sim_time_s >= after.sim_time_s + 0.05:
                        return
                    # Notifications only wake the wait; the committed scene state
                    # above remains authoritative, including after coalesced deltas.
                    await subscription.get_async(timeout=max(0.0, deadline - asyncio.get_running_loop().time()))
        except TimeoutError as error:
            raise PluginContractError("cuRobo settling timed out waiting for simulation progress") from error
        finally:
            subscription.close()

    def _arm_drive_reference_start(
        self, planning: PlanningCaptureView, target: _MissionTargetState, start: JointState,
        held_joint_ids: frozenset[str],
    ) -> tuple[JointState, dict[str, float]] | None:
        """Keep measured capture facts separate from an owned HOLD drive start."""
        references = self._control_references.positions(
            planning.run_id, planning.generation, planning.session_id, target.entity_id,
        )
        active = tuple(name for name in target.joint_ids if name not in held_joint_ids)
        previous = {name: references[name] for name in active if name in references}
        if not previous:
            return None  # First control in this authority scope has no preceding reference.
        if set(previous) != set(active):
            raise PluginContractError("drive reference continuity requires a complete owned arm reference")
        units = dict(zip(target.joint_ids, target.position_units, strict=True))
        measured = dict(zip(start.joint_names, start.position, strict=True))
        for name, value in previous.items():
            tolerance = (self._postprocess.position_tolerance_m if units[name] == "m"
                         else self._postprocess.position_tolerance_rad)
            if not math.isfinite(value) or abs(value - measured[name]) > tolerance:
                raise PluginContractError("drive reference continuity exceeds the existing tracking tolerance")
        positions = tuple(previous.get(name, value) for name, value in zip(
            start.joint_names, start.position, strict=True,
        ))
        if positions == start.position:
            return None
        return replace(start, position=positions), previous

    async def _capture_profiled_arm_source(
        self,
        *,
        planning_service: PlanningCaptureService,
        control_session: ScopedControlSession,
        target: _MissionTargetState,
        solver_profile: str,
        planned_carrier_joint_ids: tuple[str, ...] = (),
        numeric_profile: NumericMotionProfile | None = None,
        carrier_history: CarrierSceneHistory | None = None,
    ) -> tuple[
        PlanningGeometryBatchCaptureLease,
        asyncio.Task[None],
        PlanningCaptureView,
        _LockedJointCaptureEvidence,
    ]:
        """Acquire one coherent simulator-bound fixed-kinematics capture.

        The configured lock names define joints excluded from optimization. Their
        values come from this capture and update the cuRobo model. The later sealed handoff verifies
        that the captured fixed pose did not drift before physical control.
        """

        lease = await planning_service.capture(
            session_id=control_session.session_id,
            geometry=True,
            timeout=self._motion_timeout_s,
        )
        heartbeat = asyncio.create_task(self._heartbeat_planning_lease(lease))
        try:
            if not isinstance(lease, PlanningGeometryBatchCaptureLease):
                raise PluginContractError("profiled arm planning requires public batch geometry capture")
            batch_lease: PlanningGeometryBatchCaptureLease = lease
            planning = batch_lease.view
            if planned_carrier_joint_ids:
                transforms = planning.geometry_transforms
                if transforms is None:
                    raise PluginContractError("profiled arm capture omitted collision geometry transforms")
                captured_start = self._captured_joint_state(
                    planning,
                    target,
                    target.joint_ids,
                    FrameId(transforms.world_frame_id),
                )
                self._planned_carrier_stationary_evidence(
                    captured_start, target, planned_carrier_joint_ids, phase="C0",
                    carrier_history=carrier_history, planning=planning,
                )
            locked_evidence = await self._run_retained_thread(
                f"curobo-bind-locked-state:{planning.capture_id}",
                self._captured_locked_joint_evidence,
                planning,
                target,
                solver_profile,
                True,
                numeric_profile,
            )
            return batch_lease, heartbeat, planning, locked_evidence
        except BaseException as error:
            if isinstance(error, _PlannedCarrierMoving):
                error.observation = lease.view.observation_ref
            try:
                await self._close_planning_lease(heartbeat, lease)
            except BaseException as cleanup_error:
                if isinstance(error, _PlannedCarrierMoving):
                    if isinstance(cleanup_error, asyncio.CancelledError):
                        raise
                    raise PluginContractError(
                        "cuRobo settling capture cleanup failed; retry is unsafe"
                    ) from cleanup_error
                error.add_note(f"additional cuRobo diagnostic capture cleanup failure: {cleanup_error}")
            raise

    def _arm_alignment_source(self, solver_profile: str) -> RobotAlignmentSource:
        session = self._solver_session
        if session is None:
            raise PluginContractError("Mission arm solver session is unavailable")
        result = session.arm_alignment_source(solver_profile)
        if isinstance(result, SolverErr):
            raise PluginContractError(
                f"Mission arm solver {solver_profile!r} has no valid alignment source: {result.error.message}"
            )
        source = result.value
        if source.attachment_link is None and source.attachment_links:
            declaration = next(item for item in self._solver_configuration.solvers if item.key == solver_profile)
            model = declaration.robot_model
            if model is not None and len(model.tool_frames) == 1:
                anchor = model.tool_frames[0]
                if anchor in source.attachment_links:
                    source = replace(source, attachment_link=anchor)
        return source

    def _captured_locked_joint_evidence(
        self,
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        solver_profile: str,
        bind_non_carrier_from_capture: bool = False,
        numeric_profile: NumericMotionProfile | None = None,
    ) -> _LockedJointCaptureEvidence:
        session = self._solver_session
        if session is None:
            raise PluginContractError("Mission arm solver session is unavailable")
        declaration = next(item for item in self._solver_configuration.solvers if item.key == solver_profile)
        profile = declaration.motion if numeric_profile is None else numeric_profile
        if profile is None:
            raise PluginContractError("solver requires a numeric motion profile")
        key = (solver_profile, target.entity_id)
        if bind_non_carrier_from_capture:
            locked = dict.fromkeys(profile.lock_joints, 0.0)
        else:
            if key not in self._motion_hold_captures:
                raise PluginContractError("locked-joint validation requires an initial motion capture")
            locked = dict(self._motion_hold_captures[key])
        joint_ids = tuple(sorted(locked))
        embedded = self._embedded_base_contracts.get(target.entity_id)
        carrier_joint_ids = (
            tuple(joint_id for joint_id in embedded.joint_ids if joint_id in locked) if embedded is not None else ()
        )
        xy_only = (
            declaration.backend == "curobo" and embedded is not None
            and carrier_joint_ids == embedded.joint_ids[2:]
        )
        if carrier_joint_ids and (embedded is None or carrier_joint_ids != embedded.joint_ids) and not xy_only:
            raise PluginContractError(
                f"Mission arm solver profile {solver_profile!r} lost its complete frozen-carrier overlay"
            )

        articulations = tuple(
            item for item in planning.scene_catalog.articulations if item.entity_id == target.entity_id
        )
        states = tuple(item for item in planning.scene_state.articulation_states if item.entity_id == target.entity_id)
        if len(articulations) != 1 or len(states) != 1:
            raise PluginContractError("public planning capture omitted an exact locked-joint articulation")
        authored_joints = {joint.authored_name: joint for joint in articulations[0].joints}
        if len(authored_joints) != len(articulations[0].joints):
            raise PluginContractError("public planning capture locked-joint names are ambiguous")
        coupled_joint_ids = {
            joint_id
            for closure in planning.scene_catalog.point_closures
            if closure.entity_id == target.entity_id
            for joint_id in closure.coupled_joint_ids
        }
        required_locks = {
            joint.authored_name for joint in articulations[0].joints if joint.joint_id in coupled_joint_ids
        }
        if not required_locks <= set(locked):
            raise PluginContractError(
                "tree-only arm planning requires captured locks for all closed-loop joints: "
                + ", ".join(sorted(required_locks - set(locked)))
            )
        missing_catalog = tuple(name for name in joint_ids if name not in authored_joints)
        if missing_catalog:
            raise PluginContractError(
                f"public planning capture omitted locked joint {missing_catalog[0]!r} from the catalog"
            )
        state = states[0]
        if not (
            len(state.joint_ids)
            == len(state.positions)
            == len(state.velocities)
            == len(state.position_units)
            == len(set(state.joint_ids))
        ):
            raise PluginContractError("public planning capture locked-joint state is ambiguous or incomplete")
        position_by_id = dict(zip(state.joint_ids, state.positions, strict=True))
        velocity_by_id = dict(zip(state.joint_ids, state.velocities, strict=True))
        unit_by_id = dict(zip(state.joint_ids, state.position_units, strict=True))
        canonical_ids = tuple(authored_joints[name].joint_id for name in joint_ids)
        catalog_position_units = tuple(authored_joints[name].position_unit for name in joint_ids)
        missing_state = tuple(
            name
            for name, canonical_id in zip(joint_ids, canonical_ids, strict=True)
            if canonical_id not in position_by_id
        )
        if missing_state:
            raise PluginContractError(
                f"public planning capture omitted locked joint {missing_state[0]!r} from physical state"
            )
        positions = tuple(position_by_id[joint_id] for joint_id in canonical_ids)
        velocities = tuple(velocity_by_id[joint_id] for joint_id in canonical_ids)
        position_units = tuple(unit_by_id[joint_id] for joint_id in canonical_ids)
        numerical_positions, hold_corrections = self._project_captured_hold_positions(
            planning,
            target,
            dict(zip(joint_ids, positions, strict=True)),
            joint_ids,
            carrier_joint_ids,
            rejection_event=self._publish,
        )
        non_carrier_velocity_outliers: list[str] = []
        for joint_id, expected, observed, velocity, unit, catalog_unit in zip(
            joint_ids,
            (locked[name] for name in joint_ids),
            positions,
            velocities,
            position_units,
            catalog_position_units,
            strict=True,
        ):
            if catalog_unit not in {"m", "rad"}:
                raise PluginContractError(
                    f"public planning catalog locked joint {joint_id!r} has non-SI position unit {catalog_unit!r}"
                )
            if unit not in {"m", "rad"}:
                raise PluginContractError(
                    f"public planning capture locked joint {joint_id!r} has non-SI position unit {unit!r}"
                )
            if unit != catalog_unit:
                raise PluginContractError(
                    f"public planning capture locked joint {joint_id!r} position unit {unit!r} differs "
                    f"from catalog unit {catalog_unit!r}"
                )
            if not math.isfinite(expected) or not math.isfinite(observed) or not math.isfinite(velocity):
                raise PluginContractError(
                    f"public planning capture locked joint {joint_id!r} has non-finite solver or physical state"
                )
            carrier_joint = joint_id in carrier_joint_ids
            position_abs_tolerance = (
                _CUROBO_TRAJECTORY_START_REVALIDATION_ABS_TOL_SI
                if carrier_joint
                else _CUROBO_LOCKED_NON_CARRIER_POSITION_ABS_TOL_SI
            )
            velocity_abs_tolerance = (
                _CUROBO_PLANNED_CARRIER_STATIONARY_VELOCITY_ABS_TOL_SI
                if carrier_joint
                else _CUROBO_LOCKED_NON_CARRIER_VELOCITY_DIAGNOSTIC_ABS_TOL_SI
            )
            position_abs_delta = abs(observed - expected)
            velocity_abs_delta = abs(velocity)
            position_closed = bind_non_carrier_from_capture
            if not position_closed:
                position_closed = math.isclose(
                    observed,
                    expected,
                    rel_tol=0.0,
                    abs_tol=position_abs_tolerance,
                )
            velocity_closed = math.isclose(
                velocity,
                0.0,
                rel_tol=0.0,
                abs_tol=velocity_abs_tolerance,
            )
            if not position_closed or (carrier_joint and not velocity_closed):
                message = (
                    f"public planning capture locked joint {joint_id!r} differs from its solver "
                    f"position overlay: expected_position={expected!r} {unit}, "
                    f"observed_position={observed!r} {unit}, "
                    f"position_abs_delta={position_abs_delta!r} {unit}, "
                    f"position_abs_tolerance={position_abs_tolerance!r} {unit}, "
                    f"expected_velocity=0.0 {unit}/s, observed_velocity={velocity!r} {unit}/s, "
                    f"velocity_abs_delta={velocity_abs_delta!r} {unit}/s, "
                    f"velocity_abs_tolerance={velocity_abs_tolerance!r} {unit}/s"
                )
                if not carrier_joint and not position_closed:
                    raise _LockedJointPositionChanged(message)
                raise PluginContractError(message)
            if not carrier_joint and not velocity_closed:
                non_carrier_velocity_outliers.append(joint_id)
        if bind_non_carrier_from_capture:
            runtime_positions = tuple(
                (
                    joint_id,
                    float(numerical_positions[joint_id]),
                )
                for joint_id in joint_ids
            )
            locked = dict(runtime_positions)
            carrier = self._solver_carrier_for(solver_profile, target)
            solver_locks = {name: (0.0 if name in carrier else value) for name, value in locked.items()}
            applied = session.configure_motion(solver_profile, profile.capture(solver_locks))
            if isinstance(applied, SolverErr):
                raise PluginContractError(f"solver rejected captured motion constraints: {applied.error.message}")
            self._motion_hold_captures[key] = locked
        overlay_positions = tuple(locked[name] for name in joint_ids)
        if embedded is not None and carrier_joint_ids:
            carrier_units = tuple(position_units[joint_ids.index(joint_id)] for joint_id in carrier_joint_ids)
            expected_units = tuple(
                embedded.position_units[embedded.joint_ids.index(name)] for name in carrier_joint_ids
            )
            if carrier_units != expected_units:
                raise PluginContractError(
                    "public planning capture frozen-carrier units differ from the embedded-base declaration"
                )

        state_payload = {
            "joint_ids": joint_ids,
            "positions": positions,
            "velocities": velocities,
            "position_units": position_units,
        }
        carrier_payload = (
            {
                "joint_ids": carrier_joint_ids,
                "positions": tuple(position_by_id[authored_joints[n].joint_id] for n in carrier_joint_ids),
                "velocities": tuple(velocity_by_id[authored_joints[n].joint_id] for n in carrier_joint_ids),
                "position_units": embedded.position_units,
            }
            if embedded is not None and carrier_joint_ids
            else None
        )
        return _LockedJointCaptureEvidence(
            joint_ids=joint_ids,
            overlay_positions=overlay_positions,
            positions=positions,
            velocities=velocities,
            position_units=position_units,
            state_sha256=_sha256_json(state_payload),
            carrier_joint_ids=carrier_joint_ids,
            carrier_position_units=(embedded.position_units if embedded is not None and carrier_joint_ids else ()),
            carrier_state_sha256=(_sha256_json(carrier_payload) if carrier_payload is not None else None),
            non_carrier_velocity_diagnostic_outlier_joint_ids=tuple(non_carrier_velocity_outliers),
            roundoff_corrections=hold_corrections,
        )

    @staticmethod
    def _locked_joint_handoff_evidence(
        planned: PlanningCaptureView,
        validated: PlanningCaptureView,
        planned_evidence: _LockedJointCaptureEvidence,
        validated_evidence: _LockedJointCaptureEvidence,
        *,
        target: _MissionTargetState,
    ) -> _LockedJointHandoffEvidence:
        if (
            planned_evidence.joint_ids != validated_evidence.joint_ids
            or planned_evidence.overlay_positions != validated_evidence.overlay_positions
            or planned_evidence.position_units != validated_evidence.position_units
            or planned_evidence.carrier_joint_ids != validated_evidence.carrier_joint_ids
            or planned_evidence.carrier_position_units != validated_evidence.carrier_position_units
        ):
            raise PluginContractError("profiled arm sealed handoff changed the effective locked-joint declaration")
        planned_time_s = float(planned.observation_ref.sim_time_s)
        validated_time_s = float(validated.observation_ref.sim_time_s)
        elapsed_s = validated_time_s - planned_time_s
        command_rate_hz = float(target.descriptor.max_command_rate_hz)
        if (
            not math.isfinite(planned_time_s)
            or not math.isfinite(validated_time_s)
            or elapsed_s < 0.0
            or validated.publication.sim_tick < planned.publication.sim_tick
            or not math.isfinite(command_rate_hz)
            or command_rate_hz <= 0.0
        ):
            raise PluginContractError(
                "profiled arm sealed handoff has invalid capture time or target command-rate evidence"
            )
        projection_horizon_s = 1.0 / command_rate_hz
        carrier_joint_ids = set(planned_evidence.carrier_joint_ids)
        records: list[dict[str, object]] = []
        outlier_joint_ids: list[str] = []
        maximum_position_drift_si = 0.0
        maximum_observed_secant_drift_rate_si_per_s = 0.0
        maximum_projected_position_envelope_si = 0.0
        for joint_id, overlay, planned_position, validated_position, position_unit in zip(
            planned_evidence.joint_ids,
            planned_evidence.overlay_positions,
            planned_evidence.positions,
            validated_evidence.positions,
            planned_evidence.position_units,
            strict=True,
        ):
            if joint_id in carrier_joint_ids:
                continue
            position_drift_si = abs(validated_position - planned_position)
            if elapsed_s == 0.0:
                if position_drift_si != 0.0:
                    raise PluginContractError(
                        "profiled arm sealed handoff changed a locked joint at the same observation time"
                    )
                observed_secant_drift_rate_si_per_s = 0.0
            else:
                observed_secant_drift_rate_si_per_s = position_drift_si / elapsed_s
            validated_position_error_si = abs(validated_position - overlay)
            projected_position_envelope_si = (
                validated_position_error_si + observed_secant_drift_rate_si_per_s * projection_horizon_s
            )
            closed = (
                math.isfinite(observed_secant_drift_rate_si_per_s)
                and math.isfinite(projected_position_envelope_si)
                and projected_position_envelope_si <= _CUROBO_LOCKED_NON_CARRIER_POSITION_ABS_TOL_SI
            )
            if not closed:
                outlier_joint_ids.append(joint_id)
            maximum_position_drift_si = max(maximum_position_drift_si, position_drift_si)
            maximum_observed_secant_drift_rate_si_per_s = max(
                maximum_observed_secant_drift_rate_si_per_s,
                observed_secant_drift_rate_si_per_s,
            )
            maximum_projected_position_envelope_si = max(
                maximum_projected_position_envelope_si,
                projected_position_envelope_si,
            )
            records.append(
                {
                    "joint_id": joint_id,
                    "position_unit": position_unit,
                    "overlay_position": overlay,
                    "planned_position": planned_position,
                    "validated_position": validated_position,
                    "position_drift_si": position_drift_si,
                    "observed_secant_drift_rate_si_per_s": (observed_secant_drift_rate_si_per_s),
                    "validated_position_error_si": validated_position_error_si,
                    "projected_position_envelope_si": projected_position_envelope_si,
                    "closed": closed,
                }
            )
        payload = {
            "schema_version": "fastsim-mission-locked-joint-handoff/1",
            "planned_capture_id": planned.capture_id,
            "validated_capture_id": validated.capture_id,
            "elapsed_s": elapsed_s,
            "projection_horizon_s": projection_horizon_s,
            "position_abs_tolerance_si": _CUROBO_LOCKED_NON_CARRIER_POSITION_ABS_TOL_SI,
            "joints": records,
        }
        return _LockedJointHandoffEvidence(
            elapsed_s=elapsed_s,
            projection_horizon_s=projection_horizon_s,
            position_abs_tolerance_si=_CUROBO_LOCKED_NON_CARRIER_POSITION_ABS_TOL_SI,
            maximum_position_drift_si=maximum_position_drift_si,
            maximum_observed_secant_drift_rate_si_per_s=(maximum_observed_secant_drift_rate_si_per_s),
            maximum_projected_position_envelope_si=maximum_projected_position_envelope_si,
            outlier_joint_ids=tuple(outlier_joint_ids),
            evidence_sha256=_sha256_json(payload),
        )

    @staticmethod
    def _curobo_planar_base_to_solver(
        physical_positions: tuple[float, ...],
        anchor: tuple[float, float, float],
    ) -> tuple[float, ...]:
        """Express one physical joint row in the capture-local CuRobo base frame."""

        try:
            return PlanarMapping(anchor).to_local(physical_positions)
        except ValueError as error:
            raise PluginContractError(str(error)) from error

    @staticmethod
    def _curobo_planar_base_to_physical(
        solver_positions: tuple[float, ...],
        anchor: tuple[float, float, float],
    ) -> tuple[float, ...]:
        try:
            return PlanarMapping(anchor).to_parent(solver_positions)
        except ValueError as error:
            raise PluginContractError(str(error)) from error

    @staticmethod
    def _curobo_planar_base_derivative_to_solver(
        physical_values: tuple[float, ...] | None,
        anchor_yaw: float,
    ) -> tuple[float, ...] | None:
        if physical_values is None:
            return None
        try:
            return PlanarMapping((0.0, 0.0, anchor_yaw)).derivative_to_local(physical_values)
        except ValueError as error:
            raise PluginContractError(str(error)) from error

    @staticmethod
    def _curobo_planar_base_derivative_to_physical(
        solver_values: tuple[float, ...],
        anchor_yaw: float,
    ) -> tuple[float, ...]:
        try:
            return PlanarMapping((0.0, 0.0, anchor_yaw)).derivative_to_parent(solver_values)
        except ValueError as error:
            raise PluginContractError(str(error)) from error

    @staticmethod
    def _translate_lula_carrier_state(
        state: JointState, carrier: tuple[str, ...], locks: tuple[str, ...],
    ) -> tuple[JointState, tuple[float, float, float]]:
        """Keep physical XY axes; represent held yaw modulo whole revolutions."""
        if (len(carrier) != 3 or state.joint_names[:3] != carrier
                or set(carrier) - set(locks) != set(carrier[:2])):
            raise PluginContractError("mobile Lula requires XY active and yaw held on the ordered planar prefix")
        yaw = state.position[2]
        yaw_offset = yaw - math.remainder(yaw, math.tau)
        anchor = (state.position[0], state.position[1], yaw_offset)
        # Whole revolutions preserve the XY basis and all physical derivatives.
        # Retain the winding offset so submission restores the captured yaw.
        return replace(state, position=(0.0, 0.0, yaw - yaw_offset, *state.position[3:])), anchor

    @staticmethod
    def _rebase_arm_joint_state(
        state: JointState,
        carrier_joint_ids: tuple[str, ...],
    ) -> tuple[JointState, tuple[float, float, float] | None]:
        if not carrier_joint_ids:
            return state, None
        if len(carrier_joint_ids) != 3 or state.joint_names[:3] != carrier_joint_ids:
            raise PluginContractError("arm model must preserve the ordered x/y/yaw prefix")
        anchor = cast(tuple[float, float, float], state.position[:3])
        mapping = PlanarMapping(anchor)
        local_position = mapping.to_local(state.position)
        # This capture defines the origin exactly. Rotating zero can produce
        # -0.0, which differs from captured holds in the model identity digest.
        local_position = (0.0, 0.0, 0.0, *local_position[3:])
        return replace(
            state, position=local_position,
            velocity=None if state.velocity is None else mapping.derivative_to_local(state.velocity),
            acceleration=None if state.acceleration is None else mapping.derivative_to_local(state.acceleration),
        ), anchor

    @classmethod
    def _rebase_curobo_planar_base(
        cls,
        projection: CuroboCaptureProjection,
        physical_start: JointState,
        source: RobotAlignmentSource,
        carrier_joint_ids: tuple[str, ...],
    ) -> tuple[CuroboCaptureProjection, JointState, tuple[float, float, float]]:
        """Put CuRobo x/y/yaw at zero while retaining the captured world pose."""

        if (
            len(carrier_joint_ids) != 3
            or physical_start.joint_names[:3] != carrier_joint_ids
            or source.joint_ids[:3] != carrier_joint_ids
        ):
            raise PluginContractError("CuRobo planar-base rebase requires the exact ordered x/y/yaw prefix")
        if projection.projected_alignment is not None:
            raise PluginContractError("CuRobo planar-base rebase requires an unprojected physical capture")
        normalized_start, anchor = cls._rebase_arm_joint_state(physical_start, carrier_joint_ids)
        assert anchor is not None
        half_yaw = 0.5 * anchor[2]
        rebased_pose = projection.robot_root.pose.compose(
            Transform(
                (anchor[0], anchor[1], 0.0),
                (math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw)),
            )
        )
        rebased_root = RobotRootState(
            robot_id=projection.robot_root.robot_id,
            pose=rebased_pose,
            revision=projection.robot_root.revision,
            timestamp_s=projection.robot_root.timestamp_s,
        )
        rebased_world_pose = WorldPose(rebased_pose.position, rebased_pose.quaternion)
        root_fact_count = sum(
            fact.link_id == source.root_link for fact in projection.simulator_alignment.link_world_poses
        )
        if root_fact_count != 1:
            raise PluginContractError("CuRobo alignment did not publish one exact solver-root link fact")
        alignment = replace(
            projection.simulator_alignment,
            joint_state_sha256=solver_joint_state_sha256(
                physical_start.robot_id,
                physical_start.joint_names,
                normalized_start.position,
            ),
            solver_root_world_pose=rebased_world_pose,
            link_world_poses=tuple(
                replace(fact, world_pose=rebased_world_pose) if fact.link_id == source.root_link else fact
                for fact in projection.simulator_alignment.link_world_poses
            ),
        )
        rebased_projection = replace(
            projection,
            robot_root=rebased_root,
            projected_alignment=alignment,
        )
        return rebased_projection, normalized_start, anchor

    @staticmethod
    def _project_planar_derivative_configuration(
        configuration: MotionConfiguration,
        joint_names: tuple[str, ...],
        carrier_joint_ids: tuple[str, ...],
        anchor: tuple[float, float, float] | None,
    ) -> tuple[MotionConfiguration, dict[str, object]]:
        """Contain the local XY derivative box in the original physical box."""
        configuration.validate_joints(joint_names)
        if anchor is None:
            return configuration, {"rebased": False}
        if len(carrier_joint_ids) != 3 or joint_names[:3] != carrier_joint_ids:
            raise PluginContractError("derivative projection requires the ordered carrier prefix")
        mapping = PlanarMapping((0.0, 0.0, anchor[2]))
        columns = tuple(mapping.derivative_to_parent(row)[:2]
                        for row in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0)))
        coefficients = tuple(tuple(Fraction.from_float(abs(columns[j][i])) for j in range(2))
                             for i in range(2))

        def native_interior(value: Fraction) -> float:
            try:
                represented = struct.unpack("!f", struct.pack("!f", float(value)))[0]
            except (OverflowError, struct.error) as error:
                raise PluginContractError("projected derivative cap is not binary32 representable") from error
            if not math.isfinite(represented) or represented <= 0.0:
                raise PluginContractError("projected derivative cap has no positive binary32 interior")
            if Fraction.from_float(represented) > value:
                bits = struct.unpack("!I", struct.pack("!f", represented))[0]
                represented = struct.unpack("!f", struct.pack("!I", bits - 1))[0]
            if represented <= 0.0:
                raise PluginContractError("projected derivative cap has no positive binary32 interior")
            return cast(float, represented)

        updates = {}
        quantities: dict[str, dict[str, object]] = {}
        xy = carrier_joint_ids[:2]
        for quantity in ("velocity", "acceleration", "jerk"):
            field_name = quantity + "_limits"
            physical = getattr(configuration, field_name)
            if not physical:
                quantities[quantity] = {"explicit_caps": False}
                continue
            caps = tuple(Fraction(physical[name]) for name in xy)
            extents = tuple(sum((coefficients[i][j] * caps[j] for j in range(2)), Fraction())
                            for i in range(2))
            scale = min(Fraction(1), *(caps[i] / extents[i] for i in range(2)))
            local = tuple(native_interior(cap * scale) for cap in caps)
            # Exact fractions of the actual float rotation and native caps prove
            # containment without snapping near-zero/quarter-turn coefficients.
            if any(sum((coefficients[i][j] * Fraction.from_float(local[j]) for j in range(2)),
                       Fraction()) > caps[i] for i in range(2)):
                raise PluginContractError("projected derivative box exceeds original physical caps")
            updates[field_name] = dict(physical) | dict(zip(xy, local, strict=True))
            quantities[quantity] = {"explicit_caps": True,
                "physical_xy_caps": {name: physical[name] for name in xy},
                "numerical_xy_caps": dict(zip(xy, local, strict=True)),
                "exact_float_coefficient_containment_verified": True}
        return replace(configuration, **updates), {"rebased": True,
            "physical_xy_joint_ids": xy, "anchor_yaw": anchor[2],
            "numerical_to_physical_xy_columns": columns, "quantities": quantities,
            "physical_caps_relaxed": False, "authored_profile_changed": False}

    async def _configure_runtime_arm_motion(
        self, solver_profile: str, configuration: MotionConfiguration,
    ) -> SolverOk[None] | SolverErr[SolverSessionError]:
        if self._solver_session is None:
            raise PluginContractError("Mission arm solver session is unavailable")
        # Changing held coordinates can retire the native planner. A subsequent
        # configure_motion may prepare and warm it again while sessions are live.
        return await self._run_retained_thread(
            "curobo-runtime-motion-configuration",
            self._solver_session.configure_motion,
            solver_profile,
            configuration,
        )

    async def _configure_planar_derivative_configuration(
        self, solver_profile: str, configuration: MotionConfiguration,
        joint_names: tuple[str, ...], carrier_joint_ids: tuple[str, ...],
        anchor: tuple[float, float, float] | None,
    ) -> dict[str, object]:
        local, evidence = self._project_planar_derivative_configuration(
            configuration, joint_names, carrier_joint_ids, anchor,
        )
        if anchor is not None:
            if self._solver_session is None:
                raise PluginContractError("Mission arm solver session is unavailable")
            applied = await self._configure_runtime_arm_motion(solver_profile, local)
            if isinstance(applied, SolverErr):
                raise PluginContractError(f"projected derivative configuration rejected: {applied.error.message}")
        return evidence

    @staticmethod
    def _validate_planar_physical_derivatives(
        trajectory: JointTrajectory,
        configuration: MotionConfiguration,
        carrier_joint_ids: tuple[str, ...],
        anchor: tuple[float, float, float] | None,
    ) -> dict[str, object]:
        """Check returned physical XY derivatives before any control submission."""
        if anchor is None:
            return {"rebased": False}
        xy = carrier_joint_ids[:2]
        if len(carrier_joint_ids) != 3 or trajectory.joint_names[:3] != carrier_joint_ids:
            raise PluginContractError("physical derivative validation lost its carrier prefix")
        checked: dict[str, dict[str, object]] = {}
        for quantity in ("velocity", "acceleration", "jerk"):
            caps = getattr(configuration, quantity + "_limits")
            if not caps:
                checked[quantity] = {"explicit_caps": False}
                continue
            rows = getattr(trajectory, quantity)
            if rows is None:
                raise PluginContractError("rebased trajectory omitted capped physical " + quantity)
            maxima = dict.fromkeys(xy, 0.0)
            for row in rows:
                for index, name in enumerate(xy):
                    maximum = abs(row[index])
                    if maximum > caps[name]:
                        raise PluginContractError("restored physical " + quantity + " cap exceeded: " + name)
                    maxima[name] = max(maxima[name], maximum)
            checked[quantity] = {"explicit_caps": True, "maximum_physical_xy": maxima,
                                 "within_original_physical_caps": True}
        return {"rebased": True, "quantities": checked}

    @classmethod
    def _restore_planar_base_trajectory(
        cls,
        trajectory: JointTrajectory,
        anchor: tuple[float, float, float],
    ) -> JointTrajectory:
        """Restore every solver output column to the physical control frame."""

        return JointTrajectory(
            frame_id=trajectory.frame_id,
            joint_names=trajectory.joint_names,
            position=tuple(cls._curobo_planar_base_to_physical(row, anchor) for row in trajectory.position),
            velocity=(
                None
                if trajectory.velocity is None
                else tuple(
                    cls._curobo_planar_base_derivative_to_physical(row, anchor[2]) for row in trajectory.velocity
                )
            ),
            acceleration=(
                None
                if trajectory.acceleration is None
                else tuple(
                    cls._curobo_planar_base_derivative_to_physical(row, anchor[2]) for row in trajectory.acceleration
                )
            ),
            jerk=(
                None
                if trajectory.jerk is None
                else tuple(cls._curobo_planar_base_derivative_to_physical(row, anchor[2]) for row in trajectory.jerk)
            ),
            dt=trajectory.dt,
        )

    @staticmethod
    def _captured_arm_joint_state(
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        source: RobotAlignmentSource,
        projection: CuroboCaptureProjection,
    ) -> JointState:
        return MissionPlugin._captured_joint_state(
            planning,
            target,
            source.joint_ids,
            projection.robot_root.frame_id,
        )

    @staticmethod
    def _validate_tree_holds(planning: PlanningCaptureView, entity_id: str, locks: tuple[str, ...]) -> None:
        articulations = tuple(item for item in planning.scene_catalog.articulations if item.entity_id == entity_id)
        if len(articulations) != 1:
            raise PluginContractError("tree planning requires one captured robot articulation")
        articulation = articulations[0]
        coupled_joint_ids = {
            joint_id
            for closure in planning.scene_catalog.point_closures
            if closure.entity_id == entity_id
            for joint_id in closure.coupled_joint_ids
        }
        required = {joint.authored_name for joint in articulation.joints if joint.joint_id in coupled_joint_ids}
        if not required <= set(locks):
            raise PluginContractError(
                "tree-only planning requires captured locks for all closed-loop joints: "
                + ", ".join(sorted(required - set(locks)))
            )

    @staticmethod
    def _captured_hold_bounds(
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        held_joints: tuple[str, ...],
        excluded_joints: tuple[str, ...],
    ) -> dict[str, tuple[float | None, float | None]]:
        """Read physical hold bounds without changing the public capture."""
        return MissionPlugin._catalog_hold_bounds(planning.scene_catalog, target, held_joints, excluded_joints)

    @staticmethod
    def _catalog_hold_bounds(
        catalog: SceneCatalogSnapshot,
        target: _MissionTargetState,
        held_joints: tuple[str, ...],
        excluded_joints: tuple[str, ...],
    ) -> dict[str, tuple[float | None, float | None]]:
        articulations = tuple(
            item for item in catalog.articulations if item.entity_id == target.entity_id
        )
        if len(articulations) != 1:
            raise PluginContractError("captured hold correction requires one exact articulation")
        joints = articulations[0].joints
        by_name = {joint.authored_name: joint for joint in joints}
        if len(by_name) != len(joints):
            raise PluginContractError("captured hold correction joint names are ambiguous")
        bounds = {}
        for name in held_joints:
            if name in excluded_joints:
                continue
            joint = by_name.get(name)
            if joint is None or joint.position_unit not in {"m", "rad"}:
                raise PluginContractError("captured hold correction requires exact SI joint bounds")
            try:
                bounds[name] = (joint.lower, joint.upper)
            except AttributeError as error:
                raise PluginContractError("captured hold correction omitted physical bound fields") from error
        return bounds

    @classmethod
    def _bounded_direct_joint_endpoint(
        cls,
        catalog: SceneCatalogSnapshot,
        target: _MissionTargetState,
        motion: JointMotion,
        start: tuple[float, ...],
        *,
        preserve_exact_holds: bool = False,
    ) -> tuple[tuple[float, ...], ResolvedJointPolicy, tuple[CapturedHoldCorrection, ...]]:
        """Bound future omitted holds while retaining the exact measured first frame."""
        from .task.motions.joint_policy import resolve_joint_motion

        rows, policy = resolve_joint_motion(motion, target.joint_ids, start)
        if preserve_exact_holds:
            # Release admission owns exact measured/request/reference segments.
            # Keep its existing physical admission and SDK checks; this generic
            # omitted-hold projection must not rewrite that separate contract.
            return rows[0], policy, ()
        bounds = cls._direct_joint_catalog_bounds(catalog, target, target.joint_ids)
        try:
            projected, corrections = project_captured_holds(
                dict(zip(target.joint_ids, start, strict=True)), bounds, tuple(policy.held_positions),
            )
        except ValueError as error:
            raise PluginContractError(f"captured hold numerical correction rejected: {error}") from error
        endpoint = tuple(projected[name] if name in policy.held_positions else value
                         for name, value in zip(target.joint_ids, rows[0], strict=True))
        cls._require_direct_joint_bounds(dict(zip(target.joint_ids, endpoint, strict=True)), bounds)
        return endpoint, policy, corrections

    @classmethod
    def _direct_joint_catalog_bounds(
        cls, catalog: SceneCatalogSnapshot, target: _MissionTargetState, names: tuple[str, ...],
    ) -> dict[str, tuple[float | None, float | None]]:
        bounds = cls._catalog_hold_bounds(catalog, target, names, ())
        joints = next(item for item in catalog.articulations if item.entity_id == target.entity_id).joints
        catalog_units = {joint.authored_name: joint.position_unit for joint in joints}
        target_units = dict(zip(target.joint_ids, target.position_units, strict=True))
        if any(catalog_units[name] != target_units[name] for name in names):
            raise PluginContractError("direct joint command units differ from exact physical catalog")
        for name, (lower, upper) in bounds.items():
            if (any(bound is not None and (isinstance(bound, bool) or not isinstance(bound, (int, float))
                                          or not math.isfinite(bound)) for bound in (lower, upper))
                    or (lower is not None and upper is not None and lower > upper)):
                raise PluginContractError(f"direct joint command requires valid physical bounds: {name}")
        return bounds

    @staticmethod
    def _require_direct_joint_bounds(
        values: Mapping[str, float], bounds: Mapping[str, tuple[float | None, float | None]],
    ) -> None:
        for name, value in values.items():
            lower, upper = bounds[name]
            if (lower is not None and value < lower) or (upper is not None and value > upper):
                raise PluginContractError(f"direct joint target exceeds physical bounds: {name}")

    @staticmethod
    def _direct_joint_command_diagnostic(
        target: _MissionTargetState,
        path: tuple[tuple[float, ...], ...],
        policy: ResolvedJointPolicy,
        corrections: tuple[CapturedHoldCorrection, ...],
        *,
        capture_id: str | None = None,
        generation: int | None = None,
        sim_tick: int | None = None,
    ) -> dict[str, object]:
        """Keep bounded pre-submission evidence even if the SDK rejects control."""
        if len(path) != 2:
            raise PluginContractError("direct joint command diagnostic requires its exact two-frame path")
        return {
            "capture_id": capture_id, "generation": generation, "sim_tick": sim_tick,
            "axes": target.joint_ids, "position_units": target.position_units, "path": path,
            "held_joints": tuple(policy.held_positions), "free_joints": policy.free_joints,
            "target_joints": tuple(policy.targets), "corrections": tuple(asdict(item) for item in corrections),
            "physical_state_changed": False,
        }

    @classmethod
    def _project_captured_hold_positions(
        cls,
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        positions: Mapping[str, float],
        held_joints: tuple[str, ...],
        carrier_joint_ids: tuple[str, ...],
        *,
        rejection_event: Callable[[str, dict[str, object]], object] | None = None,
    ) -> tuple[dict[str, float], tuple[CapturedHoldCorrection, ...]]:
        try:
            return project_captured_holds(
                positions,
                cls._captured_hold_bounds(planning, target, held_joints, carrier_joint_ids),
                held_joints,
                excluded_joints=carrier_joint_ids,
            )
        except _CapturedHoldBudgetExceeded as error:
            diagnostic = cls._captured_hold_rejection_diagnostic(
                planning, target, positions, held_joints, carrier_joint_ids, error,
            )
            if rejection_event is not None:
                try:
                    rejection_event("mission.captured_hold.rejected", diagnostic)
                except Exception as publication_error:
                    diagnostic["event_publication_error"] = {
                        "type": type(publication_error).__name__, "message": str(publication_error),
                    }
                    error.add_note(f"captured hold rejection event could not be published: {publication_error}")
            logging.getLogger(__name__).warning(
                "Mission captured hold rejection %s", json.dumps(diagnostic, separators=(",", ":")),
            )
            summary = {key: value for key, value in diagnostic.items()
                       if key not in {"captured_physical_axes", "projection_input_positions"}}
            raise PluginContractError(
                f"captured hold numerical correction rejected: {error}; "
                f"capture_rejection={json.dumps(summary, separators=(',', ':'))}",
            ) from error
        except ValueError as error:
            raise PluginContractError(f"captured hold numerical correction rejected: {error}") from error

    @staticmethod
    def _captured_hold_rejection_diagnostic(
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        positions: Mapping[str, float],
        held_joints: tuple[str, ...],
        excluded_joints: tuple[str, ...],
        error: _CapturedHoldBudgetExceeded,
    ) -> dict[str, object]:
        """Use this failed call's capture only; never query a replacement state."""
        rejection = error.rejection
        capture_id = getattr(planning, "capture_id", None)
        generation = getattr(planning, "generation", None)
        sim_tick = getattr(getattr(planning, "publication", None), "sim_tick", None)
        diagnostic: dict[str, object] = {
            "schema_version": "fastsim-mission-captured-hold-rejection/1",
            "capture_id": capture_id, "generation": generation, "sim_tick": sim_tick,
            "entity_id": target.entity_id, "group": getattr(target, "group", None),
            "capture_context_complete": all(value is not None for value in (capture_id, generation, sim_tick)),
            "rejection": {
                "joint_id": rejection.joint_id, "original_position": rejection.original_position,
                "boundary_position": rejection.corrected_position, "delta_si": rejection.delta_si,
                "budget_si": rejection.budget_si, "lower": rejection.lower, "upper": rejection.upper,
                "projection_role": "held", "projection_excluded": False,
                "physical_actuation_role": "unclassified",
            },
            "physical_state_changed": False,
        }
        diagnostic["captured_physical_axes"] = ()
        try:
            catalog = next(item for item in planning.scene_catalog.articulations if item.entity_id == target.entity_id)
            by_id = {joint.joint_id: joint for joint in catalog.joints}
            state = next(item for item in planning.scene_state.articulation_states
                         if item.entity_id == target.entity_id)
            diagnostic["captured_physical_axes"] = tuple({
                "joint_id": name, "name": by_id[name].authored_name, "position": value, "position_unit": unit,
                "projection_role": ("excluded_carrier" if by_id[name].authored_name in excluded_joints else
                                    "held" if by_id[name].authored_name in held_joints else "not_projected"),
            } for name, value, unit in zip(state.joint_ids, state.positions, state.position_units, strict=True))
        except (AttributeError, KeyError, StopIteration, TypeError, ValueError) as diagnostic_error:
            # Supplemental metadata must never replace the original budget rejection.
            diagnostic["capture_axes_error"] = {
                "type": type(diagnostic_error).__name__, "message": str(diagnostic_error),
            }
        diagnostic["projection_input_positions"] = dict(positions)
        return diagnostic

    @classmethod
    def _numerical_captured_hold_state(
        cls,
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        state: JointState,
        held_joints: tuple[str, ...],
        carrier_joint_ids: tuple[str, ...],
    ) -> tuple[JointState, tuple[CapturedHoldCorrection, ...]]:
        """Derive a bounded numerical copy; active and carrier axes stay measured."""
        # Reduced legacy FK layouts can omit physical joints already baked into
        # their captured lock overlay. Those holds retain their separate evidence.
        state_holds = tuple(name for name in held_joints if name in state.joint_names)
        positions, corrections = cls._project_captured_hold_positions(
            planning,
            target,
            dict(zip(state.joint_names, state.position, strict=True)),
            state_holds,
            carrier_joint_ids,
        )
        if not corrections:
            return state, ()
        return replace(state, position=tuple(positions[name] for name in state.joint_names)), corrections

    @staticmethod
    def _bind_curobo_numerical_hold_alignment(
        projection: CuroboCaptureProjection,
        captured_start: JointState,
        numerical_start: JointState,
        corrections: tuple[CapturedHoldCorrection, ...],
    ) -> CuroboCaptureProjection:
        """Bind a derived comparison view while retaining measured world geometry."""
        if not corrections or numerical_start == captured_start:
            return projection
        alignment = projection.planning_alignment
        captured_digest = solver_joint_state_sha256(
            captured_start.robot_id, captured_start.joint_names, captured_start.position,
        )
        if alignment.joint_state_sha256 != captured_digest:
            raise PluginContractError("captured hold correction differs from the alignment source state")
        return replace(
            projection,
            projected_alignment=replace(
                alignment,
                joint_state_sha256=solver_joint_state_sha256(
                    numerical_start.robot_id, numerical_start.joint_names, numerical_start.position,
                ),
            ),
        )

    def _publish_captured_hold_roundoff(
        self,
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        physical_start: JointState,
        captured_start: JointState,
        numerical_start: JointState,
        corrections: tuple[CapturedHoldCorrection, ...],
        *,
        solver_profile: str,
        ordinal: int,
        backend: str,
        locked_evidence: _LockedJointCaptureEvidence | None = None,
    ) -> None:
        if not corrections:
            return
        self._publish("mission.captured_hold.roundoff", {
            "schema_version": "fastsim-mission-captured-hold-roundoff/1",
            "capture_id": planning.capture_id,
            "generation": planning.generation,
            "sim_tick": planning.publication.sim_tick,
            "entity_id": target.entity_id,
            "solver_profile": solver_profile,
            "ordinal": ordinal,
            "backend": backend,
            "physical_state_changed": False,
            "captured_joint_state_sha256": solver_joint_state_sha256(
                physical_start.robot_id, physical_start.joint_names, physical_start.position,
            ),
            "uncorrected_solver_joint_state_sha256": solver_joint_state_sha256(
                captured_start.robot_id, captured_start.joint_names, captured_start.position,
            ),
            "numerical_joint_state_sha256": solver_joint_state_sha256(
                numerical_start.robot_id, numerical_start.joint_names, numerical_start.position,
            ),
            "captured_locked_state_sha256": (
                None if locked_evidence is None else locked_evidence.state_sha256
            ),
            "numerical_locked_state_sha256": (
                None if locked_evidence is None else _sha256_json({
                    "joint_ids": locked_evidence.joint_ids,
                    "positions": locked_evidence.overlay_positions,
                    "velocities": locked_evidence.velocities,
                    "position_units": locked_evidence.position_units,
                })
            ),
            "corrections": tuple(asdict(item) for item in corrections),
        })

    @staticmethod
    def _captured_joint_state(
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        joint_ids: tuple[str, ...],
        frame_id: FrameId,
    ) -> JointState:
        if target.descriptor not in planning.targets:
            raise PluginContractError("public planning capture target catalog differs from Mission preflight")
        articulations = tuple(
            item for item in planning.scene_catalog.articulations if item.entity_id == target.entity_id
        )
        states = tuple(item for item in planning.scene_state.articulation_states if item.entity_id == target.entity_id)
        if len(articulations) != 1 or len(states) != 1:
            raise PluginContractError("public planning capture omitted an exact arm articulation")
        joint_by_name = {joint.authored_name: joint for joint in articulations[0].joints}
        if len(joint_by_name) != len(articulations[0].joints) or not set(joint_ids) <= set(joint_by_name):
            raise PluginContractError("public planning capture arm joint names are ambiguous or incomplete")
        state = states[0]
        if not (
            len(state.joint_ids)
            == len(state.positions)
            == len(state.velocities)
            == len(state.position_units)
            == len(set(state.joint_ids))
        ):
            raise PluginContractError("public planning capture arm joint state is ambiguous or incomplete")
        positions = dict(zip(state.joint_ids, state.positions, strict=True))
        velocities = dict(zip(state.joint_ids, state.velocities, strict=True))
        units = dict(zip(state.joint_ids, state.position_units, strict=True))
        canonical_ids = tuple(joint_by_name[name].joint_id for name in joint_ids)
        if not set(canonical_ids) <= set(positions):
            raise PluginContractError("public planning capture arm state does not close the solver joint layout")
        captured_units = tuple(units[joint_id] for joint_id in canonical_ids)
        if captured_units != tuple(joint_by_name[name].position_unit for name in joint_ids):
            raise PluginContractError("public planning capture joint units differ from its catalog")
        admitted_units = dict(zip(target.joint_ids, target.position_units, strict=True))
        if any(
            unit not in {"m", "rad"} or (name in admitted_units and admitted_units[name] != unit)
            for name, unit in zip(joint_ids, captured_units, strict=True)
        ):
            raise PluginContractError("public planning capture joint units differ from the control grant")
        return JointState(
            robot_id=target.entity_id,
            frame_id=frame_id,
            joint_names=joint_ids,
            position=tuple(positions[joint_id] for joint_id in canonical_ids),
            velocity=tuple(velocities[joint_id] for joint_id in canonical_ids),
            revision=planning.scene_state.sequence,
        )

    @staticmethod
    def _planned_carrier_stationary_evidence(
        state: JointState,
        target: _MissionTargetState,
        planned_carrier_joint_ids: tuple[str, ...],
        *,
        phase: str,
        carrier_history: CarrierSceneHistory | None = None,
        planning: PlanningCaptureView | None = None,
    ) -> _PlannedCarrierStationaryEvidence:
        if (
            len(planned_carrier_joint_ids) != 3
            or state.joint_names[:3] != planned_carrier_joint_ids
            or target.joint_ids[:3] != planned_carrier_joint_ids
            or target.position_units[:3] != ("m", "m", "rad")
        ):
            raise PluginContractError(
                "Mission planned-carrier stationary gate lost its exact ordered (x, y, yaw) SI prefix"
            )
        if state.velocity is None:
            raise PluginContractError(f"Mission planned-carrier {phase} capture omitted physical joint velocity")
        velocities = tuple(state.velocity[:3])
        if len(velocities) != 3 or any(not math.isfinite(value) for value in velocities):
            raise PluginContractError(f"Mission planned-carrier {phase} capture has non-finite or incomplete velocity")
        outlier_joint_ids = tuple(
            joint_id
            for joint_id, velocity in zip(planned_carrier_joint_ids, velocities, strict=True)
            if abs(velocity) > _CUROBO_PLANNED_CARRIER_STATIONARY_VELOCITY_ABS_TOL_SI
        )
        measured = None
        if carrier_history is not None:
            carrier_history.check()
        if outlier_joint_ids and carrier_history is not None and planning is not None:
            captured_sample = carrier_history.sample(planning.scene_catalog, planning.scene_state)
            if (carrier_history.names != planned_carrier_joint_ids
                    or captured_sample.positions != state.position[:3]):
                raise PluginContractError("Carrier rest evidence differs from the exact planning start")
            try:
                measured = carrier_history.evidence(planning.scene_catalog, planning.scene_state)
            except ValueError as error:
                raise _PlannedCarrierMoving(
                    f"Mission planned-carrier {phase} lacks measured rest evidence: {error}"
                ) from error
        if outlier_joint_ids and (measured is None or not measured.stationary):
            raise _PlannedCarrierMoving(
                f"Mission planned-carrier {phase} capture requires a stationary base before planning or "
                f"sealed submission: joint_ids={outlier_joint_ids!r}, velocities={velocities!r}, "
                "velocity_abs_tolerance_si_per_s="
                f"{_CUROBO_PLANNED_CARRIER_STATIONARY_VELOCITY_ABS_TOL_SI!r}"
            )
        joint_ids = planned_carrier_joint_ids
        position_units = cast(tuple[str, str, str], target.position_units[:3])
        payload = {
            "phase": phase,
            "joint_ids": joint_ids,
            "velocities": velocities,
            "position_units": position_units,
            "velocity_abs_tolerance_si_per_s": (_CUROBO_PLANNED_CARRIER_STATIONARY_VELOCITY_ABS_TOL_SI),
            "measured_rest": None if measured is None else {
                "sample_count": measured.sample_count, "elapsed_s": measured.elapsed_s,
                "maximum_gap_s": measured.maximum_gap_s, "position_spans": measured.position_spans,
                "maximum_secant_speeds": measured.maximum_secant_speeds,
                "samples_sha256": measured.samples_sha256,
                "capture_id": None if planning is None else planning.capture_id,
            },
        }
        return _PlannedCarrierStationaryEvidence(
            joint_ids=joint_ids,
            velocities=velocities,
            position_units=position_units,
            velocity_abs_tolerance_si_per_s=(_CUROBO_PLANNED_CARRIER_STATIONARY_VELOCITY_ABS_TOL_SI),
            state_sha256=_sha256_json(payload),
            measured_rest=cast(Mapping[str, object] | None, payload["measured_rest"]),
        )

    def _captured_pose_goals(
        self,
        planning: PlanningCaptureView,
        projection: CuroboCaptureProjection,
        target: _MissionTargetState,
        motion: PoseMotion,
        candidates: tuple[PoseEntry, ...],
    ) -> tuple[EndEffectorGoal, ...]:
        base = self._captured_pose_frame(planning, projection, target, motion.ee, motion.target.pose)
        goals = tuple(base.compose(Transform(candidate.position, candidate.quaternion)) for candidate in candidates)
        goals = self._apply_pose_target_trans(planning, target, motion, goals)
        return tuple(
            EndEffectorGoal({motion.ee: SolverPose(projection.robot_root.frame_id, goal.position, goal.quaternion)})
            for goal in goals
        )

    def _captured_multi_pose_goal(
        self,
        planning: PlanningCaptureView,
        projection: CuroboCaptureProjection,
        target: _MissionTargetState,
        motion: MultiPoseMotion,
        candidates: Mapping[str, tuple[PoseEntry, ...]],
    ) -> EndEffectorGoal:
        """Resolve every tool from one capture into one simultaneous goal bundle."""
        if set(candidates) != set(motion.targets):
            raise PluginContractError("MultiPoseMotion frozen candidates must exactly match its target EEs")
        poses: dict[str, SolverPose] = {}
        for ee, pose_target in motion.targets.items():
            entries = candidates[ee]
            if len(entries) != 1:
                raise PluginContractError("MultiPoseMotion requires exactly one frozen candidate per EE")
            candidate = entries[0]
            base = self._captured_pose_frame(planning, projection, target, ee, pose_target.pose)
            roots = (base.compose(Transform(candidate.position, candidate.quaternion)),)
            goals = self._apply_pose_target_trans(planning, target, pose_target, roots)
            if len(goals) != 1:
                raise PluginContractError("MultiPoseMotion requires exactly one transformed target per EE")
            poses[ee] = SolverPose(projection.robot_root.frame_id, goals[0].position, goals[0].quaternion)
        return EndEffectorGoal(poses)

    def _captured_pose_frame(
        self,
        planning: PlanningCaptureView,
        projection: CuroboCaptureProjection,
        target: _MissionTargetState,
        arm: str,
        pose: PoseConfig,
    ) -> Transform:
        frame = pose.frame
        base = Transform()
        if frame is PoseFrame.ROBOT:
            # ``robot`` is the physical solver root captured by the alignment
            # projection, not the articulation/entity prim root.  Those frames
            # need not coincide (for example, a configured mobile-base link).
            base = projection.robot_root.pose.transform
        elif frame in {PoseFrame.OBJECT, PoseFrame.OBJECT_LINK}:
            object_alias = pose.object
            assert object_alias is not None
            entity_id = self._pose_entity_ids.get(object_alias)
            if entity_id is None:
                raise PluginContractError(
                    f"Mission pose object {object_alias!r} has no frozen Scenario entity identity"
                )
            if frame is PoseFrame.OBJECT:
                object_states = tuple(
                    item for item in planning.scene_state.entity_states if item.entity_id == entity_id
                )
                if len(object_states) != 1:
                    raise PluginContractError(
                        f"public planning capture omitted unique pose state for object {object_alias!r}"
                    )
                base = self._captured_world_transform(object_states[0].pose, projection)
            else:
                assert pose.link is not None
                links = tuple(
                    item
                    for item in planning.scene_catalog.links
                    if item.entity_id == entity_id and item.authored_name == pose.link
                )
                if len(links) != 1:
                    raise PluginContractError(
                        f"public planning capture omitted unique link {pose.link!r} for object {object_alias!r}"
                    )
                link_states = tuple(
                    item for item in planning.scene_state.link_states if item.link_id == links[0].link_id
                )
                if len(link_states) != 1:
                    raise PluginContractError(
                        f"public planning capture omitted live link pose {pose.link!r} for object {object_alias!r}"
                    )
                base = self._captured_world_transform(link_states[0].pose, projection)
        elif frame is PoseFrame.EE:
            ee_frames = tuple(
                item
                for item in planning.frame_catalog.frames
                if item.owner_entity_id == target.entity_id and item.kind is FrameKind.EE
            )
            selected = tuple(item for item in ee_frames if item.name == arm)
            if len(selected) != 1:
                raise PluginContractError(f"public planning capture cannot select one EE frame for arm {arm!r}")
            transforms = tuple(
                item
                for item in planning.frame_transforms
                if item.target_frame == projection.robot_root.frame_id.value
                and item.source_frame == selected[0].frame_id
            )
            if len(transforms) != 1:
                raise PluginContractError(f"public planning capture omitted the live EE transform for arm {arm!r}")
            base = self._captured_world_transform(transforms[0].target_T_source, projection)
        elif frame is not PoseFrame.WORLD:
            raise PluginContractError(f"Mission PoseMotion uses unsupported frame {frame.value!r}")

        return base

    def _captured_axis_hold(
        self,
        planning: PlanningCaptureView,
        projection: CuroboCaptureProjection,
        target: _MissionTargetState,
        motion: PoseMotion | JointMotion,
    ) -> ToolAxisHold | None:
        hold = motion.hold_axis
        if hold is None:
            return None
        reference = self._captured_pose_frame(
            planning,
            projection,
            target,
            hold.ee,
            hold.pose_reference(),
        )
        ee_pose = replace(hold.pose_reference(), frame=PoseFrame.EE, object=None, link=None)
        ee = self._captured_pose_frame(planning, projection, target, hold.ee, ee_pose)
        ee_to_reference = ee.inverse().compose(reference)
        return ToolAxisHold(rotate_vector(ee_to_reference.quaternion, hold.axis), hold.tolerance_rad, ee=hold.ee)

    @staticmethod
    def _captured_world_transform(
        pose: Pose,
        projection: CuroboCaptureProjection,
    ) -> Transform:
        if pose.frame_id != projection.robot_root.frame_id.value:
            raise PluginContractError("public planning pose frame differs from the cuRobo planning world frame")
        x, y, z, w = pose.quat_xyzw
        return Transform(pose.xyz_m, (w, x, y, z))

    @staticmethod
    def _validate_profiled_arm_trajectory(
        trajectory: JointTrajectory,
        *,
        target: _MissionTargetState,
        start: JointState,
        goal: JointState | None,
        solver_profile: str,
        planned_carrier_joint_ids: tuple[str, ...] = (),
        locked_joint_ids: tuple[str, ...] = (),
        tolerance: float,
    ) -> None:
        if trajectory.frame_id != start.frame_id or trajectory.joint_names != start.joint_names:
            raise PluginContractError(
                f"Mission arm solver {solver_profile!r} returned a trajectory outside the captured arm group"
            )
        if any(
            abs(actual - expected) > tolerance
            for actual, expected in zip(trajectory.position[0], start.position, strict=True)
        ):
            raise PluginContractError(
                f"Mission arm solver {solver_profile!r} trajectory does not start at the captured joint state"
            )
        if goal is not None and any(
            abs(actual - expected) > tolerance
            for actual, expected in zip(trajectory.position[-1], goal.position, strict=True)
        ):
            raise PluginContractError(
                f"Mission arm solver {solver_profile!r} trajectory does not reach the authored joint goal"
            )
        for index, name in enumerate(trajectory.joint_names):
            if name in locked_joint_ids and any(
                abs(row[index] - start.position[index]) > tolerance for row in trajectory.position
            ):
                raise PluginContractError(
                    f"Mission arm solver {solver_profile!r} trajectory moves locked joint {name!r}"
                )
        if planned_carrier_joint_ids:
            if (
                len(planned_carrier_joint_ids) != 3
                or trajectory.joint_names[:3] != planned_carrier_joint_ids
                or target.position_units[:3] != ("m", "m", "rad")
            ):
                raise PluginContractError(
                    f"Mission arm solver {solver_profile!r} planned-carrier trajectory lost its exact "
                    "ordered (x, y, yaw) SI prefix"
                )
            yaw_values = tuple(waypoint[2] for waypoint in trajectory.position)
            try:
                validate_unwound_yaw_path(yaw_values, tolerance=tolerance)
            except ValueError as error:
                raise PluginContractError(f"Mission arm solver {solver_profile!r} planned-carrier {error}") from error

    @staticmethod
    def _planned_carrier_trajectory_sha256(
        trajectory: JointTrajectory,
        planned_carrier_joint_ids: tuple[str, ...],
    ) -> str:
        if len(planned_carrier_joint_ids) != 3 or trajectory.joint_names[:3] != planned_carrier_joint_ids:
            raise PluginContractError("Mission planned-carrier trajectory layout is invalid")
        return _sha256_json(tuple(tuple(waypoint[:3]) for waypoint in trajectory.position))

    @staticmethod
    def _validate_arm_revalidation(
        planned: PlanningCaptureView,
        validated: PlanningCaptureView,
        revalidation: PlanningRevalidationLease,
        *,
        control_session: ScopedControlSession,
        target: _MissionTargetState,
        expected_motion_entities: tuple[str, ...] | None = None,
    ) -> None:
        result = revalidation.result
        expected_identity = (
            planned.run_id,
            planned.generation,
            planned.session_id,
        )
        if (
            validated.run_id,
            validated.generation,
            validated.session_id,
        ) != expected_identity or (
            result.run_id,
            result.generation,
            result.session_id,
        ) != expected_identity:
            raise PluginContractError(
                "profiled arm revalidation crossed its capture run, generation, or session boundary"
            )
        if validated.plan_digest != planned.plan_digest or validated.plugin_instance_id != planned.plugin_instance_id:
            raise PluginContractError("profiled arm revalidation crossed its plan or plugin-instance boundary")
        if control_session.session_id != planned.session_id or control_session.run_id != planned.run_id:
            raise PluginContractError("profiled arm revalidation differs from its Mission control session")
        if result.planned_from_capture_id != planned.capture_id or (
            result.validated_at_capture_id != validated.capture_id
        ):
            raise PluginContractError("profiled arm revalidation capture identity is inconsistent")
        if result.expected_motion_entities != (expected_motion_entities or (target.entity_id,)):
            raise PluginContractError("profiled arm revalidation authorized a different motion entity")
        submission = revalidation.submission
        if submission is None or (
            submission.run_id,
            submission.generation,
            submission.session_id,
            submission.plugin_instance_id,
        ) != (*expected_identity, planned.plugin_instance_id):
            raise PluginContractError("profiled arm submission handle identity differs from revalidation")

    @staticmethod
    def _control_trajectory(
        trajectory: JointTrajectory,
        target: _MissionTargetState,
        held_positions: Mapping[str, float],
        *,
        tolerance: float = 1.0e-5,
    ) -> JointTrajectory:
        names = trajectory.joint_names
        if not set(target.joint_ids) <= set(names):
            raise PluginContractError("trajectory omits granted controller joints")
        initial = dict(zip(names, trajectory.position[0], strict=True))
        omitted = set(names) - set(target.joint_ids)
        if not omitted <= set(held_positions):
            raise PluginContractError("trajectory contains ungranted, unlocked joints")
        for row in trajectory.position:
            values = dict(zip(names, row, strict=True))
            if any(abs(values[name] - value) > tolerance for name, value in held_positions.items()):
                raise PluginContractError("planned trajectory moved a configured locked joint")
            if any(abs(values[name] - initial[name]) > tolerance for name in omitted):
                raise PluginContractError("planned trajectory moved an ungranted joint")
        indices = tuple(names.index(name) for name in target.joint_ids)

        def select(rows: tuple[tuple[float, ...], ...] | None) -> tuple[tuple[float, ...], ...] | None:
            return None if rows is None else tuple(tuple(row[i] for i in indices) for row in rows)

        positions = select(trajectory.position)
        assert positions is not None
        return replace(
            trajectory,
            joint_names=target.joint_ids,
            position=positions,
            velocity=select(trajectory.velocity),
            acceleration=select(trajectory.acceleration),
            jerk=select(trajectory.jerk),
        )

    def _arm_control_chunk(
        self,
        session: ScopedControlSession,
        revalidation: PlanningRevalidationLease,
        *,
        target: _MissionTargetState,
        trajectory: JointTrajectory,
        solver_profile: str,
        locked_evidence: _LockedJointCaptureEvidence,
        locked_handoff_evidence: _LockedJointHandoffEvidence,
        planned_carrier_c0_evidence: _PlannedCarrierStationaryEvidence | None,
        planned_carrier_c1_evidence: _PlannedCarrierStationaryEvidence | None,
        ordinal: int,
        attempt: int,
        completion: CompletionPolicy = CompletionPolicy.CONTROLLER_DONE,
    ) -> ControlChunk:
        if trajectory.joint_names != target.joint_ids:
            raise PluginContractError("sealed arm trajectory differs from the granted arm axes")
        planned_carrier_joint_ids = self._controlled_carrier_for(solver_profile, target, locked_evidence.joint_ids)
        physical_base_control_submission = "atomic_with_arm" if planned_carrier_joint_ids else "none"
        if planned_carrier_joint_ids and (
            planned_carrier_c0_evidence is None
            or planned_carrier_c1_evidence is None
            or planned_carrier_c0_evidence.joint_ids != planned_carrier_joint_ids
            or planned_carrier_c1_evidence.joint_ids != planned_carrier_joint_ids
        ):
            raise PluginContractError("sealed planned-carrier control requires stationary C0 and C1 evidence")
        interval = trajectory.dt
        if interval is None:
            raise PluginContractError("sealed arm trajectory requires an explicit solver timestep")
        minimum_interval = 1.0 / target.descriptor.max_command_rate_hz
        if interval + 1.0e-12 < minimum_interval:
            raise PluginContractError(
                f"sealed arm trajectory timestep {interval:g}s exceeds the target command-rate limit"
            )
        result = revalidation.result
        view = revalidation.validated_at
        suffix = f"{ordinal:08d}-{attempt:04d}"
        return ControlChunk(
            run_id=view.run_id,
            chunk_id=f"mission-arm-chunk-{suffix}",
            session_id=session.session_id,
            generation=view.generation,
            dependency=result.dependency,
            observation=result.validated_observation_ref,
            tracks=(
                ControlTrack(
                    track_id=f"mission-arm-track-{suffix}",
                    resource=ActuatorResource(
                        EntityId(target.entity_id),
                        ResourceGroupId(target.group),
                    ),
                    controller=ControllerId(target.controller_id),
                    command_space=CommandSpaceId(target.command_space_id),
                    frames=tuple(
                        ControlFrame(
                            index * interval,
                            target.joint_ids,
                            positions,
                            target.position_units,
                        )
                        for index, positions in enumerate(trajectory.position)
                    ),
                    interpolation=InterpolationMode.LINEAR,
                ),
            ),
            execution=ChunkExecutionPolicy(
                completion=completion,
                idle=IdlePolicy(
                    IdlePolicyKind.PAUSE_AT_BOUNDARY
                    if self._planning_pause is not None else IdlePolicyKind.HOLD
                ),
            ),
            provenance=ControlProvenance(
                producer=PLUGIN_ID,
                producer_version=PLUGIN_VERSION,
                trace_id=f"mission-arm-{suffix}",
                details={
                    "fastsim.mission_schema": "fastsim-mission-arm-control/2",
                    "fastsim.planning_dependency": revalidation.provenance_details,
                    "solver_profile": solver_profile,
                    "trajectory_sha256": _sha256_json(trajectory.position),
                    "locked_joint_state_sha256": locked_evidence.state_sha256,
                    "locked_joint_handoff_evidence_sha256": (locked_handoff_evidence.evidence_sha256),
                    "locked_joint_handoff_projection_horizon_s": (locked_handoff_evidence.projection_horizon_s),
                    "locked_joint_handoff_maximum_projected_position_envelope_si": (
                        locked_handoff_evidence.maximum_projected_position_envelope_si
                    ),
                    "frozen_carrier_state_sha256": locked_evidence.carrier_state_sha256,
                    "planned_carrier_joint_ids": planned_carrier_joint_ids,
                    "planned_carrier_trajectory_sha256": (
                        self._planned_carrier_trajectory_sha256(
                            trajectory,
                            planned_carrier_joint_ids,
                        )
                        if planned_carrier_joint_ids
                        else None
                    ),
                    "planned_carrier_start_state_sha256": (
                        _sha256_json(tuple(trajectory.position[0][:3])) if planned_carrier_joint_ids else None
                    ),
                    "planned_carrier_final_state_sha256": (
                        _sha256_json(tuple(trajectory.position[-1][:3])) if planned_carrier_joint_ids else None
                    ),
                    "planned_carrier_stationary_velocity_abs_tolerance_si_per_s": (
                        planned_carrier_c0_evidence.velocity_abs_tolerance_si_per_s
                        if planned_carrier_c0_evidence is not None
                        else None
                    ),
                    "planned_carrier_c0_state_sha256": (
                        planned_carrier_c0_evidence.state_sha256 if planned_carrier_c0_evidence is not None else None
                    ),
                    "planned_carrier_c1_state_sha256": (
                        planned_carrier_c1_evidence.state_sha256 if planned_carrier_c1_evidence is not None else None
                    ),
                    "physical_base_control_submission": physical_base_control_submission,
                },
            ),
        )

    async def _submit_sealed_arm_control(
        self,
        session: ScopedControlSession,
        chunk: ControlChunk,
        *,
        planning_submission: object,
        motion_name: str,
        on_admitted: Callable[[], None] | None = None,
    ) -> ChunkResult:
        submit_task = asyncio.create_task(session.submit(chunk, planning_submission=planning_submission))
        try:
            submission = await asyncio.shield(submit_task)
        except asyncio.CancelledError as cancellation:
            self._control_references.invalidate(chunk)
            repeated_cancellation: asyncio.CancelledError | None = None
            while not submit_task.done():
                try:
                    await asyncio.shield(submit_task)
                except asyncio.CancelledError as error:
                    if repeated_cancellation is None:
                        repeated_cancellation = error
                except BaseException:
                    break
            if submit_task.done() and not submit_task.cancelled():
                try:
                    retained_submission = submit_task.result()
                except BaseException as error:
                    cancellation.add_note(
                        f"sealed arm submit failed while cancellation settled: {type(error).__name__}: {error}"
                    )
                else:
                    try:
                        await self._cancel_and_drain_submission(session, retained_submission)
                    except asyncio.CancelledError as error:
                        if repeated_cancellation is None:
                            repeated_cancellation = error
                    except BaseException as error:
                        cancellation.add_note(f"sealed arm cancellation drain failed: {type(error).__name__}: {error}")
            if repeated_cancellation is not None:
                cancellation.add_note("additional cancellation while settling sealed arm submission")
            raise cancellation
        except BaseException:
            self._control_references.invalidate(chunk)
            raise
        try:
            await submission.wait_admitted_async(self._motion_timeout_s)
        except asyncio.CancelledError:
            await self._cancel_and_drain_submission(session, submission)
            raise
        except Exception as error:
            try:
                terminal = await self._drain_failed_admission(submission)
            except asyncio.CancelledError:
                await self._cancel_and_drain_submission(session, submission)
                raise
            except BaseException:
                await self._cancel_and_drain_submission(session, submission)
                raise
            if self._is_safe_freshness_retry(error, terminal):
                raise _UnappliedSealedCaptureStale(
                    "CAPTURE_STALE",
                    "arm authority rejected a stale sealed planning observation",
                ) from error
            if terminal.applied_frames != 0:
                self._control_references.record(chunk, terminal)
                await self._cancel_and_drain_submission(session, submission)
            raise PluginContractError(
                f"Mission arm authority admission failed: {type(error).__name__}: {error}"
            ) from error
        try:
            if on_admitted is not None:
                on_admitted()
            if self._planning_pause is not None:
                await self._planning_pause.execute(session.session_id, chunk.chunk_id, self._motion_timeout_s)
            result = await submission.wait_result_async(self._motion_timeout_s)
            self._control_references.record(chunk, result)
        except BaseException:
            await self._cancel_and_drain_submission(session, submission)
            raise
        if result.status is not ChunkStatus.SUCCEEDED and not self._accepts_controller_settle_timeout(result):
            await self._cancel_and_drain_submission(session, submission)
            reason = "" if result.reason_code is None else f" ({result.reason_code})"
            raise PluginContractError(
                f"Mission Motion {motion_name!r} control finished with {result.status.value}{reason}"
            )
        return result

    def _apply_arm_context_and_capture_alignment(
        self,
        solver_profile: str,
        projection: CuroboCaptureProjection,
        request: FkRequest,
    ) -> CuroboAlignmentFacts:
        session = self._solver_session
        if session is None:
            raise PluginContractError("Mission arm solver session is unavailable")
        context = ArmPlanningContext(
            revision=projection.collision_world.revision,
            collision_world=projection.collision_world,
            robot_root=projection.robot_root,
            attachments=projection.attachments,
            native_filter_root=projection.native_filter_root,
            world_filter_root=projection.world_filter_root,
        )
        applied = session.apply_arm_context(solver_profile, context)
        if isinstance(applied, SolverErr):
            raise PluginContractError(f"Mission arm context update failed: {applied.error.message}")
        facts = session.capture_arm_alignment_facts(
            solver_profile,
            request,
            projection.planning_alignment,
        )
        if isinstance(facts, SolverErr):
            raise PluginContractError(f"Mission arm alignment capture failed: {facts.error.message}")
        return facts.value

    def _plan_profiled_arm(
        self,
        solver_profile: str,
        request: JointPlanRequest | PosePlanRequest,
    ) -> MotionPlanResult:
        session = self._solver_session
        if session is None:
            raise PluginContractError("Mission arm solver session is unavailable")
        planned = (
            session.plan_to_pose(solver_profile, request)
            if isinstance(request, PosePlanRequest)
            else session.plan_to_joints(solver_profile, request)
        )
        if isinstance(planned, SolverErr):
            error = planned.error
            suffix = "" if error.backend_code is None else f" ({error.backend_code})"
            raise PluginContractError(f"Mission arm planning failed{suffix}: {error.message}")
        return planned.value

    async def _plan_captured_joint_transition(
        self, profile: str, motion: JointMotion, request: JointPlanRequest,
        physical_positions: tuple[float, ...], held_joints: frozenset[str],
        carrier_anchor: tuple[float, float, float] | None, ordinal: int, attempt: int,
        minimum_dt: float,
    ) -> MotionPlanResult:
        from .task.motions.transition import intermediate_request, plan_joint_transition, retime_transition

        settings = motion.transition
        assert settings is not None
        cancelled = threading.Event()

        def cancel() -> None:
            cancelled.set()
            self._cancel_active_solver(profile)

        def to_solver(row: tuple[float, ...]) -> tuple[float, ...]:
            return self._curobo_planar_base_to_solver(row, carrier_anchor) if carrier_anchor is not None else row

        intermediates = tuple(intermediate_request(
            request, values, to_solver=to_solver, physical_positions=physical_positions, held_joints=held_joints,
        ) for values in settings.via)
        result = await self._run_retained_thread(
            f"curobo-transition:{ordinal:08d}:{attempt:04d}",
            partial(plan_joint_transition, request, intermediates, settings,
                    solve=partial(self._plan_profiled_arm, profile), cancelled=cancelled.is_set),
            on_cancel=cancel,
        )
        if result.trajectory is not None:
            numeric = self._motion_solver(motion).motion
            assert numeric is not None
            result = replace(result, trajectory=retime_transition(
                result.trajectory, numeric.limits, minimum_dt,
            ))
        if (result.trajectory is not None and result.trajectory.dt is not None
                and result.trajectory.dt * (len(result.trajectory.position) - 1) >= self._motion_timeout_s):
            raise PluginContractError("transition trajectory leaves no completion time within motion_timeout_s")
        self._publish("mission.transition.planned", {
            "ordinal": ordinal, "attempt": attempt, "motion": motion.name,
            "solver_profile": profile, "status": result.status.value,
            "evidence": result.diagnostics.get("transition"),
        })
        return result

    @staticmethod
    def _evaluate_curobo_alignment(
        sample: AlignmentSample,
    ) -> tuple[AlignmentReport, AlignmentRenderData]:
        return evaluate_alignment(AlignmentBatch((sample,))), alignment_render_data(sample)

    async def _observe_curobo_alignment(
        self,
        solver_profile: str,
        sample: AlignmentSample,
        report: AlignmentReport,
        render: AlignmentRenderData,
    ) -> None:
        self._curobo_alignment_hook(solver_profile, sample, report, render)
        visualization = self._visualization
        if visualization is None:
            raise PluginContractError("profiled cuRobo alignment requires the public visualization service")
        if self._debug_draw:
            await self._run_retained_thread(
                f"curobo-visualization:{sample.sample_id}",
                publish_alignment_snapshot,
                visualization,
                sample,
                report,
                render,
            )
        alarm = self._curobo_alignment_alarms.setdefault(solver_profile, AlignmentAlarm())
        transition = alarm.observe(report)
        if transition is not None:
            await self._run_retained_thread(
                f"curobo-alarm:{sample.sample_id}",
                publish_alignment_transition,
                visualization,
                transition,
            )
            self._publish(
                "mission.curobo.alignment.alarm",
                {
                    "solver_profile": solver_profile,
                    "sample_id": sample.sample_id,
                    "alarm_state": alarm.state.value,
                    **transition.to_dict(),
                },
            )

    async def _clear_curobo_alignment(self, sample_id: str) -> None:
        if not self._debug_draw:
            return
        visualization = self._visualization
        if visualization is None:
            raise PluginContractError("profiled cuRobo alignment requires the public visualization service")
        result = await self._run_retained_thread(
            f"curobo-visualization-clear:{sample_id}",
            clear_alignment_snapshot,
            visualization,
            sample_id,
        )
        if result.cleared_count < 1:
            raise PluginContractError("profiled cuRobo alignment visualization cleanup removed no primitives")

    def _publish_curobo_alignment_sample(
        self,
        solver_profile: str,
        sample: AlignmentSample,
        report: AlignmentReport,
        render: AlignmentRenderData,
    ) -> None:
        event = alignment_event_payload(report)
        metrics = report.metrics
        self._publish(
            "mission.curobo.alignment.sample",
            {
                "schema_version": "fastsim-mission-curobo-alignment/1",
                "solver_profile": solver_profile,
                "sample_id": sample.sample_id,
                "world_frame_id": render.world_frame_id,
                "curobo_obstacle_content_sha256": report.curobo_obstacle_content_sha256,
                "event": event.to_dict(),
                "accepted": report.accepted,
                "model_sha256": report.model_sha256,
                "joint_layout_sha256": report.joint_layout_sha256,
                "max_root_position_error_m": metrics.max_root_position_error_m,
                "max_root_angle_error_rad": metrics.max_root_angle_error_rad,
                "max_link_position_error_m": metrics.max_link_position_error_m,
                "max_link_angle_error_rad": metrics.max_link_angle_error_rad,
                "max_sphere_center_error_m": metrics.max_sphere_center_error_m,
                "max_sphere_radius_error_m": metrics.max_sphere_radius_error_m,
                "max_obstacle_vertex_error_m": metrics.max_obstacle_vertex_error_m,
                "link_count": metrics.link_count,
                "sphere_count": metrics.sphere_count,
                "obstacle_count": metrics.obstacle_count,
                "expected_obstacle_count": len(sample.simulation.expected_obstacle_ids),
                "admitted_obstacle_count": len(sample.curobo.admitted_obstacle_ids),
                "excluded_obstacle_count": len(sample.curobo.excluded_obstacle_ids),
                "admitted_obstacle_ids": sample.curobo.admitted_obstacle_ids[:_CUROBO_EVENT_OBSTACLE_ID_SAMPLE_LIMIT],
                "excluded_obstacle_ids": sample.curobo.excluded_obstacle_ids[:_CUROBO_EVENT_OBSTACLE_ID_SAMPLE_LIMIT],
                "obstacle_id_sample_truncated": (
                    len(sample.curobo.admitted_obstacle_ids) > _CUROBO_EVENT_OBSTACLE_ID_SAMPLE_LIMIT
                    or len(sample.curobo.excluded_obstacle_ids) > _CUROBO_EVENT_OBSTACLE_ID_SAMPLE_LIMIT
                ),
                "issues": tuple(
                    {
                        "code": issue.code.value,
                        "subject_id": issue.subject_id,
                        "measured": issue.measured,
                        "limit": issue.limit,
                    }
                    for issue in report.issues[:32]
                ),
                "render_layers": tuple(
                    layer
                    for layer in (
                        (
                            {
                                "layer": "curobo_world.collision_bodies",
                                "primitive_kind": "mesh_instance",
                                "entity_count": len(sample.curobo.obstacle_meshes),
                            }
                            if sample.curobo.obstacle_meshes
                            else None
                        ),
                        (
                            {
                                "layer": "curobo_world.robot_spheres",
                                "primitive_kind": "mesh_instance",
                                "entity_count": len(sample.curobo.collision_spheres),
                            }
                            if sample.curobo.collision_spheres
                            else None
                        ),
                        (
                            {
                                "layer": "curobo_world.attached_spheres",
                                "primitive_kind": "mesh_instance",
                                "entity_count": sum(len(item.world_spheres) for item in sample.curobo.payload_spheres),
                            }
                            if any(item.world_spheres for item in sample.curobo.payload_spheres)
                            else None
                        ),
                    )
                    if layer is not None
                ),
            },
        )

    def _publish_curobo_locked_state_verified(
        self,
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        evidence: _LockedJointCaptureEvidence,
        *,
        solver_profile: str,
        ordinal: int,
        attempt: int,
    ) -> None:
        planned_carrier_joint_ids = self._controlled_carrier_for(solver_profile, target, evidence.joint_ids)
        self._publish(
            "mission.curobo.locked_state.verified",
            {
                "schema_version": "fastsim-mission-curobo-locked-state/4",
                "ordinal": ordinal,
                "attempt": attempt,
                "solver_profile": solver_profile,
                "capture_id": planning.capture_id,
                "generation": planning.generation,
                "sim_tick": planning.publication.sim_tick,
                "actor": target.actor,
                "entity_id": target.entity_id,
                "group": target.group,
                "locked_joint_source": (
                    "sim_capture_non_carrier_with_planned_carrier" if planned_carrier_joint_ids else "sim_capture"
                ),
                "locked_joint_ids": evidence.joint_ids,
                "locked_joint_count": len(evidence.joint_ids),
                "locked_joint_positions": evidence.positions,
                "locked_joint_numerical_positions": evidence.overlay_positions,
                "locked_joint_numerical_state_sha256": _sha256_json({
                    "joint_ids": evidence.joint_ids,
                    "positions": evidence.overlay_positions,
                    "velocities": evidence.velocities,
                    "position_units": evidence.position_units,
                }),
                "captured_hold_roundoff_corrections": tuple(asdict(item) for item in evidence.roundoff_corrections),
                "locked_joint_velocities": evidence.velocities,
                "locked_joint_position_units": evidence.position_units,
                "locked_joint_state_sha256": evidence.state_sha256,
                "locked_position_overlay_verified": True,
                "locked_position_model_bound": True,
                "backend_reported_velocity_semantics": "diagnostic_only",
                "non_carrier_velocity_diagnostic_abs_tolerance_si_per_s": (
                    _CUROBO_LOCKED_NON_CARRIER_VELOCITY_DIAGNOSTIC_ABS_TOL_SI
                ),
                "non_carrier_velocity_diagnostic_outlier_joint_ids": (
                    evidence.non_carrier_velocity_diagnostic_outlier_joint_ids
                ),
                "frozen_carrier_joint_ids": evidence.carrier_joint_ids,
                "frozen_carrier_position_units": evidence.carrier_position_units,
                "frozen_carrier_state_sha256": evidence.carrier_state_sha256,
                "frozen_carrier_exact_zero": bool(evidence.carrier_joint_ids)
                and all(evidence.positions[evidence.joint_ids.index(n)] == 0.0 for n in evidence.carrier_joint_ids),
                "planned_carrier_joint_ids": planned_carrier_joint_ids,
                "planned_carrier_position_units": (target.position_units[: len(planned_carrier_joint_ids)]),
                "physical_base_control_submission": ("atomic_with_arm" if planned_carrier_joint_ids else "none"),
            },
        )

    def _publish_curobo_plan_failure(
        self,
        planning: PlanningCaptureView,
        projection: CuroboCaptureProjection,
        request: JointPlanRequest | PosePlanRequest,
        plan: MotionPlanResult,
        *,
        target: _MissionTargetState,
        motion: JointMotion | PoseMotion | MultiPoseMotion,
        solver_profile: str,
        ordinal: int,
        alignment_sample_id: str,
    ) -> None:
        diagnostics, diagnostics_json_normalized = _json_safe_diagnostics(plan.diagnostics)
        world = projection.collision_world
        collision_object_ids = tuple(item.object_id for item in world.objects)
        collision_link_count = sum(len(item.links) for item in world.objects)
        collision_element_count = sum(len(link.collisions) for item in world.objects for link in item.links)
        attachments = projection.attachments
        attachment_object_ids = tuple(item.object_id for item in attachments.attachments)
        attachment_robot_links = tuple(item.robot_link for item in attachments.attachments)
        excluded_payload_entity_ids = projection.excluded_payload_entity_ids
        pose_goals: tuple[dict[str, object], ...] = ()
        pose_goal_count = 0
        pose_goal_sample_truncated = False
        pose_goals_sha256 = _sha256_json(())
        joint_goal: dict[str, object] | None = None
        if isinstance(request, PosePlanRequest):
            goal_type = "poses"
            pose_goal_count = len(request.goals)
            pose_goal_sample_truncated = pose_goal_count > _CUROBO_PLAN_FAILURE_ID_SAMPLE_LIMIT
            pose_goals_sha256 = _sha256_json(
                tuple(
                    tuple(
                        (name, pose.frame_id.value, pose.position, pose.quaternion)
                        for name, pose in sorted(item.poses.items())
                    )
                    if isinstance(item, EndEffectorGoal)
                    else (item.frame_id.value, item.position, item.quaternion)
                    for item in request.goals
                )
            )

            def pose_payload(pose: SolverPose) -> dict[str, object]:
                return {
                    "frame_id": pose.frame_id.value,
                    "position_m": pose.position,
                    "quaternion_wxyz": pose.quaternion,
                }

            pose_goals = tuple(
                {"end_effectors": {name: pose_payload(pose) for name, pose in item.poses.items()}}
                if isinstance(item, EndEffectorGoal)
                else pose_payload(item)
                for item in request.goals[:_CUROBO_PLAN_FAILURE_ID_SAMPLE_LIMIT]
            )
        else:
            goal_type = "joints"
            joint_goal = {
                "frame_id": request.goal_state.frame_id.value,
                "joint_names": request.goal_state.joint_names,
                "positions": request.goal_state.position,
            }
            if request.posture is not None:
                goal_type = "posture"
                joint_goal.update(
                    {
                        "candidate_count": len(request.posture.goals),
                        "candidate_positions": tuple(
                            candidate.position
                            for candidate in request.posture.goals[:_CUROBO_PLAN_FAILURE_ID_SAMPLE_LIMIT]
                        ),
                        "candidate_positions_sha256": _sha256_json(
                            tuple(candidate.position for candidate in request.posture.goals)
                        ),
                        "candidate_sample_truncated": len(request.posture.goals) > _CUROBO_PLAN_FAILURE_ID_SAMPLE_LIMIT,
                        "free_joints": request.posture.free_joints,
                        "held_joints": request.posture.held_joints,
                        "tolerance": request.posture.tolerance,
                    }
                )
        self._publish(
            "mission.curobo.plan.failed",
            {
                "schema_version": "fastsim-mission-curobo-plan-failure/2",
                "ordinal": ordinal,
                "motion": motion.name,
                "solver_profile": solver_profile,
                "solver_operation": ("plan_to_pose" if isinstance(request, PosePlanRequest) else "plan_to_joints"),
                "actor": target.actor,
                "entity_id": target.entity_id,
                "group": target.group,
                "capture_id": planning.capture_id,
                "generation": planning.generation,
                "sim_tick": planning.publication.sim_tick,
                "alignment_sample_id": alignment_sample_id,
                "collision_policy": self._collision_policy_evidence(request.collision_policy),
                "allow_boundary_collision": request.allow_boundary_collision,
                "start_frame_id": request.start_state.frame_id.value,
                "start_joint_names": request.start_state.joint_names,
                "start_positions": request.start_state.position,
                "goal_type": goal_type,
                "joint_goal": joint_goal,
                "pose_goals": pose_goals,
                "pose_goal_count": pose_goal_count,
                "pose_goal_sample_truncated": pose_goal_sample_truncated,
                "pose_goals_sha256": pose_goals_sha256,
                "plan_status": plan.status.value,
                "trajectory_present": plan.trajectory is not None,
                "planning_time_s": _json_safe_diagnostic_value(
                    plan.planning_time_s,
                    depth=0,
                    budget=_DiagnosticSanitizationBudget(),
                ),
                "position_error": _json_safe_diagnostic_value(
                    plan.position_error,
                    depth=0,
                    budget=_DiagnosticSanitizationBudget(),
                ),
                "rotation_error": _json_safe_diagnostic_value(
                    plan.rotation_error,
                    depth=0,
                    budget=_DiagnosticSanitizationBudget(),
                ),
                "diagnostics": diagnostics,
                "diagnostics_json_normalized": diagnostics_json_normalized,
                "collision_world": {
                    "frame_id": world.frame_id.value,
                    "revision": world.revision,
                    "object_count": len(world.objects),
                    "link_count": collision_link_count,
                    "collision_element_count": collision_element_count,
                    "object_ids": collision_object_ids[:_CUROBO_PLAN_FAILURE_ID_SAMPLE_LIMIT],
                    "object_id_sample_truncated": (len(collision_object_ids) > _CUROBO_PLAN_FAILURE_ID_SAMPLE_LIMIT),
                    "object_ids_sha256": _sha256_json(collision_object_ids),
                    "excluded_payload_entity_count": len(excluded_payload_entity_ids),
                    "excluded_payload_entity_ids": (excluded_payload_entity_ids[:_CUROBO_PLAN_FAILURE_ID_SAMPLE_LIMIT]),
                    "excluded_payload_entity_sample_truncated": (
                        len(excluded_payload_entity_ids) > _CUROBO_PLAN_FAILURE_ID_SAMPLE_LIMIT
                    ),
                    "excluded_payload_entity_ids_sha256": _sha256_json(excluded_payload_entity_ids),
                },
                "attachments": {
                    "robot_id": attachments.robot_id,
                    "revision": attachments.revision,
                    "attachment_count": len(attachments.attachments),
                    "object_ids": attachment_object_ids[:_CUROBO_PLAN_FAILURE_ID_SAMPLE_LIMIT],
                    "robot_links": attachment_robot_links[:_CUROBO_PLAN_FAILURE_ID_SAMPLE_LIMIT],
                    "attachment_sample_truncated": (
                        len(attachments.attachments) > _CUROBO_PLAN_FAILURE_ID_SAMPLE_LIMIT
                    ),
                    "attachment_state_sha256": _sha256_json(
                        tuple(
                            (
                                item.object_id,
                                item.robot_id,
                                item.robot_link,
                                item.link_from_object.position,
                                item.link_from_object.quaternion,
                            )
                            for item in attachments.attachments
                        )
                    ),
                },
            },
        )

    def _publish_curobo_capture_completed(
        self,
        evidence: MissionWorldCaptureEvidence,
        projection: CuroboCaptureProjection,
        *,
        target: _MissionTargetState,
        solver_profile: str,
        solver_joint_ids: tuple[str, ...],
        locked_evidence: _LockedJointCaptureEvidence,
        planned_carrier_start_evidence: _PlannedCarrierStationaryEvidence | None,
        ordinal: int,
        collision_policy: CollisionPolicy,
    ) -> None:
        planned_carrier_joint_ids = (
            () if planned_carrier_start_evidence is None else planned_carrier_start_evidence.joint_ids
        )
        common = {
            "ordinal": ordinal,
            "capture_id": evidence.capture_id,
            "actor": evidence.actor,
            "group": evidence.group,
            "generation": evidence.generation,
            "sim_tick": evidence.sim_tick,
            "world_revision": evidence.world_revision,
            "catalog_revision": evidence.catalog_revision,
            "geometry_revision": evidence.geometry_revision,
            "geometry_transform_revision": evidence.geometry_transform_revision,
            "geometry_transform_count": evidence.geometry_transform_count,
            "geometry_resource_reference_count": evidence.geometry_resource_reference_count,
            "geometry_resource_count": len(evidence.resources),
            "scene_state_sha256": evidence.scene_state_sha256,
            "frame_transforms_sha256": evidence.frame_transforms_sha256,
            "geometry_transforms_sha256": evidence.geometry_transforms_sha256,
        }
        self._publish("mission.capture.completed", common)
        self._publish(
            "mission.curobo.capture.completed",
            {
                **common,
                "schema_version": "fastsim-mission-curobo-capture/5",
                "solver_profile": solver_profile,
                "carrier_mode": "planned" if planned_carrier_joint_ids else "frozen",
                "physical_base_control_submission": ("atomic_with_arm" if planned_carrier_joint_ids else "none"),
                "solver_joint_ids": solver_joint_ids,
                "collision_policy": self._collision_policy_evidence(collision_policy),
                "planned_carrier_joint_ids": planned_carrier_joint_ids,
                "planned_carrier_position_units": (target.position_units[: len(planned_carrier_joint_ids)]),
                "planned_carrier_stationary_velocity_abs_tolerance_si_per_s": (
                    planned_carrier_start_evidence.velocity_abs_tolerance_si_per_s
                    if planned_carrier_start_evidence is not None
                    else None
                ),
                "planned_carrier_c0_velocities": (
                    planned_carrier_start_evidence.velocities if planned_carrier_start_evidence is not None else ()
                ),
                "planned_carrier_c0_measured_rest": (
                    planned_carrier_start_evidence.measured_rest if planned_carrier_start_evidence is not None else None
                ),
                "planned_carrier_c0_state_sha256": (
                    planned_carrier_start_evidence.state_sha256 if planned_carrier_start_evidence is not None else None
                ),
                "locked_joint_ids": locked_evidence.joint_ids,
                "locked_joint_count": len(locked_evidence.joint_ids),
                "locked_joint_positions": locked_evidence.positions,
                "locked_joint_velocities": locked_evidence.velocities,
                "locked_joint_position_units": locked_evidence.position_units,
                "locked_joint_state_sha256": locked_evidence.state_sha256,
                "locked_position_overlay_verified": True,
                "locked_position_model_bound": True,
                "backend_reported_velocity_semantics": "diagnostic_only",
                "non_carrier_velocity_diagnostic_abs_tolerance_si_per_s": (
                    _CUROBO_LOCKED_NON_CARRIER_VELOCITY_DIAGNOSTIC_ABS_TOL_SI
                ),
                "non_carrier_velocity_diagnostic_outlier_joint_ids": (
                    locked_evidence.non_carrier_velocity_diagnostic_outlier_joint_ids
                ),
                "frozen_carrier_joint_ids": locked_evidence.carrier_joint_ids,
                "frozen_carrier_position_units": locked_evidence.carrier_position_units,
                "frozen_carrier_state_sha256": locked_evidence.carrier_state_sha256,
                "frozen_carrier_exact_zero": bool(locked_evidence.carrier_joint_ids)
                and all(
                    locked_evidence.positions[locked_evidence.joint_ids.index(n)] == 0.0
                    for n in locked_evidence.carrier_joint_ids
                ),
                "world_filter_radius_m": 3.0,
                "world_filter_link": projection.world_filter_link,
                "world_filter_world_position_m": (
                    None if projection.world_filter_root is None else projection.world_filter_root.pose.position
                ),
                "world_filter_world_quaternion_wxyz": (
                    None if projection.world_filter_root is None else projection.world_filter_root.pose.quaternion
                ),
                "collision_object_count": len(projection.collision_world.objects),
                "captured_geometry_count": len(projection.geometry_evidence),
                "excluded_payload_entity_ids": projection.excluded_payload_entity_ids,
                "robot_root_world_position_m": projection.robot_root.pose.position,
                "robot_root_world_quaternion_wxyz": projection.robot_root.pose.quaternion,
            },
        )

    async def _submit_profiled_navigation_bounded(
        self,
        *,
        target: _MissionTargetState,
        motion: NavigationMotion,
        ordinal: int,
    ) -> tuple[tuple[float, ...], ControlObservationRef]:
        self._retain_logical_payload_fence(target)
        try:
            try:
                return await self._submit_profiled_navigation_fenced(target=target, motion=motion, ordinal=ordinal)
            except _NavigationEntryNeeded as failed:
                if getattr(failed, "__notes__", ()):
                    raise PluginContractError(
                        "navigation entry recovery cannot follow failed capture cleanup"
                    ) from failed
                recovery = motion.entry_recovery
                if recovery is None:
                    raise AssertionError("unconfigured navigation entry recovery") from failed
                async with asyncio.timeout(recovery.timeout_s):
                    await self._recover_navigation_entry(target, motion, ordinal, failed)
                # The preflight path is never submitted. Rebuild from measured
                # completion, including fresh payload witnesses and footprint.
                return await self._submit_profiled_navigation_fenced(
                    target=target, motion=replace(motion, entry_recovery=None), ordinal=ordinal,
                )
        finally:
            self._release_logical_payload_fence(target)

    async def _recover_navigation_entry(
        self, target: _MissionTargetState, motion: NavigationMotion, ordinal: int,
        failed: _NavigationEntryNeeded,
    ) -> None:
        from .task.motions.navigation_entry import translated_start

        recovery = motion.entry_recovery
        assert recovery is not None
        client = self._client
        if client is None:
            raise PluginContractError("navigation entry recovery requires live completion observations")
        solver = self._solver_session
        if solver is None:
            raise PluginContractError("navigation entry recovery lost its owned solver")
        start = failed.request.start
        for index, offset in enumerate(recovery.offsets):
            x, y, yaw = translated_start(start.x, start.y, start.yaw, offset)
            request = replace(failed.request, start=NavigationPose2D(start.frame_id, x, y, yaw))
            path, error = await self._run_retained_thread(
                f"navigation-entry-preflight:{ordinal:08d}:{index:04d}",
                self._plan_navigation_outcome, motion.solver_profile, failed.world, request,
                on_cancel=partial(self._cancel_active_solver, motion.solver_profile),
            )
            if error is not None:
                if isinstance(error, _NavigationPlanningFailure) and error.backend_code == "no_path":
                    self._publish("mission.navigation.entry.rejected", {
                        "ordinal": ordinal, "candidate": index, "stage": "navigation", "reason": str(error),
                    })
                    continue
                raise error
            if path is None or not path.poses or len(path.poses) > 4096:
                raise PluginContractError("navigation entry preflight returned no bounded path")
            if type(path.goal_index) is not int or not 0 <= path.goal_index < len(request.candidates):
                raise PluginContractError("navigation entry preflight returned an invalid goal")
            if any(p.frame_id != start.frame_id or not all(math.isfinite(v) for v in (p.x, p.y, p.yaw))
                   for p in path.poses):
                raise PluginContractError("navigation entry preflight returned invalid world-frame poses")
            goal = request.candidates[path.goal_index]
            for observed, expected in ((path.poses[0], request.start), (path.poses[-1], goal)):
                yaw_error = math.atan2(math.sin(observed.yaw - expected.yaw), math.cos(observed.yaw - expected.yaw))
                if (observed.frame_id != expected.frame_id
                        or math.hypot(observed.x - expected.x, observed.y - expected.y) > 1e-6
                        or abs(yaw_error) > 1e-6):
                    raise PluginContractError("navigation entry preflight path endpoints differ")
            validation = await self._run_retained_thread(
                f"navigation-entry-path:{ordinal:08d}:{index:04d}",
                solver.validate_navigation_path, motion.solver_profile,
                NavigationPathValidationRequest(costmap=failed.world.costmap, poses=path.poses,
                                                footprint=failed.world.footprint),
                on_cancel=partial(self._cancel_active_solver, motion.solver_profile),
            )
            if isinstance(validation, SolverErr):
                raise PluginContractError(f"navigation entry path validation failed: {validation.error.message}")
            checked = validation.value
            if (checked.collision or checked.outside_map or checked.map_revision != failed.world.costmap.revision):
                raise PluginContractError("navigation entry preflight path failed collision validation")
            wrapped = self._navigation_joint_positions_for_pose(target, x, y, yaw)
            positions = self._continuous_navigation_joint_positions(failed.current_positions, (wrapped,))[0]
            recovery_motion = _navigation_entry_motion(motion, dict(zip(target.joint_ids, positions, strict=True)))
            recovery_target = self._target_for_motion(recovery_motion)
            self._motion_ordinal += 1
            recovery_ordinal = self._motion_ordinal
            self._publish("mission.navigation.entry.planned", {
                "ordinal": ordinal, "recovery_ordinal": recovery_ordinal, "candidate": index,
                "offset_base_xy_m": offset, "world_pose": (x, y, yaw), "goal_index": path.goal_index,
                "preflight_capture_id": failed.world.provenance.capture_id,
            })
            try:
                result = await self._submit_profiled_arm_bounded(
                    target=recovery_target, motion=recovery_motion, ordinal=recovery_ordinal,
                )
            except _ArmPlanInfeasible as error:
                if getattr(error, "__notes__", ()):
                    raise PluginContractError(
                        "navigation entry recovery cannot retry an incomplete planning attempt"
                    ) from error
                self._publish("mission.navigation.entry.rejected", {
                    "ordinal": ordinal, "candidate": index, "stage": "withdrawal", "reason": str(error),
                })
                continue
            if result.control_observation is None:
                raise PluginContractError("navigation entry recovery omitted controller completion evidence")
            measured, evidence = await self._postprocess_captured_motion(
                client, target=recovery_target, commanded_positions=result.positions,
                control_observation=result.control_observation, motion_name=recovery_motion.name,
            )
            self._commit_target_positions(recovery_target, measured)
            self._publish("mission.navigation.entry.completed", {
                "ordinal": ordinal, "recovery_ordinal": recovery_ordinal, "candidate": index,
                "next_entry": "requires_fresh_planning", "postprocess": evidence,
                "positions_sha256": _sha256_json(measured),
            })
            return
        raise PluginContractError("navigation entry recovery exhausted its collision-planned candidates")

    async def _submit_profiled_navigation_fenced(
        self,
        *,
        target: _MissionTargetState,
        motion: NavigationMotion,
        ordinal: int,
    ) -> tuple[tuple[float, ...], ControlObservationRef]:
        planning_service = self._planning
        session = self._session
        if planning_service is None or session is None:
            raise PluginContractError("profiled navigation requires Mission-owned planning and control services")
        if motion.solver_profile is None or motion.solver_profile not in self._trajectory_profiles:
            raise PluginContractError(
                f"profiled navigation requires trajectory_limits for {motion.solver_profile!r}; "
                "provide explicit per-joint velocity, acceleration, jerk, and stationary velocity tolerances"
            )
        trajectory_profile = self._trajectory_profiles[motion.solver_profile]
        if motion.constraints is not None:
            declaration = self._motion_solver(motion)
            trajectory_profile = decode_trajectory_profiles({motion.solver_profile: declaration.trajectory_limits})[
                motion.solver_profile
            ]
        try:
            trajectory_limits = trajectory_profile.ordered_limits(target.joint_ids, target.position_units)
        except TrajectoryError as error:
            raise PluginContractError(f"Mission navigation trajectory configuration failed: {error}") from error
        retry_count = 0
        replan_count = 0
        planning_attempt = 0
        while True:
            planned_lease = await planning_service.capture(
                session_id=session.session_id,
                geometry=True,
                timeout=self._motion_timeout_s,
            )
            planned_heartbeat = asyncio.create_task(self._heartbeat_planning_lease(planned_lease))
            planned_primary: BaseException | None = None
            try:
                if not isinstance(planned_lease, PlanningGeometryBatchCaptureLease):
                    raise PluginContractError("profiled navigation requires public batch geometry capture")
                planned_view = planned_lease.view
                planned_positions = self._planning_target_positions(planned_view, target)
                from fastsim_plugin_mission.task.motions.joint_policy import resolve_joint_policy, validate_held_path

                joint_policy = resolve_joint_policy(
                    dict(zip(target.joint_ids, planned_positions, strict=True)),
                    free_joints=motion.free_joints,
                    unspecified_joints=motion.unspecified_joints,
                )
                planned_source = _PublicNavigationSource(planned_view, planned_lease)
                planned = await self._planned_navigation_positions(
                    target,
                    motion,
                    source=planned_source,
                    current_positions=planned_positions,
                    ordinal=ordinal,
                    attempt=planning_attempt,
                )
                _, joint_path = self._navigation_submission_paths(
                    target,
                    planned.path,
                    planned_positions,
                    WorldSE2(*self._world_navigation_pose(target, planned_positions)),
                )
                try:
                    trajectory_request = SE2TrajectoryRequest(
                        waypoints=joint_path,
                        limits=trajectory_limits,
                        sample_period_s=1.0 / target.descriptor.max_command_rate_hz,
                        max_duration_s=self._motion_timeout_s,
                        minimum_duration_s=self._motion_duration_s,
                        max_samples=trajectory_profile.max_samples,
                        segments=self._navigation_trajectory_segments(target, planned.path, planned_positions),
                    )
                except TrajectoryError as error:
                    raise PluginContractError(f"Mission navigation trajectory request failed: {error}") from error
                trajectory_started_ns = time.monotonic_ns()
                trajectory, trajectory_error = await self._run_retained_thread(
                    f"navigation-trajectory:{ordinal:08d}:{planning_attempt:04d}",
                    self._parameterize_navigation_outcome, trajectory_request, self._motion_duration_s,
                )
                if trajectory_error is not None:
                    raise PluginContractError(
                        f"Mission navigation trajectory failed: {trajectory_error}"
                    ) from trajectory_error
                assert trajectory is not None
                planned = replace(
                    planned,
                    trajectory=trajectory,
                    trajectory_profile=trajectory_profile,
                    trajectory_compute_ms=(time.monotonic_ns() - trajectory_started_ns) / 1_000_000.0,
                )
                validate_held_path(joint_policy, target.joint_ids, trajectory.positions)
                selected_goal = planned.request.candidates[planned.path.goal_index]
                goal_world = WorldSE2(selected_goal.x, selected_goal.y, selected_goal.yaw)
                same_plan_retries = 0
                strict_cycle_started_ns = time.monotonic_ns()
                while True:
                    try:
                        attempt = await self._submit_navigation_control_attempt(
                            planned_lease,
                            session,
                            planned=planned,
                            target=target,
                            goal_world=goal_world,
                            handoff_attempt=same_plan_retries,
                            strict_cycle_started_ns=strict_cycle_started_ns,
                        )
                    except _NavigationReplanRequired as stale:
                        self._publish(
                            "mission.navigation.replan",
                            {
                                "ordinal": ordinal,
                                "motion": motion.name,
                                "solver_profile": motion.solver_profile,
                                "attempt": planning_attempt,
                                "reason": str(stale),
                            },
                        )
                        if replan_count >= _CAPTURE_STALE_RETRY_LIMIT:
                            raise PluginContractError(
                                f"Mission navigation {motion.name!r} dependencies remained stale "
                                f"after {_CAPTURE_STALE_RETRY_LIMIT} replans: {stale}"
                            ) from stale
                        replan_count += 1
                        planning_attempt += 1
                        retry_count += 1
                        break
                    except _NavigationSamePlanRetry as stale:
                        if same_plan_retries >= _STRICT_HANDOFF_RETRY_LIMIT:
                            raise PluginContractError(
                                f"Mission navigation {motion.name!r} remained stale during strict handoff "
                                f"after {_STRICT_HANDOFF_RETRY_LIMIT} same-plan retries: {stale}"
                            ) from stale
                        same_plan_retries += 1
                        retry_count += 1
                        continue
                    revalidation = attempt.revalidation
                    result = attempt.result
                    self._publish_navigation_revalidation(
                        planned,
                        source_capture_id=attempt.source_capture_id,
                        validated_capture_id=attempt.validated_capture_id,
                        revalidation_evidence_sha256=attempt.evidence.revalidation_sha256,
                        stage="focused_revalidation",
                        disposition=revalidation.disposition.value,
                        code=revalidation.code.value,
                        message=revalidation.message,
                        retry_count=retry_count,
                        control_status=None if result is None else result.status.value,
                        strict_handoff_ms=attempt.strict_handoff_ms,
                        strict_elapsed_ms=attempt.strict_elapsed_ms,
                        focused_revalidation_ms=attempt.focused_revalidation_ms,
                        authority_admission_ms=attempt.authority_admission_ms,
                    )
                    if result is None:
                        raise AssertionError("current navigation revalidation did not submit control")
                    control_observation = self._require_controller_convergence(result, motion_name=motion.name)
                    evidence = self._capture_evidence_from_view(planned_view, target, planned_positions)
                    self._world_capture_evidence.append(evidence)
                    self._publish_planned_navigation(
                        planned,
                        source_capture_id=attempt.source_capture_id,
                        validated_capture_id=attempt.validated_capture_id,
                        evidence=attempt.evidence,
                        stage="control_admitted",
                        timings={
                            "strict_handoff_ms": attempt.strict_handoff_ms,
                            "strict_elapsed_ms": attempt.strict_elapsed_ms,
                            "focused_revalidation_ms": attempt.focused_revalidation_ms,
                            "authority_admission_ms": attempt.authority_admission_ms,
                        },
                    )
                    self._publish(
                        "mission.capture.completed",
                        {
                            "ordinal": ordinal,
                            "capture_id": evidence.capture_id,
                            "planned_capture_id": evidence.capture_id,
                            "source_capture_id": attempt.source_capture_id,
                            "validated_capture_id": attempt.validated_capture_id,
                            "submission_capture_id": attempt.validated_capture_id,
                            "admission_mode": "fastsim_sealed_planning_submission",
                            "pre_submission_revalidation_sha256": attempt.evidence.revalidation_sha256,
                            "stage": "control_admitted",
                            "actor": evidence.actor,
                            "group": evidence.group,
                            "generation": evidence.generation,
                            "sim_tick": evidence.sim_tick,
                            "world_revision": evidence.world_revision,
                            "catalog_revision": evidence.catalog_revision,
                            "geometry_revision": evidence.geometry_revision,
                            "geometry_transform_revision": evidence.geometry_transform_revision,
                            "geometry_transform_count": evidence.geometry_transform_count,
                            "geometry_resource_reference_count": evidence.geometry_resource_reference_count,
                            "geometry_resource_count": len(evidence.resources),
                            "scene_state_sha256": evidence.scene_state_sha256,
                            "frame_transforms_sha256": evidence.frame_transforms_sha256,
                            "geometry_transforms_sha256": evidence.geometry_transforms_sha256,
                        },
                    )
                    return attempt.final_positions, control_observation
            except BaseException as error:
                planned_primary = error
                raise
            finally:
                try:
                    await self._close_planning_lease(planned_heartbeat, planned_lease)
                except BaseException as cleanup_error:
                    if planned_primary is None:
                        raise
                    planned_primary.add_note(f"additional C0 planning lease cleanup failure: {cleanup_error}")

    async def _submit_navigation_control_attempt(
        self,
        submission_source: PlanningCaptureLease,
        session: ScopedControlSession,
        *,
        planned: _PlannedNavigation,
        target: _MissionTargetState,
        goal_world: WorldSE2,
        handoff_attempt: int,
        strict_cycle_started_ns: int,
    ) -> _NavigationControlAttempt:
        strict_started_ns = time.monotonic_ns()
        validated_source: PlanningRevalidationLease | None = None
        validated_heartbeat: asyncio.Task[None] | None = None
        primary: BaseException | None = None
        try:
            source_capture_id = submission_source.view.capture_id
            expected_motion_entities = tuple(sorted({
                target.entity_id,
                *(item.binding.selection.object_entity_id for item in planned.logical_payload_witnesses),
            }, key=str.encode))
            try:
                validated_source = await submission_source.revalidate(
                    expected_motion_entities=expected_motion_entities,
                    timeout=self._motion_timeout_s,
                )
            except PlanningCaptureError as error:
                if error.code == "CAPTURE_STALE":
                    self._publish_navigation_revalidation(
                        planned,
                        source_capture_id=source_capture_id,
                        validated_capture_id=None,
                        revalidation_evidence_sha256=None,
                        stage="strict_handoff",
                        disposition=NavigationWorldRevalidationDisposition.STALE.value,
                        code="capture_stale",
                        message=error.message,
                        retry_count=handoff_attempt,
                        strict_elapsed_ms=(time.monotonic_ns() - strict_cycle_started_ns) / 1_000_000.0,
                    )
                    raise _NavigationReplanRequired(error.message) from error
                raise PluginContractError(
                    f"Mission navigation strict handoff failed ({error.code}): {error.message}"
                ) from error
            strict_handoff_ms = (time.monotonic_ns() - strict_started_ns) / 1_000_000.0
            strict_elapsed_ms = (time.monotonic_ns() - strict_cycle_started_ns) / 1_000_000.0
            if not isinstance(validated_source, PlanningGeometryBatchRevalidationLease):
                raise PluginContractError("profiled navigation requires public revalidation batch geometry")
            validated_heartbeat = asyncio.create_task(self._heartbeat_planning_lease(validated_source))
            submission_handle = validated_source.submission
            if submission_handle is None:
                raise PluginContractError("profiled navigation revalidation omitted its one-shot submission handle")
            validated_view = validated_source.validated_at
            validated_capture_id = validated_view.capture_id
            try:
                self._validate_logical_payload_witnesses(
                    submission_source.view, validated_view, target,
                    planned.logical_payload_bindings, planned.logical_payload_witnesses,
                )
            except PlanningCaptureError as error:
                raise _NavigationReplanRequired(error.message) from error
            if (planned.logical_payload_witnesses
                    and validated_source.result.expected_motion_entities != expected_motion_entities):
                raise PluginContractError("logical navigation revalidation authorized different motion entities")
            self._publish_navigation_revalidation(
                planned,
                source_capture_id=source_capture_id,
                validated_capture_id=validated_capture_id,
                revalidation_evidence_sha256=None,
                stage="strict_handoff",
                disposition=NavigationWorldRevalidationDisposition.CURRENT.value,
                code=NavigationWorldRevalidationCode.CURRENT.value,
                message="FastSim planning authority issued a sealed revalidation lease",
                retry_count=handoff_attempt,
                strict_handoff_ms=strict_handoff_ms,
                strict_elapsed_ms=strict_elapsed_ms,
            )
            submission_positions = self._planning_target_positions(validated_view, target)
            source_x, source_y, source_yaw = self._world_navigation_pose(
                target,
                submission_positions,
            )
            source_base = WorldSE2(source_x, source_y, source_yaw)
            submission_navigation_path, submission_path = self._navigation_submission_paths(
                target,
                planned.path,
                submission_positions,
                source_base,
            )
            trajectory = planned.trajectory
            if trajectory is None:
                raise PluginContractError("navigation plan omitted its constrained trajectory")
            # Source joints may use another 2*pi winding, but geometry is unchanged.
            yaw_offset = 2.0 * math.pi * round((submission_positions[2] - trajectory.positions[0][2]) / (2.0 * math.pi))
            submission_path = tuple((point[0], point[1], point[2] + yaw_offset) for point in trajectory.positions)
            self._validate_navigation_physical_bounds(validated_view, target, submission_path)
            trajectory_profile = planned.trajectory_profile or self._trajectory_profiles[planned.solver_profile]
            limits = trajectory_profile.ordered_limits(
                target.joint_ids,
                target.position_units,
            )
            for point in submission_path:
                for position, limit in zip(point, limits, strict=True):
                    if (limit.min_position is not None and position < limit.min_position) or (
                        limit.max_position is not None and position > limit.max_position
                    ):
                        raise PluginContractError("navigation raw joint winding exceeds configured position limits")
            self._require_stationary_navigation_start(
                validated_view,
                target,
                planned.solver_profile,
                trajectory_profile,
            )
            submission_timeline_s = trajectory.times_s
            revalidation = NavigationWorldRevalidation(
                NavigationWorldRevalidationDisposition.CURRENT,
                NavigationWorldRevalidationCode.CURRENT,
                "planning authority confirmed unchanged dependencies; solver path and start are preserved",
            )
            focused_revalidation_ms = 0.0
            if planned.logical_payload_witnesses:
                focused_started_ns = time.monotonic_ns()
                solver_session = self._solver_session
                if solver_session is None:
                    raise PluginContractError("logical navigation path validation lost its owned solver")

                async def validate_path(request: NavigationPathValidationRequest) -> NavigationPathValidationResult:
                    result = await self._run_retained_thread(
                        f"navigation-held-path:{planned.ordinal:08d}:{planned.attempt:04d}",
                        solver_session.validate_navigation_path, planned.solver_profile, request,
                        on_cancel=partial(self._cancel_active_solver, planned.solver_profile),
                    )
                    if isinstance(result, SolverErr):
                        raise PluginContractError(f"logical navigation path validation failed: {result.error.message}")
                    return result.value

                revalidation = await self._navigation_world_builder.revalidate(
                    planned.world, submission_source.view,
                    _PublicNavigationSource(validated_view, validated_source),
                    base_world=source_base, goal_world=goal_world,
                    path=submission_navigation_path, validate_path=validate_path,
                    resource_timeout_s=self._motion_timeout_s,
                    logical_payloads=self._navigation_logical_payloads(
                        target, self._captured_logical_payload_witnesses(
                            validated_view, target, self._logical_payload_bindings(validated_view, target),
                        ),
                    ),
                )
                focused_revalidation_ms = (time.monotonic_ns() - focused_started_ns) / 1_000_000.0
                if not revalidation.is_current:
                    self._publish_navigation_revalidation(
                        planned, source_capture_id=source_capture_id, validated_capture_id=validated_capture_id,
                        revalidation_evidence_sha256=None, stage="logical_payload_handoff",
                        disposition=revalidation.disposition.value, code=revalidation.code.value,
                        message=revalidation.message, retry_count=handoff_attempt,
                        focused_revalidation_ms=focused_revalidation_ms,
                    )
                    if revalidation.disposition is NavigationWorldRevalidationDisposition.STALE:
                        raise _NavigationReplanRequired(revalidation.message)
                    raise PluginContractError(f"logical navigation payload handoff rejected: {revalidation.message}")
                self._validate_logical_payload_witnesses(
                    submission_source.view, validated_view, target,
                    planned.logical_payload_bindings, planned.logical_payload_witnesses,
                )

            result: ChunkResult | None = None
            authority_admission_ms = 0.0
            if revalidation.is_current:
                chunk = self._navigation_control_chunk(
                    session,
                    validated_source,
                    target=target,
                    path=submission_path,
                    timeline_s=submission_timeline_s,
                    ordinal=planned.ordinal,
                    planning_attempt=planned.attempt,
                    handoff_attempt=handoff_attempt,
                )
                admission_started_ns = time.monotonic_ns()
                submission = await session.submit(chunk, planning_submission=submission_handle)
                try:
                    await submission.wait_admitted_async(self._motion_timeout_s)
                except asyncio.CancelledError:
                    await self._cancel_and_drain_submission(session, submission)
                    raise
                except Exception as error:
                    terminal = await self._drain_failed_admission(submission)
                    if self._is_safe_freshness_retry(error, terminal):
                        self._publish_navigation_revalidation(
                            planned,
                            source_capture_id=source_capture_id,
                            validated_capture_id=validated_capture_id,
                            revalidation_evidence_sha256=None,
                            stage="authority_admission",
                            disposition=NavigationWorldRevalidationDisposition.STALE.value,
                            code="capture_stale",
                            message=str(error) or type(error).__name__,
                            retry_count=handoff_attempt,
                            control_status=terminal.status.value,
                            strict_handoff_ms=strict_handoff_ms,
                            strict_elapsed_ms=(time.monotonic_ns() - strict_cycle_started_ns) / 1_000_000.0,
                            focused_revalidation_ms=focused_revalidation_ms,
                            authority_admission_ms=(time.monotonic_ns() - admission_started_ns) / 1_000_000.0,
                        )
                        raise _NavigationSamePlanRetry(str(error) or type(error).__name__) from error
                    raise PluginContractError(
                        f"Mission navigation authority admission failed: {type(error).__name__}: {error}"
                    ) from error
                authority_admission_ms = (time.monotonic_ns() - admission_started_ns) / 1_000_000.0
                try:
                    result = await submission.wait_result_async(self._motion_timeout_s)
                    self._control_references.record(chunk, result)
                except BaseException:
                    await self._cancel_and_drain_submission(session, submission)
                    raise
                if result.status is not ChunkStatus.SUCCEEDED and not self._accepts_controller_settle_timeout(result):
                    reason = "" if result.reason_code is None else f" ({result.reason_code})"
                    failure = PluginContractError(
                        f"Mission Motion {planned.motion_name!r} control finished with {result.status.value}{reason}"
                    )
                    try:
                        await self._publish_navigation_control_failure(
                            session,
                            planned=planned,
                            target=target,
                            goal_world=goal_world,
                            result=result,
                            commanded_positions=submission_path[-1],
                            submission_path=submission_path,
                            submission_timeline_s=submission_timeline_s,
                            source_capture_id=source_capture_id,
                            validated_capture_id=validated_capture_id,
                            handoff_attempt=handoff_attempt,
                        )
                    except Exception as evidence_error:
                        failure.add_note(
                            "additional Mission navigation control failure evidence error: "
                            f"{type(evidence_error).__name__}: {evidence_error}"
                        )
                    raise failure
            evidence = self._navigation_submission_evidence(
                planned,
                source_capture_id=source_capture_id,
                validated_capture_id=validated_capture_id,
                authority_revalidation_digest=validated_source.result.revalidation_digest,
                validated_publication_sha256=(validated_source.result.validated_publication.publication_sha256),
                submission_handle_id=submission_handle.handle_id,
                submission_navigation_path=submission_navigation_path,
                submission_path=submission_path,
                submission_timeline_s=submission_timeline_s,
                revalidation=revalidation,
            )
            return _NavigationControlAttempt(
                result,
                revalidation,
                evidence,
                source_capture_id,
                validated_capture_id,
                submission_path[-1],
                strict_handoff_ms,
                strict_elapsed_ms,
                focused_revalidation_ms,
                authority_admission_ms,
            )
        except BaseException as error:
            primary = error
            raise
        finally:
            cleanup_failure: BaseException | None = None
            if validated_source is not None:
                assert validated_heartbeat is not None
                try:
                    await self._close_planning_lease(validated_heartbeat, validated_source)
                except BaseException as error:
                    cleanup_failure = error
            if cleanup_failure is not None:
                if primary is None:
                    raise cleanup_failure
                primary.add_note(f"additional navigation planning lease cleanup failure: {cleanup_failure}")

    async def _publish_navigation_control_failure(
        self,
        session: ScopedControlSession,
        *,
        planned: _PlannedNavigation,
        target: _MissionTargetState,
        goal_world: WorldSE2,
        result: ChunkResult,
        commanded_positions: tuple[float, ...],
        submission_path: tuple[tuple[float, ...], ...],
        submission_timeline_s: tuple[float, ...],
        source_capture_id: str,
        validated_capture_id: str,
        handoff_attempt: int,
    ) -> None:
        terminal_observation = result.final_observation
        payload: dict[str, object] = {
            "schema_version": "fastsim-mission-navigation-control-failure/1",
            "ordinal": planned.ordinal,
            "motion": planned.motion_name,
            "solver_profile": planned.solver_profile,
            "actor": target.actor,
            "entity_id": target.entity_id,
            "group": target.group,
            "planning_attempt": planned.attempt,
            "handoff_attempt": handoff_attempt,
            "source_capture_id": source_capture_id,
            "validated_capture_id": validated_capture_id,
            "chunk_id": result.chunk_id,
            "session_id": result.session_id,
            "control_status": result.status.value,
            "reason_code": result.reason_code,
            "accepted_sequence": result.accepted_sequence,
            "accepted_tick": result.accepted_tick,
            "started_tick": result.started_tick,
            "finished_tick": result.finished_tick,
            "planned_frames": result.planned_frames,
            "applied_batches": result.applied_batches,
            "applied_frames": result.applied_frames,
            "result_diagnostics": dict(result.diagnostics),
            "terminal_observation_id": (None if terminal_observation is None else terminal_observation.observation_id),
            "terminal_observation_generation": (
                None if terminal_observation is None else terminal_observation.generation
            ),
            "terminal_observation_sim_tick": (None if terminal_observation is None else terminal_observation.sim_tick),
            "joint_ids": target.joint_ids,
            "position_units": target.position_units,
            "commanded_positions": commanded_positions,
            "commanded_positions_sha256": _sha256_json(commanded_positions),
            "submission_path_sha256": _sha256_json(submission_path),
            "submission_timeline_sha256": _sha256_json(submission_timeline_s),
            "planned_path_sha256": planned.path_sha256,
            "authored_goal_world_se2": (goal_world.x_m, goal_world.y_m, goal_world.yaw_rad),
        }
        try:
            context = await session.observe(self._motion_timeout_s)
            observed = self._navigation_failure_observation_payload(
                session,
                context,
                target=target,
                result=result,
                commanded_positions=commanded_positions,
            )
        except Exception as error:
            payload.update(
                {
                    "observation_status": "unavailable",
                    "observation_error_type": type(error).__name__,
                    "observation_error": (str(error) or type(error).__name__)[:1024],
                }
            )
        else:
            payload.update(observed)
        self._publish("mission.navigation.control.failed", payload)

    @staticmethod
    def _navigation_failure_observation_payload(
        session: ScopedControlSession,
        context: ControlContext,
        *,
        target: _MissionTargetState,
        result: ChunkResult,
        commanded_positions: tuple[float, ...],
    ) -> dict[str, object]:
        if not isinstance(context, ControlContext):
            raise PluginContractError("Mission navigation failure observation is not a public ControlContext")
        if len(commanded_positions) != len(target.joint_ids):
            raise PluginContractError("Mission navigation failure target positions differ from its physical axes")
        final_observation = result.final_observation
        if final_observation is None:
            raise PluginContractError("Mission navigation failure result omitted its terminal observation")
        if context.run_id != session.run_id or context.run_id != final_observation.run_id:
            raise PluginContractError("Mission navigation failure observation belongs to a different run")
        if (
            context.generation != final_observation.generation
            or context.observation.sim_tick < final_observation.sim_tick
            or (result.finished_tick is not None and context.observation.sim_tick < result.finished_tick)
        ):
            raise PluginContractError("Mission navigation failure observation predates its terminal control result")

        velocity_units = tuple("m/s" if unit == "m" else "rad/s" for unit in target.position_units)
        observed_positions = MissionPlugin._navigation_failure_axis_values(
            context,
            target=target,
            prefix="robot.joint_position.",
            schema="robot.joint-position-axis@1",
            units=target.position_units,
        )
        observed_velocities = MissionPlugin._navigation_failure_axis_values(
            context,
            target=target,
            prefix="robot.joint_velocity.",
            schema="robot.joint-velocity-axis@1",
            units=velocity_units,
        )
        position_errors = tuple(
            observed - commanded for observed, commanded in zip(observed_positions, commanded_positions, strict=True)
        )
        absolute_position_errors = tuple(abs(error) for error in position_errors)
        absolute_velocities = tuple(abs(value) for value in observed_velocities)
        commanded_world = MissionPlugin._world_navigation_pose(target, commanded_positions)
        observed_world = MissionPlugin._world_navigation_pose(target, observed_positions)
        world_yaw_error = math.atan2(
            math.sin(observed_world[2] - commanded_world[2]),
            math.cos(observed_world[2] - commanded_world[2]),
        )
        axis_evidence = tuple(
            {
                "joint_id": joint_id,
                "commanded_position": commanded,
                "observed_position": observed,
                "position_error": error,
                "absolute_position_error": absolute_error,
                "position_unit": position_unit,
                "observed_velocity": velocity,
                "absolute_velocity": absolute_velocity,
                "velocity_unit": velocity_unit,
            }
            for (
                joint_id,
                commanded,
                observed,
                error,
                absolute_error,
                position_unit,
                velocity,
                absolute_velocity,
                velocity_unit,
            ) in zip(
                target.joint_ids,
                commanded_positions,
                observed_positions,
                position_errors,
                absolute_position_errors,
                target.position_units,
                observed_velocities,
                absolute_velocities,
                velocity_units,
                strict=True,
            )
        )
        return {
            "observation_status": "captured",
            "observation_id": context.observation_ref.observation_id,
            "observation_generation": context.generation,
            "observation_sim_tick": context.observation.sim_tick,
            "observation_sim_time_s": context.observation.sim_time_s,
            "observed_positions": observed_positions,
            "observed_velocities": observed_velocities,
            "velocity_units": velocity_units,
            "position_errors": position_errors,
            "absolute_position_errors": absolute_position_errors,
            "absolute_velocities": absolute_velocities,
            "maximum_position_error_m": max(
                (
                    error
                    for error, unit in zip(absolute_position_errors, target.position_units, strict=True)
                    if unit == "m"
                ),
                default=0.0,
            ),
            "maximum_position_error_rad": max(
                (
                    error
                    for error, unit in zip(absolute_position_errors, target.position_units, strict=True)
                    if unit == "rad"
                ),
                default=0.0,
            ),
            "maximum_velocity_m_s": max(
                (value for value, unit in zip(absolute_velocities, velocity_units, strict=True) if unit == "m/s"),
                default=0.0,
            ),
            "maximum_velocity_rad_s": max(
                (value for value, unit in zip(absolute_velocities, velocity_units, strict=True) if unit == "rad/s"),
                default=0.0,
            ),
            "commanded_world_se2": commanded_world,
            "observed_world_se2": observed_world,
            "world_position_error_m": math.hypot(
                observed_world[0] - commanded_world[0],
                observed_world[1] - commanded_world[1],
            ),
            "world_yaw_error_rad": world_yaw_error,
            "axis_evidence": axis_evidence,
            "observed_state_sha256": _sha256_json((observed_positions, observed_velocities)),
        }

    @staticmethod
    def _navigation_failure_axis_values(
        context: ControlContext,
        *,
        target: _MissionTargetState,
        prefix: str,
        schema: str,
        units: tuple[str, ...],
    ) -> tuple[float, ...]:
        values: list[float] = []
        for joint_id, unit in zip(target.joint_ids, units, strict=True):
            channel = f"{prefix}{joint_id}"
            sample = context.observation.values.get(channel)
            if sample is None:
                raise PluginContractError(
                    f"Mission navigation failure observation omitted required channel {channel!r}"
                )
            if (
                sample.key.value != channel
                or sample.entity_id != EntityId(target.entity_id)
                or sample.schema != schema
                or sample.shape != (1,)
                or sample.dtype != "float64"
                or sample.frame != "none"
                or sample.unit != unit
                or sample.freshness is not Freshness.FRESH
                or sample.age_ticks != 0
                or sample.error_code is not None
                or sample.error_message is not None
            ):
                raise PluginContractError(
                    f"Mission navigation failure observation channel {channel!r} has invalid evidence"
                )
            sample_value = sample.value
            try:
                if len(sample_value) != 1:  # type: ignore[arg-type]
                    raise PluginContractError(
                        f"Mission navigation failure observation channel {channel!r} has invalid shape"
                    )
                raw = sample_value[0]  # type: ignore[index]
            except (TypeError, IndexError) as error:
                raise PluginContractError(
                    f"Mission navigation failure observation channel {channel!r} has invalid value"
                ) from error
            if isinstance(raw, bool):
                raise PluginContractError(
                    f"Mission navigation failure observation channel {channel!r} has a non-numeric value"
                )
            try:
                value = float(raw)
            except (TypeError, ValueError, OverflowError) as error:
                raise PluginContractError(
                    f"Mission navigation failure observation channel {channel!r} has a non-numeric value"
                ) from error
            if not math.isfinite(value):
                raise PluginContractError(
                    f"Mission navigation failure observation channel {channel!r} has a non-finite value"
                )
            values.append(value)
        return tuple(values)

    @staticmethod
    async def _heartbeat_planning_lease(
        lease: PlanningCaptureLease | PlanningRevalidationLease,
    ) -> None:
        while True:
            await asyncio.sleep(0.25)
            await lease.heartbeat()

    @staticmethod
    async def _close_planning_lease(
        heartbeat: asyncio.Task[None],
        lease: PlanningCaptureLease | PlanningRevalidationLease,
    ) -> None:
        heartbeat_failure: BaseException | None = None
        heartbeat.cancel()
        try:
            await heartbeat
        except asyncio.CancelledError:
            pass
        except BaseException as error:
            heartbeat_failure = error
        try:
            await lease.close()
        except BaseException as close_error:
            if heartbeat_failure is None:
                raise
            heartbeat_failure.add_note(f"additional planning lease close failure: {close_error}")
        if heartbeat_failure is not None:
            raise heartbeat_failure

    @staticmethod
    def _planning_target_positions(
        planning: PlanningCaptureView,
        target: _MissionTargetState,
    ) -> tuple[float, ...]:
        descriptors = tuple(
            item
            for item in planning.targets
            if (item.binding_role, item.entity_id, item.resource_group)
            == (target.actor, target.entity_id, target.group)
        )
        if len(descriptors) != 1 or descriptors[0] != target.descriptor:
            raise PluginContractError("public planning capture target catalog differs from Mission preflight")
        states = tuple(item for item in planning.scene_state.articulation_states if item.entity_id == target.entity_id)
        articulations = tuple(
            item for item in planning.scene_catalog.articulations if item.entity_id == target.entity_id
        )
        if len(states) != 1 or len(articulations) != 1:
            raise PluginContractError("public planning capture omitted the navigation articulation state")
        state = states[0]
        articulation = articulations[0]
        state_index = {joint_id: index for index, joint_id in enumerate(state.joint_ids)}
        joint_by_id = {joint.joint_id: joint for joint in articulation.joints}
        authored_counts = Counter(joint.authored_name for joint in articulation.joints)
        joint_by_authored = {joint.authored_name: joint for joint in articulation.joints}
        indices: list[int] = []
        for axis, expected_unit in zip(target.joint_ids, target.position_units, strict=True):
            by_id = joint_by_id.get(axis)
            by_authored = joint_by_authored.get(axis) if authored_counts[axis] == 1 else None
            if by_id is not None and by_authored is not None and by_id.joint_id != by_authored.joint_id:
                raise PluginContractError("public planning capture navigation axis is ambiguous")
            joint = by_id if by_id is not None else by_authored
            if joint is None or joint.joint_id not in state_index:
                raise PluginContractError("public planning capture navigation axis has no live state")
            index = state_index[joint.joint_id]
            if state.position_units[index] != expected_unit:
                raise PluginContractError("public planning capture navigation units changed")
            indices.append(index)
        positions = tuple(float(state.positions[index]) for index in indices)
        if len(positions) != len(target.joint_ids) or not all(math.isfinite(value) for value in positions):
            raise PluginContractError("public planning capture navigation positions are invalid")
        return positions

    def _navigation_control_chunk(
        self,
        session: ScopedControlSession,
        revalidation: PlanningRevalidationLease,
        *,
        target: _MissionTargetState,
        path: tuple[tuple[float, ...], ...],
        timeline_s: tuple[float, ...],
        ordinal: int,
        planning_attempt: int,
        handoff_attempt: int,
    ) -> ControlChunk:
        result = revalidation.result
        view = revalidation.validated_at
        suffix = f"{ordinal:08d}-{planning_attempt:04d}-{handoff_attempt:04d}"
        return ControlChunk(
            run_id=view.run_id,
            chunk_id=f"mission-navigation-chunk-{suffix}",
            session_id=session.session_id,
            generation=view.generation,
            dependency=result.dependency,
            observation=result.validated_observation_ref,
            tracks=(
                ControlTrack(
                    track_id=f"mission-navigation-track-{suffix}",
                    resource=ActuatorResource(EntityId(target.entity_id), ResourceGroupId(target.group)),
                    controller=ControllerId(target.controller_id),
                    command_space=CommandSpaceId(target.command_space_id),
                    frames=tuple(
                        ControlFrame(frame_time, target.joint_ids, positions, target.position_units)
                        for frame_time, positions in zip(timeline_s, path, strict=True)
                    ),
                    interpolation=InterpolationMode.LINEAR,
                ),
            ),
            execution=ChunkExecutionPolicy(completion=CompletionPolicy.CONTROLLER_DONE),
            provenance=ControlProvenance(
                producer=PLUGIN_ID,
                producer_version=PLUGIN_VERSION,
                trace_id=f"mission-navigation-{suffix}",
                details={
                    "fastsim.mission_schema": "fastsim-mission-navigation-control/1",
                    "fastsim.planning_dependency": revalidation.provenance_details,
                },
            ),
        )

    async def _drain_failed_admission(self, submission: ControlSubmission) -> ChunkResult:
        try:
            return await submission.wait_result_async(self._motion_timeout_s)
        except asyncio.CancelledError:
            raise
        except BaseException as error:
            raise PluginContractError(
                f"Mission could not drain rejected navigation admission: {type(error).__name__}: {error}"
            ) from error

    @staticmethod
    def _is_safe_freshness_retry(error: BaseException, terminal: ChunkResult) -> bool:
        message = str(error).lower()
        return (
            isinstance(error, ControlValidationError)
            and (
                "observation is stale for an exact-freshness session" in message
                or "observation exceeds session freshness window" in message
            )
            and terminal.status is ChunkStatus.REJECTED
            and terminal.accepted_sequence is None
            and terminal.accepted_tick is None
            and terminal.started_tick is None
            and terminal.applied_batches == 0
            and terminal.applied_frames == 0
            and terminal.final_observation is None
        )

    async def _cancel_and_drain_submission(
        self,
        session: ScopedControlSession,
        submission: ControlSubmission,
    ) -> None:
        self._control_references.clear()

        async def drain() -> None:
            if not submission.execution.done:
                with suppress(Exception):
                    cancellation = await session.cancel(
                        submission.execution.chunk_id,
                        self._motion_timeout_s,
                    )
                    await cancellation.async_result(self._motion_timeout_s)
            with suppress(Exception):
                await submission.wait_admitted_async(self._motion_timeout_s)
            if not submission.execution.done:
                with suppress(Exception):
                    cancellation = await session.cancel(
                        submission.execution.chunk_id,
                        self._motion_timeout_s,
                    )
                    await cancellation.async_result(self._motion_timeout_s)
            with suppress(Exception):
                await submission.wait_result_async(self._motion_timeout_s)
            if not submission.execution.done:
                raise BlueprintExecutionError(
                    "CONTROL_SETTLEMENT_UNKNOWN",
                    f"control chunk {submission.execution.chunk_id!r} "
                    "did not reach a terminal state after cancellation",
                )

        drain_task = asyncio.create_task(drain())
        repeated_cancellation: asyncio.CancelledError | None = None
        while not drain_task.done():
            try:
                await asyncio.shield(drain_task)
            except asyncio.CancelledError as error:
                if repeated_cancellation is None:
                    repeated_cancellation = error
        await drain_task
        if repeated_cancellation is not None:
            raise repeated_cancellation

    @staticmethod
    def _capture_evidence_from_view(
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        positions: tuple[float, ...],
    ) -> MissionWorldCaptureEvidence:
        scene = planning.scene_state
        geometry = planning.geometry_transforms
        catalog = planning.geometry_catalog
        return MissionWorldCaptureEvidence(
            capture_id=planning.capture_id,
            actor=target.actor,
            group=target.group,
            generation=planning.generation,
            sim_tick=planning.publication.sim_tick,
            scene_sequence=scene.sequence,
            world_revision=scene.world_revision,
            catalog_revision=scene.catalog_revision,
            attachment_revision=scene.attachment_revision,
            live_joint_positions=positions,
            entity_state_count=len(scene.entity_states),
            link_state_count=len(scene.link_states),
            articulation_state_count=len(scene.articulation_states),
            attachment_count=len(scene.attachments),
            frame_transform_count=len(planning.frame_transforms),
            geometry_revision=None if catalog is None else catalog.geometry_revision,
            geometry_transform_revision=None if geometry is None else geometry.transform_revision,
            geometry_transform_count=0 if geometry is None else len(geometry.transforms),
            geometry_resource_reference_count=len(planning.geometry_resources),
            scene_state_sha256=_scene_state_sha256(scene),
            frame_transforms_sha256=_frame_transforms_sha256(planning.frame_transforms),
            geometry_transforms_sha256=(None if geometry is None else _geometry_transforms_sha256(geometry.transforms)),
            resources=(),
        )

    @staticmethod
    def _navigation_submission_evidence(
        planned: _PlannedNavigation,
        *,
        source_capture_id: str,
        validated_capture_id: str,
        authority_revalidation_digest: str,
        validated_publication_sha256: str,
        submission_handle_id: str,
        submission_navigation_path: NavigationPath,
        submission_path: tuple[tuple[float, ...], ...],
        submission_timeline_s: tuple[float, ...],
        revalidation: NavigationWorldRevalidation,
    ) -> _NavigationSubmissionEvidence:
        """Hash submission evidence once, after the freshness-critical control call."""

        path_sha256 = _sha256_json(submission_path)
        timeline_sha256 = _sha256_json(submission_timeline_s)
        timed_path_sha256 = _sha256_json_array(zip(submission_timeline_s, submission_path, strict=True))
        navigation_path_sha256 = _sha256_json(
            {
                "poses": tuple(
                    (pose.frame_id.value, pose.x, pose.y, pose.yaw) for pose in submission_navigation_path.poses
                ),
                "directions": tuple(int(direction) for direction in submission_navigation_path.directions),
                "segments": tuple(
                    (
                        segment.start.frame_id.value,
                        segment.start.x,
                        segment.start.y,
                        segment.start.yaw,
                        segment.length,
                        segment.curvature,
                        segment.rotation,
                        segment.sample_count,
                        segment.control_points,
                    )
                    for segment in submission_navigation_path.segments
                ),
            }
        )
        revalidation_sha256 = _sha256_json(
            {
                "schema_version": "fastsim-mission-navigation-revalidation-evidence/3",
                "planned_capture_id": planned.world.provenance.capture_id,
                "source_capture_id": source_capture_id,
                "validated_capture_id": validated_capture_id,
                "authority_revalidation_digest": authority_revalidation_digest,
                "validated_publication_sha256": validated_publication_sha256,
                "submission_handle_id": submission_handle_id,
                "path_sha256": path_sha256,
                "timeline_sha256": timeline_sha256,
                "timed_path_sha256": timed_path_sha256,
                "navigation_path_sha256": navigation_path_sha256,
                "path_map_revision": submission_navigation_path.map_revision,
                "footprint_revision": planned.world.footprint.revision,
                "catalog_content_sha256": planned.world.provenance.catalog_content_sha256,
                "solver_profile": planned.solver_profile,
                "disposition": revalidation.disposition.value,
                "code": revalidation.code.value,
                "geometry_id": revalidation.geometry_id,
                "entity_id": revalidation.entity_id,
            }
        )
        return _NavigationSubmissionEvidence(
            path_sha256=path_sha256,
            timeline_sha256=timeline_sha256,
            timed_path_sha256=timed_path_sha256,
            navigation_path_sha256=navigation_path_sha256,
            revalidation_sha256=revalidation_sha256,
            duration_s=submission_timeline_s[-1],
        )

    async def _run_retained_thread(
        self,
        label: str,
        function: Callable[..., _ThreadResultT],
        *args: object,
        on_cancel: Callable[[], None] | None = None,
        on_cancel_result: Callable[[_ThreadResultT], None] | None = None,
    ) -> _ThreadResultT:
        logger = logging.getLogger(__name__)
        timing_started_ns = (
            time.monotonic_ns() if label.startswith("curobo-") and logger.isEnabledFor(logging.INFO) else None
        )
        task = asyncio.create_task(
            run_one_shot_thread(
                f"fastsim-mission:{self._binding.instance}:{label}",
                function,
                *args,
            ),
            name=f"fastsim-mission:{self._binding.instance}:{label}",
        )
        retained = cast(asyncio.Task[object], task)
        self._retained_thread_tasks.add(retained)
        try:
            try:
                return await asyncio.shield(task)
            except asyncio.CancelledError as cancellation:
                if on_cancel is not None:
                    try:
                        on_cancel()
                    except BaseException as cancel_error:
                        cancellation.add_note(
                            f"additional {label} cancellation failure: {type(cancel_error).__name__}: {cancel_error}"
                        )
                await self._drain_thread_task(retained, cancellation, label=label)
                if on_cancel_result is not None and not task.cancelled():
                    try:
                        cancelled_result = task.result()
                    except BaseException:
                        pass
                    else:
                        try:
                            on_cancel_result(cancelled_result)
                        except BaseException as result_error:
                            cancellation.add_note(
                                f"additional {label} cancelled-result failure: "
                                f"{type(result_error).__name__}: {result_error}"
                            )
                raise
        finally:
            if task.done():
                self._retained_thread_tasks.discard(retained)
            if timing_started_ns is not None:
                logger.info(
                    "cuRobo stage label=%s elapsed_s=%.6f",
                    label, (time.monotonic_ns() - timing_started_ns) / 1e9,
                )

    @staticmethod
    async def _drain_thread_task(
        task: asyncio.Task[object],
        cancellation: asyncio.CancelledError,
        *,
        label: str,
    ) -> None:
        repeated_cancellations = 0
        while True:
            try:
                await asyncio.shield(task)
            except asyncio.CancelledError as repeated:
                if task.cancelled():
                    cancellation.add_note(f"{label} wrapper task was cancelled before its thread drained")
                    return
                repeated_cancellations += 1
                cancellation.add_note(
                    f"additional cancellation received while draining {label}: {type(repeated).__name__}"
                )
                continue
            except BaseException as worker_error:
                cancellation.add_note(
                    f"{label} finished during cancellation with: {type(worker_error).__name__}: {worker_error}"
                )
                return
            else:
                if repeated_cancellations:
                    cancellation.add_note(
                        f"{label} drained after {repeated_cancellations} additional cancellation request(s)"
                    )
                return

    async def _planned_navigation_positions(
        self,
        target: _MissionTargetState,
        motion: NavigationMotion,
        *,
        source: NavigationWorldSource,
        current_positions: tuple[float, ...],
        ordinal: int,
        attempt: int,
    ) -> _PlannedNavigation:
        solver_profile = motion.solver_profile
        if solver_profile is None:
            raise AssertionError("planned navigation requires a solver profile")
        start_x, start_y, start_yaw = self._world_navigation_pose(target, current_positions)
        context_revision = self._next_navigation_context_revision
        logical_bindings = self._logical_payload_bindings(source.planning, target)
        logical_witnesses = self._captured_logical_payload_witnesses(source.planning, target, logical_bindings)
        logical_payloads = self._navigation_logical_payloads(target, logical_witnesses)

        world_started_ns = time.monotonic_ns()

        def report_world_progress(phase: str, processed: int, total: int) -> None:
            self._publish(
                "mission.navigation.world.progress",
                {
                    "ordinal": ordinal,
                    "motion": motion.name,
                    "solver_profile": solver_profile,
                    "capture_id": source.planning.capture_id,
                    "attempt": attempt,
                    "phase": phase,
                    "processed": processed,
                    "total": total,
                    "elapsed_ms": (time.monotonic_ns() - world_started_ns) / 1_000_000.0,
                },
            )

        try:
            world = await self._navigation_world_builder.build(
                source,
                source.planning,
                robot_entity_id=target.entity_id,
                base_world=WorldSE2(start_x, start_y, start_yaw),
                goal_world=WorldSE2(motion.pose.x, motion.pose.y, motion.pose.yaw),
                goal_worlds=tuple(WorldSE2(p.x, p.y, p.yaw) for p in motion.goals) if motion.goalset else (),
                context_revision=context_revision,
                resource_timeout_s=self._motion_timeout_s,
                progress=report_world_progress,
                **({"logical_payloads": logical_payloads} if logical_payloads else {}),
            )
        except NavigationWorldError as error:
            location = ""
            if error.geometry_id is not None:
                location = f" for geometry {error.geometry_id!r}"
            elif error.entity_id is not None:
                location = f" for entity {error.entity_id!r}"
            raise PluginContractError(
                f"Mission navigation world build failed ({error.code.value}){location}: {error}"
            ) from error
        world_build_ms = (time.monotonic_ns() - world_started_ns) / 1_000_000.0
        self._next_navigation_context_revision = context_revision + 1
        request = NavigationPlanRequest(
            start=NavigationPose2D(world.costmap.frame_id, start_x, start_y, start_yaw),
            yaw_bounds=self._navigation_yaw_bounds(source.planning, target, current_positions, start_yaw),
            goal=NavigationPose2D(
                world.costmap.frame_id,
                motion.pose.x,
                motion.pose.y,
                motion.pose.yaw,
            ),
            footprint=world.footprint,
            goals=tuple(NavigationPose2D(world.costmap.frame_id, p.x, p.y, p.yaw) for p in motion.goals)
            if motion.goalset
            else (),
            robot_revision=context_revision,
            goal_revision=ordinal,
        )
        solver_started_ns = time.monotonic_ns()
        path, planning_error = await self._run_retained_thread(
            f"navigation-plan:{ordinal:08d}:{attempt:04d}",
            self._plan_navigation_outcome,
            solver_profile,
            world,
            request,
            on_cancel=partial(self._cancel_active_solver, solver_profile),
        )
        solver_plan_ms = (time.monotonic_ns() - solver_started_ns) / 1_000_000.0
        if planning_error is not None:
            failed_path = NavigationPath(
                poses=(),
                directions=(),
                map_revision=world.costmap.revision,
                robot_revision=request.robot_revision,
                goal_revision=request.goal_revision,
                diagnostics={
                    "failure_type": type(planning_error).__name__,
                    "failure_message": (str(planning_error) or type(planning_error).__name__)[:1024],
                },
            )
            debug_started_ns = time.monotonic_ns()
            try:
                debug = await self._run_retained_thread(
                    f"navigation-debug:{ordinal:08d}:{attempt:04d}:failed",
                    self._write_navigation_debug,
                    world,
                    failed_path,
                    request,
                    solver_profile,
                    motion.name,
                    ordinal,
                    attempt,
                )
                failed = _PlannedNavigation(
                    path=failed_path,
                    request=request,
                    world=world,
                    debug=debug,
                    waypoint_count=0,
                    path_sha256=_sha256_json_array(()),
                    solver_profile=solver_profile,
                    motion_name=motion.name,
                    ordinal=ordinal,
                    attempt=attempt,
                    world_build_ms=world_build_ms,
                    solver_plan_ms=solver_plan_ms,
                    debug_write_ms=(time.monotonic_ns() - debug_started_ns) / 1_000_000.0,
                )
                self._publish_navigation_debug(
                    failed,
                    final=False,
                    stage="planning_failed",
                )
            except BaseException as debug_error:
                planning_error.add_note(
                    f"additional Mission navigation failure-debug error: {type(debug_error).__name__}: {debug_error}"
                )
            if (motion.entry_recovery is not None and isinstance(planning_error, _NavigationPlanningFailure)
                    and planning_error.backend_code == "no_path"):
                raise _NavigationEntryNeeded(world, request, current_positions, planning_error) from planning_error
            raise planning_error
        if path is None:
            raise AssertionError("successful Mission navigation planning outcome omitted its path")
        if any(
            pose.frame_id != world.costmap.frame_id
            or not all(math.isfinite(value) for value in (pose.x, pose.y, pose.yaw))
            for pose in path.poses
        ):
            raise PluginContractError(
                f"Mission navigation solver {solver_profile!r} returned invalid world-frame poses"
            )
        if not path.poses:
            raise PluginContractError(f"Mission navigation solver {solver_profile!r} returned an empty path")
        first_pose = path.poses[0]
        if (
            math.hypot(first_pose.x - request.start.x, first_pose.y - request.start.y)
            > _NAVIGATION_PATH_START_TOLERANCE
            or abs(
                math.atan2(
                    math.sin(first_pose.yaw - request.start.yaw),
                    math.cos(first_pose.yaw - request.start.yaw),
                )
            )
            > _NAVIGATION_PATH_START_TOLERANCE
        ):
            raise PluginContractError(
                f"Mission navigation solver {solver_profile!r} path does not start at the captured pose"
            )
        if type(path.goal_index) is not int or not 0 <= path.goal_index < len(request.candidates):
            raise PluginContractError("Mission navigation solver returned an invalid goal_index")
        selected_goal = request.candidates[path.goal_index]
        final_pose = path.poses[-1]
        if (
            math.hypot(final_pose.x - selected_goal.x, final_pose.y - selected_goal.y)
            > _NAVIGATION_GOAL_POSITION_TOLERANCE_M
            or abs(
                math.atan2(
                    math.sin(final_pose.yaw - selected_goal.yaw),
                    math.cos(final_pose.yaw - selected_goal.yaw),
                )
            )
            > _NAVIGATION_GOAL_YAW_TOLERANCE_RAD
        ):
            raise PluginContractError(
                f"Mission navigation solver {solver_profile!r} path does not reach the authored goal"
            )
        wrapped_positions = tuple(
            self._navigation_joint_positions_for_pose(
                target,
                pose.x,
                pose.y,
                pose.yaw,
            )
            for pose in path.poses
        )
        positions = self._continuous_navigation_joint_positions(
            current_positions,
            wrapped_positions,
        )
        first_matches_current = (
            math.hypot(
                positions[0][0] - current_positions[0],
                positions[0][1] - current_positions[1],
            )
            <= 1.0e-6
            and abs(positions[0][2] - current_positions[2]) <= 1.0e-6
        )
        if not first_matches_current:
            raise PluginContractError(
                f"Mission navigation solver {solver_profile!r} path cannot be mapped to the captured joints"
            )
        waypoint_count = max(2, len(positions))
        if waypoint_count > 4096:
            raise PluginContractError(
                f"Mission navigation solver {solver_profile!r} requires more than 4096 control frames"
            )
        path_sha256 = _sha256_json_array(
            current_positions if index == 0 else positions[min(index, len(positions) - 1)]
            for index in range(waypoint_count)
        )
        debug_started_ns = time.monotonic_ns()
        debug = await self._run_retained_thread(
            f"navigation-debug:{ordinal:08d}:{attempt:04d}",
            self._write_navigation_debug,
            world,
            path,
            request,
            solver_profile,
            motion.name,
            ordinal,
            attempt,
        )
        debug_write_ms = (time.monotonic_ns() - debug_started_ns) / 1_000_000.0
        planned = _PlannedNavigation(
            path=path,
            request=request,
            world=world,
            debug=debug,
            waypoint_count=waypoint_count,
            path_sha256=path_sha256,
            solver_profile=solver_profile,
            motion_name=motion.name,
            ordinal=ordinal,
            attempt=attempt,
            world_build_ms=world_build_ms,
            solver_plan_ms=solver_plan_ms,
            debug_write_ms=debug_write_ms,
            logical_payload_bindings=logical_bindings,
            logical_payload_witnesses=logical_witnesses,
        )
        self._publish_navigation_debug(planned, final=False, stage="planned_attempt")
        return planned

    @staticmethod
    def _parameterize_navigation_outcome(
        request: SE2TrajectoryRequest,
        hold_duration_s: float = 0.0,
    ) -> tuple[TimedTrajectory | None, TrajectoryError | None]:
        # Expected planning failures are values inside the supervised worker.
        try:
            return parameterize_navigation(request, hold_duration_s), None
        except TrajectoryError as error:
            return None, error

    @staticmethod
    def _navigation_yaw_bounds(
        view: PlanningCaptureView,
        target: _MissionTargetState,
        current_positions: tuple[float, ...],
        start_yaw: float,
    ) -> tuple[float, float] | None:
        """Map yaw bounds using the existing physical path admission precision."""
        catalogs = tuple(item for item in view.scene_catalog.articulations if item.entity_id == target.entity_id)
        if len(catalogs) != 1 or len(current_positions) != 3 or len(target.joint_ids) != 3:
            raise PluginContractError("navigation yaw limits require one captured planar articulation")
        axis = target.joint_ids[2]
        matches = tuple(joint for joint in catalogs[0].joints
                        if joint.joint_id == axis or joint.authored_name == axis)
        if len(matches) != 1 or matches[0].position_unit != target.position_units[2]:
            raise PluginContractError("navigation yaw limits require exact joint names and units")
        joint = matches[0]
        if joint.lower is None and joint.upper is None:
            return None
        raw = current_positions[2]
        if ((joint.lower is not None and raw < joint.lower - _NAVIGATION_PATH_START_TOLERANCE)
                or (joint.upper is not None and raw > joint.upper + _NAVIGATION_PATH_START_TOLERANCE)):
            raise PluginContractError(
                f"navigation raw joint {axis!r} position {raw:g} exceeds captured physical "
                f"bounds [{joint.lower}, {joint.upper}]"
            )
        # The physical path check already admits this measured start precision.
        # Include only an admitted actual start, not an arbitrary global margin;
        # leave the catalog and subsequent physical path validation unchanged.
        # Subtract raw first so an exact endpoint maps to start_yaw without
        # cancelling a large winding offset and losing an otherwise legal start.
        return (start_yaw + min(joint.lower - raw, 0.0) if joint.lower is not None else -math.inf,
                start_yaw + max(joint.upper - raw, 0.0) if joint.upper is not None else math.inf)

    @staticmethod
    def _validate_navigation_physical_bounds(
        view: PlanningCaptureView,
        target: _MissionTargetState,
        positions: tuple[tuple[float, ...], ...],
    ) -> None:
        catalogs = tuple(item for item in view.scene_catalog.articulations if item.entity_id == target.entity_id)
        if len(catalogs) != 1:
            raise PluginContractError("navigation limits require one captured articulation")
        for index, (axis, unit) in enumerate(zip(target.joint_ids, target.position_units, strict=True)):
            matches = tuple(
                joint for joint in catalogs[0].joints if joint.joint_id == axis or joint.authored_name == axis
            )
            if len(matches) != 1 or matches[0].position_unit != unit:
                raise PluginContractError("navigation limits require exact joint names and units")
            joint = matches[0]
            for point in positions:
                if (joint.lower is not None and point[index] < joint.lower - _NAVIGATION_PATH_START_TOLERANCE) or (
                    joint.upper is not None and point[index] > joint.upper + _NAVIGATION_PATH_START_TOLERANCE
                ):
                    raise PluginContractError(
                        f"navigation raw joint {axis!r} position {point[index]:g} exceeds captured physical "
                        f"bounds [{joint.lower}, {joint.upper}]; a different route or yaw winding is required"
                    )

    def _require_stationary_navigation_start(
        self,
        view: PlanningCaptureView,
        target: _MissionTargetState,
        profile: str,
        trajectory_profile: NavigationTrajectoryProfile | None = None,
    ) -> None:
        states = tuple(state for state in view.scene_state.articulation_states if state.entity_id == target.entity_id)
        catalogs = tuple(item for item in view.scene_catalog.articulations if item.entity_id == target.entity_id)
        if len(states) != 1 or len(catalogs) != 1:
            raise PluginContractError("navigation stationary gate requires one complete articulation")
        state = states[0]
        indices = {joint_id: index for index, joint_id in enumerate(state.joint_ids)}
        by_id = {joint.joint_id: joint for joint in catalogs[0].joints}
        for axis, unit in zip(target.joint_ids, target.position_units, strict=True):
            matches = tuple(joint for joint in catalogs[0].joints if joint.authored_name == axis)
            joint = by_id.get(axis)
            if joint is None and len(matches) == 1:
                joint = matches[0]
            if joint is None or joint.joint_id not in indices:
                raise PluginContractError("navigation stationary gate omitted a joint")
            index = indices[joint.joint_id]
            if (
                index >= len(state.velocities)
                or index >= len(state.velocity_units)
                or state.velocity_units[index] != f"{unit}/s"
            ):
                raise PluginContractError("navigation stationary gate omitted velocity or its unit")
            velocity = state.velocities[index]
            if not math.isfinite(velocity):
                raise PluginContractError("navigation start velocity must be finite")
            tolerance = (trajectory_profile or self._trajectory_profiles[profile]).stationary_velocity_tolerances[axis]
            if abs(velocity) > tolerance:
                raise _NavigationReplanRequired(
                    "robot is moving; rest-to-rest navigation requires a stationary start: "
                    f"joint={axis!r}, velocity={velocity!r} {unit}/s, tolerance={tolerance!r} {unit}/s"
                )

    def _plan_navigation(
        self,
        solver_profile: str,
        world: NavigationWorld,
        request: NavigationPlanRequest,
    ) -> NavigationPath:
        session = self._solver_session
        if session is None:
            raise PluginContractError("Mission navigation solver is unavailable")
        context = NavigationPlanningContext(
            revision=world.costmap.revision,
            costmap=world.costmap,
        )
        applied = session.apply_navigation_context(solver_profile, context)
        if isinstance(applied, SolverErr):
            raise PluginContractError(f"Mission navigation costmap update failed: {applied.error.message}")
        planned = session.plan_navigation(solver_profile, request)
        if isinstance(planned, SolverErr):
            error = planned.error
            suffix = "" if error.backend_code is None else f" ({error.backend_code})"
            raise _NavigationPlanningFailure(
                f"Mission navigation planning failed{suffix}: {error.message}", error.backend_code,
            )
        path = planned.value
        if (
            path.map_revision != world.costmap.revision
            or path.robot_revision != request.robot_revision
            or path.goal_revision != request.goal_revision
            or len(path.poses) != len(path.directions)
        ):
            raise PluginContractError(
                f"Mission navigation solver {solver_profile!r} returned stale or misaligned path evidence"
            )
        return path

    def _plan_navigation_outcome(
        self,
        solver_profile: str,
        world: NavigationWorld,
        request: NavigationPlanRequest,
    ) -> tuple[NavigationPath | None, Exception | None]:
        try:
            return self._plan_navigation(solver_profile, world, request), None
        except Exception as error:
            return None, error

    def _write_navigation_debug(
        self,
        world: NavigationWorld,
        path: NavigationPath,
        request: NavigationPlanRequest,
        solver_profile: str,
        motion_name: str,
        ordinal: int,
        attempt: int,
    ) -> NavigationDebugEvidence:
        root = self._navigation_debug_root
        if root is None:
            raise PluginContractError("Mission navigation debug output directory is unavailable")
        root.mkdir(parents=True, exist_ok=True)
        provenance = world.provenance
        return write_navigation_debug_png(
            costmap=world.costmap,
            path=path,
            start=request.start,
            goal=request.candidates[path.goal_index] if path.poses else request.goal,
            output_path=(root / f"mission-navigation-ordinal-{ordinal:08d}-attempt-{attempt:04d}.png"),
            footprint=request.footprint,
            pixels_per_cell=_NAVIGATION_DEBUG_PIXELS_PER_CELL,
            metadata={
                "attached_payload_entity_ids": provenance.attached_payload_entity_ids,
                "goal_candidates_world_se2": tuple((p.x, p.y, p.yaw) for p in request.candidates),
                "yaw_bounds_world_rad": request.yaw_bounds,
                "selected_goal_index": path.goal_index if path.poses else None,
                "attachment_revision": provenance.attachment_revision,
                "attempt": attempt,
                "capture_id": provenance.capture_id,
                "catalog_content_sha256": provenance.catalog_content_sha256,
                "catalog_revision": provenance.catalog_revision,
                "context_revision": provenance.context_revision,
                "generation": provenance.generation,
                "geometry_ids": provenance.geometry_ids,
                "geometry_revision": provenance.geometry_revision,
                "moving_max_z_m": provenance.moving_max_z_m,
                "moving_min_z_m": provenance.moving_min_z_m,
                "motion": motion_name,
                "ordinal": ordinal,
                "plan_digest": provenance.plan_digest,
                "resources": tuple(
                    {
                        "byte_size": resource.byte_size,
                        "geometry_id": resource.geometry_id,
                        "representation": resource.representation,
                        "sha256": resource.sha256,
                    }
                    for resource in provenance.resources
                ),
                "robot_entity_id": provenance.robot_entity_id,
                "run_id": provenance.run_id,
                "scene_sequence": provenance.scene_sequence,
                "sim_tick": provenance.sim_tick,
                "solver_profile": solver_profile,
                "transform_revision": provenance.transform_revision,
                "vertical_contact_epsilon_m": provenance.vertical_contact_epsilon_m,
                "vertical_upward_allowance_m": provenance.vertical_upward_allowance_m,
                "world_frame_id": provenance.world_frame_id,
                "world_revision": provenance.world_revision,
            },
        )

    def _publish_navigation_revalidation(
        self,
        planned: _PlannedNavigation,
        *,
        source_capture_id: str,
        validated_capture_id: str | None,
        revalidation_evidence_sha256: str | None,
        stage: str,
        disposition: str,
        code: str,
        message: str,
        retry_count: int,
        control_status: str | None = None,
        strict_handoff_ms: float | None = None,
        strict_elapsed_ms: float | None = None,
        focused_revalidation_ms: float | None = None,
        authority_admission_ms: float | None = None,
    ) -> None:
        provenance = planned.world.provenance
        self._publish(
            "mission.navigation.revalidated",
            {
                "ordinal": planned.ordinal,
                "motion": planned.motion_name,
                "solver_profile": planned.solver_profile,
                "planned_capture_id": provenance.capture_id,
                "source_capture_id": source_capture_id,
                "validated_capture_id": validated_capture_id,
                "submission_capture_id": validated_capture_id,
                "admission_mode": "fastsim_sealed_planning_submission",
                "pre_submission_revalidation_sha256": revalidation_evidence_sha256,
                "attempt": planned.attempt,
                "retry_count": retry_count,
                "stage": stage,
                "disposition": disposition,
                "code": code,
                "message": message,
                "control_status": control_status,
                "strict_handoff_ms": strict_handoff_ms,
                "strict_elapsed_ms": strict_elapsed_ms,
                "focused_revalidation_ms": focused_revalidation_ms,
                "authority_admission_ms": authority_admission_ms,
            },
        )

    def _publish_navigation_debug(
        self,
        planned: _PlannedNavigation,
        *,
        final: bool,
        stage: str,
        source_capture_id: str | None = None,
        validated_capture_id: str | None = None,
        revalidation_evidence_sha256: str | None = None,
    ) -> None:
        provenance = planned.world.provenance
        debug = planned.debug
        self._publish(
            "mission.navigation.debug" if final else "mission.navigation.debug.attempt",
            {
                "ordinal": planned.ordinal,
                "motion": planned.motion_name,
                "solver_profile": planned.solver_profile,
                "capture_id": provenance.capture_id,
                "planned_capture_id": provenance.capture_id,
                "source_capture_id": source_capture_id,
                "validated_capture_id": validated_capture_id,
                "submission_capture_id": validated_capture_id,
                "admission_mode": "fastsim_sealed_planning_submission",
                "pre_submission_revalidation_sha256": revalidation_evidence_sha256,
                "stage": stage,
                "attempt": planned.attempt,
                "final": final,
                "output_path": debug.output_path,
                "sha256": debug.sha256,
                "byte_size": debug.byte_size,
                "width_px": debug.width_px,
                "height_px": debug.height_px,
                "costmap_revision": debug.costmap_revision,
                "path_map_revision": debug.path_map_revision,
                "metadata_sha256": debug.metadata_sha256,
                "world_build_ms": planned.world_build_ms,
                "solver_plan_ms": planned.solver_plan_ms,
                "debug_write_ms": planned.debug_write_ms,
            },
        )

    def _publish_planned_navigation(
        self,
        planned: _PlannedNavigation,
        *,
        source_capture_id: str,
        validated_capture_id: str,
        evidence: _NavigationSubmissionEvidence,
        stage: str,
        timings: Mapping[str, float],
    ) -> None:
        provenance = planned.world.provenance
        self._publish(
            "mission.navigation.planned",
            {
                "ordinal": planned.ordinal,
                "motion": planned.motion_name,
                "solver_profile": planned.solver_profile,
                "capture_id": provenance.capture_id,
                "planned_capture_id": provenance.capture_id,
                "source_capture_id": source_capture_id,
                "validated_capture_id": validated_capture_id,
                "submission_capture_id": validated_capture_id,
                "admission_mode": "fastsim_sealed_planning_submission",
                "pre_submission_revalidation_sha256": evidence.revalidation_sha256,
                "stage": stage,
                "attempt": planned.attempt,
                "map_revision": planned.path.map_revision,
                "robot_revision": planned.path.robot_revision,
                "goal_revision": planned.path.goal_revision,
                "waypoint_count": planned.waypoint_count,
                "path_sha256": planned.path_sha256,
                "submission_path_sha256": evidence.path_sha256,
                "submission_timeline_sha256": evidence.timeline_sha256,
                "submission_timed_path_sha256": evidence.timed_path_sha256,
                "submission_navigation_path_sha256": evidence.navigation_path_sha256,
                "submission_duration_s": evidence.duration_s,
                "trajectory_compute_ms": planned.trajectory_compute_ms,
                "curve_segment_count": len(planned.path.segments),
                "trajectory_backend": None if planned.trajectory is None else planned.trajectory.backend,
                "trajectory_sample_count": None if planned.trajectory is None else len(planned.trajectory.times_s),
                "trajectory_stop_count": None if planned.trajectory is None else len(planned.trajectory.stop_indices),
                "geometry_count": len(provenance.geometry_ids),
                "attached_payload_entity_ids": provenance.attached_payload_entity_ids,
                "world_build_ms": planned.world_build_ms,
                "solver_plan_ms": planned.solver_plan_ms,
                "debug_write_ms": planned.debug_write_ms,
                **timings,
            },
        )
        self._publish_navigation_debug(
            planned,
            final=True,
            stage=stage,
            source_capture_id=source_capture_id,
            validated_capture_id=validated_capture_id,
            revalidation_evidence_sha256=evidence.revalidation_sha256,
        )

    def _accepts_controller_settle_timeout(self, result: object) -> bool:
        return (
            self._postprocess.accept_controller_settle_timeout
            and getattr(result, "status", None) is ChunkStatus.FAILED
            and getattr(result, "reason_code", None) == "control.controller_settle_timeout"
        )

    def _require_controller_convergence(
        self,
        result: object,
        *,
        motion_name: str,
    ) -> ControlObservationRef:
        if result is None or (
            getattr(result, "status", None) is not ChunkStatus.SUCCEEDED
            and not self._accepts_controller_settle_timeout(result)
        ):
            raise PluginContractError(f"Mission Motion {motion_name!r} has no successful terminal control result")
        if getattr(
            result, "reason_code", None
        ) != "control.controller_converged" and not self._accepts_controller_settle_timeout(result):
            raise PluginContractError(
                f"Mission Motion {motion_name!r} did not finish at a controller convergence boundary"
            )
        observation = getattr(result, "final_observation", None)
        if not isinstance(observation, ControlObservationRef):
            raise PluginContractError(
                f"Mission Motion {motion_name!r} controller convergence omitted its final observation"
            )
        return observation

    def _postprocess_direct_motion(
        self,
        result: ChunkResult,
        *,
        target: _MissionTargetState,
        commanded_positions: tuple[float, ...],
        motion_name: str,
    ) -> tuple[tuple[float, ...], dict[str, object]]:
        observation = self._require_controller_convergence(result, motion_name=motion_name)
        return commanded_positions, {
            "verification_mode": "controller_converged",
            "generation": observation.generation,
            "sim_tick": observation.sim_tick,
            "observation_id": observation.observation_id,
            "verified_target_positions_sha256": _sha256_json(commanded_positions),
            "position_units": target.position_units,
        }

    async def _postprocess_captured_motion(
        self,
        client: PluginClient,
        *,
        target: _MissionTargetState,
        commanded_positions: tuple[float, ...],
        control_observation: ControlObservationRef,
        motion_name: str,
        unchecked_joints: tuple[str, ...] = (),
        ee_goals: EndEffectorGoal | None = None,
    ) -> tuple[tuple[float, ...], dict[str, object]]:
        source = await client.capture(
            target.actor,
            target.group,
            geometry=False,
            timeout=self._motion_timeout_s,
        )
        try:
            live = source.view.target(target.actor, target.group)
            self._validate_captured_target(target, live)
            planning = source.view.planning
            if planning.profile != "static":
                raise PluginContractError("Mission postprocess capture must use the static profile")
            if (
                planning.generation != control_observation.generation
                or planning.publication.sim_tick < control_observation.sim_tick
            ):
                raise PluginContractError(
                    f"Mission Motion {motion_name!r} postprocess capture predates its control convergence"
                )
            errors = tuple(
                abs(observed - commanded)
                for observed, commanded in zip(live.positions, commanded_positions, strict=True)
            )
            tolerances = tuple(
                self._postprocess.position_tolerance_m if unit == "m" else self._postprocess.position_tolerance_rad
                for unit in target.position_units
            )
            for joint_id, error, tolerance in zip(target.joint_ids, errors, tolerances, strict=True):
                if joint_id not in unchecked_joints and error > tolerance:
                    raise PluginContractError(
                        f"Mission Motion {motion_name!r} postprocess joint {joint_id!r} "
                        f"error {error:g} exceeds tolerance {tolerance:g}"
                    )
            return live.positions, {
                "verification_mode": "command_frames_applied" if unchecked_joints else "captured_state",
                **(
                    {"contact_verified": False, "unchecked_position_joints": unchecked_joints}
                    if unchecked_joints
                    else {}
                ),
                "capture_id": planning.capture_id,
                "generation": planning.generation,
                "sim_tick": planning.publication.sim_tick,
                "observation_id": control_observation.observation_id,
                "observed_positions_sha256": _sha256_json(live.positions),
                "maximum_position_error": max(errors, default=0.0),
                "position_units": target.position_units,
                **({"ee_pose_verification": self._verify_captured_ee_goals(planning, target, ee_goals)}
                   if ee_goals is not None else {}),
            }
        finally:
            if not source.closed:
                await source.close()

    def _verify_captured_ee_goals(
        self,
        planning: PlanningCaptureView,
        target: _MissionTargetState,
        goals: EndEffectorGoal,
    ) -> dict[str, object]:
        """Require every tool pose in the same committed capture to reach its goal."""
        errors: dict[str, object] = {}
        for ee, goal in goals.poses.items():
            frames = tuple(frame for frame in planning.frame_catalog.frames
                           if frame.owner_entity_id == target.entity_id
                           and frame.kind is FrameKind.EE and frame.name == ee)
            if len(frames) != 1:
                raise PluginContractError(f"multi-EE completion requires one captured frame for {ee!r}")
            transforms = tuple(item for item in planning.frame_transforms
                               if item.source_frame == frames[0].frame_id
                               and item.target_frame == goal.frame_id.value)
            if len(transforms) != 1:
                raise PluginContractError(f"multi-EE completion omitted the captured pose of {ee!r}")
            observed = self._fastsim_pose_transform(transforms[0].target_T_source, goal.frame_id.value)
            position_error = math.sqrt(sum((a - b) ** 2 for a, b in zip(
                observed.position, goal.position, strict=True,
            )))
            dot = abs(sum(a * b for a, b in zip(observed.quaternion, goal.quaternion, strict=True)))
            orientation_error = 2.0 * math.acos(min(1.0, dot))
            if (position_error > self._postprocess.position_tolerance_m
                    or orientation_error > self._postprocess.position_tolerance_rad):
                raise PluginContractError(
                    f"multi-EE completion {ee!r} missed its frozen goal: "
                    f"position_error_m={position_error:g}, orientation_error_rad={orientation_error:g}"
                )
            errors[ee] = {"position_error_m": position_error, "orientation_error_rad": orientation_error}
        return {"capture_id": planning.capture_id, "generation": planning.generation,
                "sim_tick": planning.publication.sim_tick, "targets": errors,
                "position_tolerance_m": self._postprocess.position_tolerance_m,
                "orientation_tolerance_rad": self._postprocess.position_tolerance_rad}

    def _publish(self, topic: str, payload: Mapping[str, object]) -> PublishedPluginEvent:
        publisher = self._events
        if publisher is None:
            raise PluginContractError("Mission event publisher is unavailable")
        invocation_id = self._invocation_context.get()
        if invocation_id is not None:
            if topic == "mission.liquid.settlement_unknown" or (
                topic == "mission.attachment.settlement_unknown" and payload.get("status") == "not_settled"
            ):
                self._blueprint_unsettled.add(invocation_id)
            payload = {**payload, "invocation_id": invocation_id}
        return publisher.publish(topic, payload)

    @staticmethod
    def _validate_captured_target(target: _MissionTargetState, live: PluginTargetView) -> None:
        if (live.actor, live.entity_id, live.group) != (target.actor, target.entity_id, target.group):
            raise PluginContractError("public planning capture returned a different Mission control target")
        if live.joint_ids != target.joint_ids or live.position_units != target.position_units:
            raise PluginContractError("public planning capture target axes or units differ from control.targets")

    async def _capture_evidence(
        self,
        source: PluginCapture,
        live: PluginTargetView,
        *,
        sample_geometry_resources: bool = True,
        expected_geometry: bool | None = None,
    ) -> MissionWorldCaptureEvidence:
        planning = source.view.planning
        capture_geometry = self._direct_capture_geometry if expected_geometry is None else expected_geometry
        expected_profile = "collision-aware" if capture_geometry else "static"
        if planning.profile != expected_profile:
            raise PluginContractError(
                f"public planning capture returned profile {planning.profile!r}, expected {expected_profile!r}"
            )
        scene = planning.scene_state
        geometry = planning.geometry_transforms
        catalog = planning.geometry_catalog
        if capture_geometry and (catalog is None or geometry is None):
            raise PluginContractError("collision-aware planning capture omitted geometry catalog or transforms")
        sampled_refs = (
            self._sample_geometry_resource_refs(catalog, planning.geometry_resources)
            if sample_geometry_resources
            else ()
        )
        resolved_resources: list[MissionGeometryResourceEvidence] = []
        for ref in sampled_refs:
            resolved_resources.append(await self._resolve_geometry_resource(source, ref))
        resources = tuple(resolved_resources)
        return MissionWorldCaptureEvidence(
            capture_id=planning.capture_id,
            actor=live.actor,
            group=live.group,
            generation=planning.generation,
            sim_tick=planning.publication.sim_tick,
            scene_sequence=scene.sequence,
            world_revision=scene.world_revision,
            catalog_revision=scene.catalog_revision,
            attachment_revision=scene.attachment_revision,
            live_joint_positions=live.positions,
            entity_state_count=len(scene.entity_states),
            link_state_count=len(scene.link_states),
            articulation_state_count=len(scene.articulation_states),
            attachment_count=len(scene.attachments),
            frame_transform_count=len(planning.frame_transforms),
            geometry_revision=None if catalog is None else catalog.geometry_revision,
            geometry_transform_revision=None if geometry is None else geometry.transform_revision,
            geometry_transform_count=0 if geometry is None else len(geometry.transforms),
            geometry_resource_reference_count=len(planning.geometry_resources),
            scene_state_sha256=_scene_state_sha256(scene),
            frame_transforms_sha256=_frame_transforms_sha256(planning.frame_transforms),
            geometry_transforms_sha256=(None if geometry is None else _geometry_transforms_sha256(geometry.transforms)),
            resources=resources,
        )

    def _sample_geometry_resource_refs(
        self,
        catalog: GeometryCatalogSnapshot | None,
        refs: tuple[PlanningGeometryResourceRef, ...],
    ) -> tuple[PlanningGeometryResourceRef, ...]:
        if catalog is None or not refs:
            return ()
        identity = _geometry_sample_identity(catalog, refs)
        if identity == self._geometry_sample_identity:
            cached_by_key = {_geometry_resource_identity(ref): ref for ref in self._geometry_sample_refs}
            current_by_key: dict[_GeometryResourceIdentity, PlanningGeometryResourceRef] = {}
            duplicate_key = False
            for ref in refs:
                key = _geometry_resource_identity(ref)
                if key not in cached_by_key:
                    continue
                if key in current_by_key:
                    duplicate_key = True
                    break
                current_by_key[key] = ref
            if not duplicate_key and len(current_by_key) == len(cached_by_key):
                return tuple(current_by_key[_geometry_resource_identity(ref)] for ref in self._geometry_sample_refs)
        selected = _sample_geometry_resource_refs(catalog, refs)
        self._geometry_sample_identity = identity
        self._geometry_sample_refs = selected
        return selected

    async def _resolve_geometry_resource(
        self,
        source: PluginCapture,
        ref: PlanningGeometryResourceRef,
    ) -> MissionGeometryResourceEvidence:
        resource = await source.resolve(ref, timeout=self._motion_timeout_s)
        try:
            descriptor = resource.descriptor
            planning = source.view.planning
            catalog = planning.geometry_catalog
            if catalog is None:
                raise PluginContractError("resolved geometry resource has no capture catalog")
            if (
                descriptor.run_id != catalog.run_id
                or descriptor.plan_digest != catalog.plan_digest
                or descriptor.generation != catalog.generation
                or descriptor.catalog_content_sha256 != catalog.content_sha256
                or descriptor.geometry_id != ref.geometry_id
                or descriptor.representation != ref.representation
                or descriptor.format != ref.content_profile
                or descriptor.sha256 != ref.sha256
                or descriptor.catalog_revision != ref.catalog_revision
                or descriptor.geometry_revision != ref.geometry_revision
            ):
                raise PluginContractError("resolved geometry resource differs from its public capture reference")
            digest = hashlib.sha256()
            offset = 0
            if type(descriptor.byte_size) is not int or descriptor.byte_size <= 0:
                raise PluginContractError("resolved geometry resource declared an invalid byte size")
            while offset < descriptor.byte_size:
                span = descriptor.read_span(offset)
                if (
                    type(span) is not tuple
                    or len(span) != 2
                    or type(span[0]) is not int
                    or type(span[1]) is not int
                    or span[0] != offset
                    or not 0 < span[1] <= descriptor.byte_size - offset
                ):
                    raise PluginContractError("resolved geometry resource returned an invalid bounded read span")
                _, length = span
                payload = resource.read(offset, length)
                if type(payload) is not bytes or len(payload) != length:
                    raise PluginContractError("resolved geometry resource returned an invalid bounded byte span")
                digest.update(payload)
                offset += length
            actual = digest.hexdigest()
            if actual != descriptor.sha256:
                raise PluginContractError(
                    f"resolved geometry resource {descriptor.geometry_id!r} failed SHA-256 verification"
                )
            return MissionGeometryResourceEvidence(
                geometry_id=descriptor.geometry_id,
                representation=descriptor.representation.value,
                sha256=actual,
                byte_size=descriptor.byte_size,
            )
        finally:
            resource.close()

    @staticmethod
    def _select_reference_window_frame_period(
        dt: float, *, physics_hz: float | None, rate_policy: str | None, max_command_rate_hz: float,
        required: bool = True, reference_period_s: float | None = None,
    ) -> float | None:
        """Choose physical frame spacing from the frozen public clock and grant."""
        values = (dt, physics_hz, max_command_rate_hz)
        if (any(isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or value <= 0 for value in values)
                or rate_policy not in {"exact", "accumulate"}):
            raise PluginContractError("reference window timing requires a valid clock, policy and command rate")
        period, frequency, rate = (Fraction(str(value)) for value in values)
        reference = dt if reference_period_s is None else reference_period_s
        if (isinstance(reference, bool) or not isinstance(reference, (int, float))
                or not math.isfinite(reference) or reference < dt or reference > 2*dt):
            raise PluginContractError("reference window timing requires a valid reference period")
        duration = Fraction(str(reference))
        total_ticks = duration*frequency
        minimum_ticks = max(1, (frequency/rate).__ceil__())
        if duration <= min(Fraction(1, 10), period) and total_ticks.denominator == 1:
            # Bound the search by the protocol's 16 frames. Coarsen a high-Hz
            # grid rather than shorten a window below its complete reference.
            for intervals in range(15, 0, -1):
                ticks, remainder = divmod(total_ticks.numerator, intervals)
                if remainder == 0 and ticks >= minimum_ticks:
                    # Keep the complete reference horizon on a subset of this
                    # legal grid, with at most two physical frame intervals.
                    physical_intervals = 2 if intervals % 2 == 0 else 1
                    ticks *= intervals//physical_intervals
                    return float(Fraction(ticks, 1)/frequency)
        if not required:
            return None
        raise PluginContractError(
            "reference window timing has no legal two-frame window covering the complete reference period",
        )

    @staticmethod
    def _physical_reference_window(
        command: WholeBodyCommand, physical_positions: Callable[[Mapping[str, float]], dict[str, float]], *,
        basis_timestamp_s: float, frame_period_s: float | None, max_window_s: float | None,
        active_joint_ids: tuple[str, ...],
    ) -> WholeBodyReferenceWindow | None:
        """Bind a model proposal to its real C0 and the Host's public tick grid."""
        window = command.reference_window
        if window is None:
            return None
        if frame_period_s is None or max_window_s is None:
            raise PluginContractError("reference window was not enabled for this physical Motion")
        if command.done or window.basis_timestamp_s != basis_timestamp_s:
            raise PluginContractError("reference window lost its original measured proposal basis")
        if not 2 <= len(window.frames) <= 16 or window.frames[0].time_from_start_s != 0.:
            raise PluginContractError("reference window requires 2..16 frames starting at zero")
        if window.frames[-1].time_from_start_s > max_window_s+1e-12:
            raise PluginContractError("reference window exceeds its admitted duration")
        previous = -frame_period_s
        for frame in window.frames:
            ticks = frame.time_from_start_s/frame_period_s
            if (not math.isclose(ticks, round(ticks), rel_tol=0., abs_tol=1e-9)
                    or frame.time_from_start_s-previous < frame_period_s-1e-12):
                raise PluginContractError("reference window frame is off the admitted physical tick grid")
            if not set(active_joint_ids) <= set(frame.positions):
                raise PluginContractError("reference window omitted a granted actuator axis")
            previous = frame.time_from_start_s
        return WholeBodyReferenceWindow(
            basis_timestamp_s=window.basis_timestamp_s,
            frames=tuple(WholeBodyReferenceFrame(
                frame.time_from_start_s, physical_positions(frame.positions),
            ) for frame in window.frames),
        )

    @staticmethod
    def _validate_retained_reference_window(
        original: WholeBodyReferenceWindow | None, fresh: WholeBodyReferenceWindow | None,
        active_joint_ids: tuple[str, ...],
    ) -> None:
        """Freeze every active physical frame while permitting inactive model refresh."""
        if original is None and fresh is None:
            return
        if (original is None or fresh is None
                or fresh.basis_timestamp_s != original.basis_timestamp_s
                or len(fresh.frames) != len(original.frames)):
            raise PluginContractError("retained serial validation changed its reference window identity")
        for old_frame, new_frame in zip(original.frames, fresh.frames, strict=True):
            if (old_frame.time_from_start_s != new_frame.time_from_start_s
                    or any(not math.isclose(new_frame.positions[name], old_frame.positions[name],
                                            rel_tol=0., abs_tol=1e-12) for name in active_joint_ids)):
                raise PluginContractError("retained serial validation changed an actuator reference window frame")

    def _acknowledge_reference_window(
        self, execution: RevoluteDoorExecution, session: ScopedControlSession,
        chunk: ControlChunk, result: ChunkResult, *, target: _MissionTargetState,
    ) -> None:
        """Commit staged numerical history only after an owned, complete physical ACK."""
        observation = result.final_observation
        final = chunk.tracks[0].frames[-1]
        clock = self._physical_joint_clock()
        if clock.physics_hz is None:
            self._control_references.invalidate(chunk)
            raise PluginContractError("reference window ACK lost its frozen physics clock")
        duration_ticks = math.ceil(final.time_from_start_s*clock.physics_hz-1e-9)
        valid = (
            self._session is session and result.chunk_id == chunk.chunk_id
            and getattr(result, "session_id", None) == chunk.session_id
            and result.status is ChunkStatus.SUCCEEDED
            and result.planned_frames == result.applied_frames == chunk.planned_frame_count
            and isinstance(observation, ControlObservationRef)
            and (observation.run_id, observation.generation) == (chunk.run_id, chunk.generation)
            and observation.sim_tick >= chunk.observation.sim_tick+duration_ticks
            and observation.sim_time_s+1e-12 >= chunk.observation.sim_time_s+final.time_from_start_s
            and len(chunk.tracks) == 1
            and all(frame.axes == target.joint_ids and frame.units == target.position_units
                    for frame in chunk.tracks[0].frames)
        )
        references = self._control_references.positions(
            chunk.run_id, chunk.generation, chunk.session_id, target.entity_id,
        )
        valid = valid and all(name in references and math.isclose(
            references[name], value, rel_tol=0., abs_tol=1e-12,
        ) for name, value in zip(final.axes, final.values, strict=True))
        if not valid:
            self._control_references.invalidate(chunk)
            raise PluginContractError(
                "reference window requires a complete owned ACK and final applied drive reference",
            )
        execution._acknowledge_reference_window()

    @staticmethod
    def _select_entry_reference_period(
        dt: float, *, physics_hz: float | None, rate_policy: str | None, max_command_rate_hz: float,
    ) -> float:
        """Preserve the original upper-grid policy for conservative certification."""
        return MissionPlugin._entry_reference_period_bounds(
            dt, physics_hz=physics_hz, rate_policy=rate_policy, max_command_rate_hz=max_command_rate_hz,
        )[1]

    @staticmethod
    def _select_continuous_entry_reference_period(
        dt: float, *, physics_hz: float | None, rate_policy: str | None, max_command_rate_hz: float,
    ) -> float:
        """Choose the lower legal grid for a new continuous entry, not a capability claim."""
        return MissionPlugin._entry_reference_period_bounds(
            dt, physics_hz=physics_hz, rate_policy=rate_policy, max_command_rate_hz=max_command_rate_hz,
        )[0]

    @staticmethod
    def _entry_reference_period_bounds(
        dt: float, *, physics_hz: float | None, rate_policy: str | None, max_command_rate_hz: float,
    ) -> tuple[float, float]:
        """Resolve both private grids from the same authoritative public clock."""
        values = (dt, physics_hz, max_command_rate_hz)
        if (any(isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or value <= 0 for value in values)
                or rate_policy not in {"exact", "accumulate"}):
            raise PluginContractError("entry reference timing requires a valid clock, policy and command rate")
        period, frequency, rate = (Fraction(str(value)) for value in values)
        lower = (max(period, 1/rate)*frequency).__ceil__()
        upper = (2*period*frequency).__floor__()
        if lower > upper:
            raise PluginContractError("entry reference timing has no legal physics tick within dt and twice dt")
        return float(Fraction(lower, 1)/frequency), float(Fraction(upper, 1)/frequency)

    def _physical_joint_clock(self) -> RunInfoSnapshot:
        context = self._timing_context
        if context is None:
            raise PluginContractError("physical joint timing requires a prepared runtime context")
        service = context.services.require("run.info")
        if not isinstance(service, RunInfoService) or service.service_id != RUN_INFO_SERVICE_ID:
            raise PluginContractError("physical joint timing requires the public run.info service")
        clock = service.get()
        if (clock.run_id, clock.plan_digest) != (context.run_id, context.plan_digest):
            raise PluginContractError("run.info clock identity differs from the Mission runtime context")
        return clock

    async def _submit_direct_joint_motion(
        self,
        session: ScopedControlSession,
        *,
        target: _MissionTargetState,
        path: tuple[tuple[float, ...], ...],
        ordinal: int,
        motion_name: str,
        interval_s: float | None = None,
        joint_diagnostics: Mapping[str, object] | None = None,
    ) -> ChunkResult:
        context = await session.observe(self._motion_timeout_s)
        if self._blueprint_generation is not None and context.generation != self._blueprint_generation:
            raise BlueprintExecutionError("GENERATION_CHANGED", "control authority differs from the live start state")
        axes = target.joint_ids
        if len(path) < 2:
            raise PluginContractError("Mission control path must contain at least two waypoints")
        interval = self._motion_duration_s / (len(path) - 1) if interval_s is None else interval_s
        if self._blueprint_scene_query is None:
            raise PluginContractError("physical joint timing requires scene.query")
        clock = self._physical_joint_clock()
        timing = physical_joint_path_timing(
            self._blueprint_scene_query.catalog(),
            entity_id=target.entity_id,
            axes=axes,
            position_units=target.position_units,
            path=path,
            requested_interval_s=interval,
            physics_hz=clock.physics_hz,
            rate_policy=clock.rate_policy,
            max_command_rate_hz=target.descriptor.max_command_rate_hz,
            timeout_s=self._motion_timeout_s,
        )
        self._publish(
            "mission.motion.time_parameterized",
            {
                "ordinal": ordinal,
                "motion": motion_name,
                "entity_id": target.entity_id,
                "requested_duration_s": interval * (len(path) - 1),
                "velocity_limited_duration_s": timing.velocity_limited_interval_s * (len(path) - 1),
                "scheduled_duration_s": timing.scheduled_duration_s,
                "physics_hz": clock.physics_hz,
                "rate_policy": clock.rate_policy,
                "duration_s": timing.interval_s * (len(path) - 1),
                "missing_velocity_limits": timing.missing_velocity_limits,
                "missing_limit_policy": "authored-duration",
                **({"direct_joint_command": {
                    **joint_diagnostics,
                    "generation": context.generation,
                    "sim_tick": context.observation_ref.sim_tick,
                }} if joint_diagnostics is not None else {}),
            },
        )
        interval = timing.interval_s
        track_id = f"mission-track-{ordinal:08d}"
        chunk = ControlChunk(
            run_id=context.run_id,
            chunk_id=f"mission-chunk-{ordinal:08d}",
            session_id=session.session_id,
            generation=context.generation,
            dependency=context.dependency,
            observation=context.observation_ref,
            tracks=(
                ControlTrack(
                    track_id=track_id,
                    resource=ActuatorResource(EntityId(target.entity_id), ResourceGroupId(target.group)),
                    controller=ControllerId(target.controller_id),
                    command_space=CommandSpaceId(target.command_space_id),
                    frames=tuple(
                        ControlFrame(index * interval, axes, positions, target.position_units)
                        for index, positions in enumerate(path)
                    ),
                    interpolation=InterpolationMode.LINEAR,
                ),
            ),
            execution=ChunkExecutionPolicy(completion=CompletionPolicy.CONTROLLER_DONE),
            provenance=ControlProvenance(
                producer=PLUGIN_ID,
                producer_version=PLUGIN_VERSION,
                trace_id=f"mission-motion-{ordinal:08d}",
            ),
        )
        result = await self._submit_owned_chunk(session, chunk)
        if result.status is not ChunkStatus.SUCCEEDED and not self._accepts_controller_settle_timeout(result):
            reason = "" if result.reason_code is None else f" ({result.reason_code})"
            raise PluginContractError(
                f"Mission Motion {motion_name!r} control finished with {result.status.value}{reason}"
            )
        self._require_controller_convergence(result, motion_name=motion_name)
        return result

    async def _submit_owned_chunk(
        self,
        session: ScopedControlSession,
        chunk: ControlChunk,
    ) -> ChunkResult:
        """Retain an in-flight submit and drain only its chunk before returning."""

        async def submit() -> ControlSubmission:
            async with asyncio.timeout(self._motion_timeout_s):
                return await session.submit(chunk)

        submit_task = asyncio.create_task(submit())
        try:
            submission = await asyncio.shield(submit_task)
        except asyncio.CancelledError as cancellation:
            while not submit_task.done():
                try:
                    await asyncio.shield(submit_task)
                except asyncio.CancelledError:
                    continue
                except BaseException:
                    break
            try:
                submission = submit_task.result()
            except BaseException as error:
                raise BlueprintExecutionError(
                    "CONTROL_SETTLEMENT_UNKNOWN",
                    f"control submit did not return an ownership receipt: {error}",
                ) from cancellation
            await self._cancel_and_drain_submission(session, submission)
            raise cancellation
        except TimeoutError as error:
            raise BlueprintExecutionError(
                "CONTROL_SETTLEMENT_UNKNOWN", "control submit timed out without an ownership receipt"
            ) from error
        try:
            await submission.wait_admitted_async(self._motion_timeout_s)
            result = await submission.wait_result_async(self._motion_timeout_s)
            self._control_references.record(chunk, result)
            return result
        except BaseException:
            await self._cancel_and_drain_submission(session, submission)
            raise

    async def _heartbeat_session(self, session: ScopedControlSession) -> None:
        while True:
            await asyncio.sleep(0.25)
            ticket = await session.heartbeat(self._motion_timeout_s)
            await ticket.async_result(self._motion_timeout_s)

    async def _close_control_session(self) -> None:
        self._control_references.clear()
        heartbeat = self._heartbeat
        self._heartbeat = None
        heartbeat_failure: BaseException | None = None
        if heartbeat is not None:
            heartbeat.cancel()
            try:
                await heartbeat
            except asyncio.CancelledError:
                pass
            except BaseException as error:
                heartbeat_failure = error
        session = self._session
        remote_closed = False
        try:
            if session is not None and not session.closed:
                await session.close(self._motion_timeout_s)
        except BaseException as close_error:
            remote_closed = (
                isinstance(close_error, ControlSessionError) and str(close_error) == "control session is closed"
            )
            if heartbeat_failure is None:
                raise
            heartbeat_failure.add_note(f"additional control session close failure: {close_error}")
        finally:
            if session is None or session.closed or remote_closed:
                self._session = None
        if heartbeat_failure is not None:
            raise heartbeat_failure

    async def _close_plugin_client(self) -> None:
        client = self._client
        self._client = None
        if client is not None and not client.closed:
            await client.close()

    async def _close_solver_session_async(self) -> None:
        self._close_solver_session()

    async def _drain_retained_thread_tasks(self) -> None:
        cancellation: asyncio.CancelledError | None = None
        failures: list[BaseException] = []
        while self._retained_thread_tasks:
            for task in tuple(self._retained_thread_tasks):
                while True:
                    try:
                        await asyncio.shield(task)
                    except asyncio.CancelledError as error:
                        if task.cancelled():
                            break
                        if cancellation is None:
                            cancellation = error
                        else:
                            cancellation.add_note(
                                "additional cancellation while draining retained Mission thread tasks"
                            )
                        continue
                    except BaseException as error:
                        failures.append(error)
                        break
                    else:
                        break
                self._retained_thread_tasks.discard(task)
        if cancellation is not None:
            for failure in failures:
                cancellation.add_note(
                    f"retained Mission thread task failed during cancellation: {type(failure).__name__}: {failure}"
                )
            raise cancellation
        if failures:
            primary = failures[0]
            for extra in failures[1:]:
                primary.add_note(f"additional retained Mission thread task failure: {extra}")
            raise primary

    def _close_solver_session(self) -> None:
        self._wholebody_captures.clear()
        self._curobo_projection_cache.clear()
        self._curobo_resource_mesh_cache.clear()
        session = self._solver_session
        self._solver_session = None
        if session is None:
            return
        match session.close():
            case SolverErr(error):
                raise PluginContractError(f"failed to close Mission solver session: {error.message}")
            case SolverOk():
                pass

    def _cancel_active_solver(self, profile: str | None = None) -> None:
        session = self._solver_session
        if session is None:
            return
        match session.cancel_active(profile=profile):
            case SolverErr(error):
                raise PluginContractError(f"failed to cancel Mission solver session: {error.message}")
            case SolverOk():
                pass

    async def _cancel_worker(self) -> None:
        worker = self._worker
        if worker is None:
            return
        if not worker.done():
            worker.cancel()
        own_cancellation: asyncio.CancelledError | None = None
        while not worker.done():
            try:
                await asyncio.shield(worker)
            except asyncio.CancelledError as error:
                if worker.done():
                    break
                if own_cancellation is None:
                    own_cancellation = error
                else:
                    own_cancellation.add_note("additional cancellation while waiting for the Mission worker to stop")
                continue
            except Exception:
                break
        if worker.done() and not worker.cancelled():
            with suppress(Exception):
                worker.exception()
        self._worker = None
        if own_cancellation is not None:
            raise own_cancellation

    async def _cleanup_owned_resources(self) -> None:
        failures: list[BaseException] = []
        for cleanup in (
            self._cancel_worker,
            self._close_stage_observer,
            self._close_blueprint_control,
            self._close_control_session,
            self._drain_retained_thread_tasks,
            self._close_plugin_client,
            self._close_solver_session_async,
            self._release_configured_fluid_claims,
        ):
            try:
                await cleanup()
            except BaseException as error:
                failures.append(error)
        if failures:
            primary = failures[0]
            for extra in failures[1:]:
                primary.add_note(f"additional Mission cleanup failure: {extra}")
            raise primary

    async def _close_stage_observer(self) -> None:
        if self._action_evaluation is not None:
            await self._action_evaluation.close()
        if isinstance(self._evaluation, StageEvaluationPort):
            await self._evaluation.close()

    async def _close_blueprint_control(self) -> None:
        endpoint = self._blueprint_control
        if endpoint is not None:
            await endpoint.close()
            self._blueprint_control = None

    async def _release_configured_fluid_claims(self) -> None:
        keys = self._configured_fluid_claim_keys
        self._configured_fluid_claim_keys = ()
        _release_configured_fluid_emitters(self, keys)

    @staticmethod
    def _raise_behavior_error(error: MissionBehaviorError) -> None:
        raise PluginContractError(f"{error.code} at {error.path}: {error.message}")

    def _motion_solver(self, motion: MotionConfig) -> TaskSolverBackend:
        profile = getattr(motion, "solver_profile", None)
        solver = next((item for item in self._solver_configuration.solvers if item.key == profile), None)
        if solver is None:
            raise PluginContractError(f"solver profile {profile!r} is unavailable")
        return resolve_solver_constraints(solver, getattr(motion, "constraints", None))

    def _motion_descriptor(
        self,
        motion: MotionConfig,
        descriptors: tuple[ControlTargetDescriptor, ...],
    ) -> ControlTargetDescriptor:
        candidates = tuple(item for item in descriptors if item.binding_role == motion.robot)
        profile = getattr(motion, "solver_profile", None)
        required: set[str] = set()
        if profile is not None:
            solver = self._motion_solver(motion)
            if solver is None or solver.robot_model is None or solver.motion is None:
                raise PluginContractError(f"solver profile {profile!r} has no complete robot declaration")
            if solver.robot_model.alias != motion.robot:
                raise PluginContractError("Motion robot differs from its solver robot")
            required = set(solver.robot_model.joint_names) - set(solver.motion.lock_joints)
            if isinstance(motion, NavigationMotion):
                required = set(solver.robot_model.planar_joints)
        elif isinstance(motion, JointMotion):
            required = set(motion.joints) | set(motion.free_joints)
        elif isinstance(motion, (PoseMotion, MultiPoseMotion)):
            raise PluginContractError("PoseMotion requires a solver_profile")
        if isinstance(motion, NavigationMotion):
            candidates = tuple(item for item in candidates if item.embedded_base_joints is not None)
        choices = []
        for descriptor in candidates:
            axes = tuple(axis.name for axis in self._joint_space(descriptor).axes)
            if required <= set(axes):
                choices.append((len(axes), descriptor.resource_group, descriptor))
        if not choices:
            raise PluginContractError(
                f"Motion {motion.name!r} has no granted control target covering joints {sorted(required)}"
            )
        # Resource groups are transport grants, not task-level kinematic models.
        # Prefer the smallest grant; names only break ties between equivalent grants.
        choices.sort(key=lambda item: (item[0], item[1]))
        return choices[0][2]

    def _target_for_motion(self, motion: MotionConfig) -> _MissionTargetState:
        descriptor = self._motion_descriptor(motion, tuple(target.descriptor for target in self._targets.values()))
        return self._targets[motion.robot, descriptor.resource_group]

    def _external_door_release(self, motion: MotionConfig) -> JointMotion | None:
        """Keep locked closure joints out of tree planning; release them physically."""
        from .task.motions.models import MotionKind

        if not isinstance(motion, RevoluteDoorMotion) or motion.handoff is None:
            return None
        declaration = self._motion_solver(motion)
        config = declaration.config
        if not isinstance(config, WholeBodyQPConfig) or declaration.motion is None:
            return None
        effector = config.effectors.get(motion.handoff.pull_effector)
        if effector is None or not effector.open_joints:
            return None
        if not set(effector.open_joints) <= set(declaration.motion.lock_joints):
            return None
        return JointMotion(
            name=f"{motion.name}-release",
            kind=MotionKind.JOINTS,
            robot=motion.robot,
            joints=effector.open_joints,
        )

    def _fluid_capture_group(self, action: ExecutionUnit) -> str:
        motions = tuple(m for m in action.motion_list if isinstance(m, (JointMotion, PoseMotion, MultiPoseMotion)))
        if not motions:
            raise PluginContractError("FluidMotion requires an Action-local kinematic source capture")
        return self._target_for_motion(motions[0]).group

    def _preflight_targets(
        self,
        task: AdmittedBlueprint,
        targets: ScopedControlTargetService,
        scene: FrozenDict[str, ImmutableValue],
        *,
        require_locked_positions: bool,
    ) -> tuple[dict[str, str], dict[tuple[str, str], _MissionTargetState]]:
        scene_entities = self._index_scene_entities(scene)
        navigation_groups: dict[str, str] = {}
        used: dict[tuple[str, str], ControlTargetDescriptor] = {}
        for action in _program_units(task):
            action_joint_names: dict[tuple[str, str], frozenset[str]] = {}
            for motion in _capability_motions(action):
                if isinstance(motion, FluidMotion):
                    continue
                descriptor = self._motion_descriptor(motion, tuple(targets.descriptors))
                axes = tuple(axis.name for axis in self._joint_space(descriptor).axes)
                action_joint_names[motion.robot, motion.name] = frozenset(axes)
                if isinstance(motion, JointMotion):
                    declared = set(motion.joints) | set(motion.free_joints)
                    if motion.goalset is not None:
                        bases = {
                            item.embedded_base_joints.physical_joint_names
                            for item in targets.descriptors
                            if item.entity_id == descriptor.entity_id and item.embedded_base_joints is not None
                        }
                        if motion.goalset.base is not None and len(bases) != 1:
                            raise PluginContractError("world base goalset requires one admitted planar layout")
                        declared |= motion.goalset.joint_names(next(iter(bases), ()))
                    if declared - set(axes):
                        raise PluginContractError(f"Motion requests unavailable joints: {sorted(declared - set(axes))}")
                if isinstance(motion, NavigationMotion):
                    embedded = descriptor.embedded_base_joints
                    assert embedded is not None
                    if (motion.entry_recovery is not None
                            and set(motion.free_joints) != set(embedded.physical_joint_names)):
                        raise PluginContractError("navigation entry recovery requires exactly the declared base axes")
                    if "holonomic" not in embedded.supported_models:
                        raise PluginContractError("navigation requires holonomic embedded-base motion")
                    space = self._joint_space(descriptor)
                    if axes != embedded.physical_joint_names or tuple(a.units for a in space.axes) != tuple(
                        (unit,) for unit in embedded.units
                    ):
                        raise PluginContractError("navigation control axes differ from the embedded-base declaration")
                    navigation_groups[motion.robot] = descriptor.resource_group
                used[motion.robot, descriptor.resource_group] = descriptor
                release = self._external_door_release(motion)
                if release is not None:
                    release_descriptor = self._motion_descriptor(release, tuple(targets.descriptors))
                    used[motion.robot, release_descriptor.resource_group] = release_descriptor
            if isinstance(action, ActionConfig):
                try:
                    validate_action(
                        action, path=f"$.actions.{action.name}", context=DefinitionValidationContext(action_joint_names)
                    )
                except ConfigurationError as error:
                    raise PluginContractError(f"Action {action.name!r} target validation failed: {error}") from error
        states = {
            key: self._initial_target_state(
                scene_entities, descriptor, require_locked_positions=require_locked_positions
            )
            for key, descriptor in used.items()
        }
        literal_motions = tuple(motion for action in _program_units(task) for motion in action.motion_list
                                if isinstance(motion, JointMotion) and motion.joints)
        if literal_motions:
            if self._blueprint_scene_query is None:
                raise PluginContractError("joint literal preflight requires the public scene.query catalog")
            catalog = self._blueprint_scene_query.catalog()
            for motion in literal_motions:
                descriptor = self._motion_descriptor(motion, tuple(targets.descriptors))
                target = states[motion.robot, descriptor.resource_group]
                bounds = self._direct_joint_catalog_bounds(catalog, target, tuple(motion.joints))
                self._require_direct_joint_bounds(motion.joints, bounds)
        return navigation_groups, states

    @staticmethod
    def _index_scene_entities(
        scene: FrozenDict[str, ImmutableValue],
    ) -> dict[str, FrozenDict[str, ImmutableValue] | None]:
        """Index locked entities once while retaining duplicate detection per target."""

        indexed: dict[str, FrozenDict[str, ImmutableValue] | None] = {}
        for collection in scene.values():
            if type(collection) is not FrozenDict:
                continue
            for entity in collection.values():
                if type(entity) is not FrozenDict:
                    continue
                entity_id = entity.get("id")
                if type(entity_id) is not str:
                    continue
                indexed[entity_id] = entity if entity_id not in indexed else None
        return indexed

    @staticmethod
    def _initial_target_state(
        scene_entities: Mapping[str, FrozenDict[str, ImmutableValue] | None],
        descriptor: ControlTargetDescriptor,
        *,
        require_locked_positions: bool,
    ) -> _MissionTargetState:
        locked_entity = scene_entities.get(descriptor.entity_id)
        if locked_entity is None:
            raise PluginContractError(f"Mission target {descriptor.entity_id!r} has no unique locked Scenario entity")
        pose = locked_entity.get("pose")
        initial_state = locked_entity.get("initial_state")
        joints = initial_state.get("joints") if type(initial_state) is FrozenDict else None
        if type(pose) is not FrozenDict or (require_locked_positions and type(joints) is not FrozenDict):
            raise PluginContractError(
                f"Mission target {descriptor.entity_id!r} requires locked pose and initial joint state"
            )
        xyz_m = pose.get("xyz_m")
        quat_xyzw = pose.get("quat_xyzw")
        if (
            type(xyz_m) is not tuple
            or len(xyz_m) != 3
            or type(quat_xyzw) is not tuple
            or len(quat_xyzw) != 4
            or any(type(value) not in (int, float) for value in (*xyz_m, *quat_xyzw))
        ):
            raise PluginContractError(f"Mission target {descriptor.entity_id!r} has an invalid locked pose")
        space = MissionPlugin._joint_space(descriptor)
        controllers = tuple(
            execution.controller_id
            for execution in descriptor.controller_executions
            if execution.controller_id in space.controller_ids
            and "hold" in execution.terminal_policies
            and execution.supports_convergence
        )
        if len(controllers) != 1:
            raise PluginContractError(
                f"Mission target {descriptor.binding_role!r}/{descriptor.resource_group!r} "
                "must have exactly one convergent hold-capable joint position controller"
            )
        embedded = descriptor.embedded_base_joints
        if embedded is not None and controllers[0] != embedded.controller_id:
            raise PluginContractError(
                f"Mission navigation target {descriptor.binding_role!r}/{descriptor.resource_group!r} "
                "must use its declared embedded-base controller"
            )
        positions: list[float] = []
        units: list[str] = []
        for axis in space.axes:
            joint = joints.get(axis.name) if type(joints) is FrozenDict else None
            position = joint.get("position") if type(joint) is FrozenDict else None
            if require_locked_positions and (
                type(position) not in (int, float) or not math.isfinite(float(cast(int | float, position)))
            ):
                raise PluginContractError(
                    f"Mission target {descriptor.entity_id!r} requires an initial position for joint {axis.name!r}"
                )
            if len(axis.units) != 1 or axis.units[0] not in {"m", "rad"}:
                raise PluginContractError(
                    f"Mission target {descriptor.binding_role!r}/{descriptor.resource_group!r} "
                    "must use exact m/rad joint position units"
                )
            positions.append(
                float(cast(int | float, position))
                if type(position) in (int, float) and math.isfinite(float(cast(int | float, position)))
                else 0.0
            )
            units.append(axis.units[0])
        qx, qy, qz, qw = (float(cast(int | float, value)) for value in quat_xyzw)
        spawn_yaw = math.atan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz),
        )
        return _MissionTargetState(
            actor=descriptor.binding_role,
            entity_id=descriptor.entity_id,
            group=descriptor.resource_group,
            controller_id=controllers[0],
            command_space_id=space.command_space_id,
            joint_ids=tuple(axis.name for axis in space.axes),
            positions=tuple(positions),
            position_units=tuple(units),
            descriptor=descriptor,
            spawn_xyz_m=(
                float(cast(int | float, xyz_m[0])),
                float(cast(int | float, xyz_m[1])),
                float(cast(int | float, xyz_m[2])),
            ),
            spawn_yaw=spawn_yaw,
        )

    @staticmethod
    def _navigation_joint_positions(
        target: _MissionTargetState,
        motion: NavigationMotion,
    ) -> tuple[float, ...]:
        return MissionPlugin._navigation_joint_positions_for_pose(
            target,
            motion.pose.x,
            motion.pose.y,
            motion.pose.yaw,
        )

    @staticmethod
    def _navigation_joint_positions_for_pose(
        target: _MissionTargetState,
        world_x: float,
        world_y: float,
        world_yaw: float,
    ) -> tuple[float, ...]:
        embedded = target.descriptor.embedded_base_joints
        if embedded is None or target.joint_ids != embedded.physical_joint_names:
            raise PluginContractError(
                f"Mission navigation target {target.actor!r}/{target.group!r} lost its embedded-base declaration"
            )
        if any(not math.isfinite(value) for value in (world_x, world_y, world_yaw)):
            raise PluginContractError("Mission navigation pose must contain finite world coordinates")
        try:
            positions = PlanarMapping((*target.spawn_xyz_m[:2], target.spawn_yaw)).to_local(
                (world_x, world_y, world_yaw),
            )
            return (*positions[:2], principal_yaw(positions[2]))
        except ValueError as error:
            raise PluginContractError(str(error)) from error

    @staticmethod
    def _continuous_navigation_joint_positions(
        current_positions: tuple[float, ...],
        wrapped_positions: tuple[tuple[float, ...], ...],
    ) -> tuple[tuple[float, ...], ...]:
        """Lift wrapped solver yaw samples onto one continuous control branch."""

        if len(current_positions) != 3 or any(len(positions) != 3 for positions in wrapped_positions):
            raise PluginContractError("Mission planned navigation positions must contain exact SE(2) samples")
        try:
            yaws = lift_yaw_path(current_positions[2], tuple(row[2] for row in wrapped_positions))
        except ValueError as error:
            raise PluginContractError(str(error)) from error
        return tuple((row[0], row[1], yaw) for row, yaw in zip(wrapped_positions, yaws, strict=True))

    @staticmethod
    def _navigation_trajectory_segments(
        target: _MissionTargetState,
        path: NavigationPath,
        current_positions: tuple[float, ...],
    ) -> tuple[SE2Segment, ...]:
        segments = []
        mapping = PlanarMapping((*target.spawn_xyz_m[:2], target.spawn_yaw))
        previous = current_positions
        for segment in path.segments:
            if segment.start.frame_id != path.poses[0].frame_id:
                raise TrajectoryError("INVALID_INPUT", "navigation segment frame differs from its path")
            wrapped = MissionPlugin._navigation_joint_positions_for_pose(
                target,
                segment.start.x,
                segment.start.y,
                segment.start.yaw,
            )
            start = MissionPlugin._continuous_navigation_joint_positions(previous, (wrapped,))[0]
            curve = SE2Segment(
                (start[0], start[1], start[2]),
                segment.length,
                segment.curvature,
                segment.rotation,
                segment.sample_count,
                tuple(
                    (local[0], local[1])
                    for x, y in segment.control_points
                    for local in (mapping.to_local((x, y, segment.start.yaw)),)
                ),
            )
            segments.append(curve)
            previous = curve.position(1.0)
        return tuple(segments)

    @staticmethod
    def _navigation_submission_paths(
        target: _MissionTargetState,
        planned_path: NavigationPath,
        source_positions: tuple[float, ...],
        source_base: WorldSE2,
    ) -> tuple[NavigationPath, tuple[tuple[float, ...], ...]]:
        """Preserve solver geometry and reject a moved physical start before submission."""

        if not planned_path.poses or len(planned_path.poses) != len(planned_path.directions):
            raise PluginContractError("Mission navigation submission requires aligned path evidence")
        first = planned_path.poses[0]
        if (
            math.hypot(first.x - source_base.x_m, first.y - source_base.y_m) > _NAVIGATION_HANDOFF_START_TOLERANCE
            or abs(
                math.atan2(
                    math.sin(first.yaw - source_base.yaw_rad),
                    math.cos(first.yaw - source_base.yaw_rad),
                )
            )
            > _NAVIGATION_HANDOFF_START_TOLERANCE
        ):
            raise _NavigationReplanRequired(
                "robot position or heading moved from the planned start: "
                f"planned=({first.x:.12g}, {first.y:.12g}, {first.yaw:.12g}), "
                f"current=({source_base.x_m:.12g}, {source_base.y_m:.12g}, "
                f"{source_base.yaw_rad:.12g})"
            )
        submission_navigation_path = planned_path
        wrapped_tail = tuple(
            MissionPlugin._navigation_joint_positions_for_pose(
                target,
                pose.x,
                pose.y,
                pose.yaw,
            )
            for pose in submission_navigation_path.poses
        )
        continuous_tail = MissionPlugin._continuous_navigation_joint_positions(
            source_positions,
            wrapped_tail,
        )
        submission_path = continuous_tail
        if len(submission_path) == 1:
            submission_path = (submission_path[0], submission_path[0])
        return submission_navigation_path, submission_path

    @staticmethod
    def _world_navigation_pose(
        target: _MissionTargetState,
        positions: tuple[float, ...],
    ) -> tuple[float, float, float]:
        embedded = target.descriptor.embedded_base_joints
        if (
            embedded is None
            or target.joint_ids != embedded.physical_joint_names
            or len(positions) != 3
            or any(not math.isfinite(value) for value in positions)
        ):
            raise PluginContractError(
                f"Mission navigation target {target.actor!r}/{target.group!r} has an invalid embedded-base state"
            )
        try:
            world = PlanarMapping((*target.spawn_xyz_m[:2], target.spawn_yaw)).to_parent(positions)
            return world[0], world[1], principal_yaw(world[2])
        except ValueError as error:
            raise PluginContractError(str(error)) from error

    @staticmethod
    def _joint_space(descriptor: ControlTargetDescriptor) -> ControlCommandSpaceDescriptor:
        matches = tuple(item for item in descriptor.command_spaces if item.command_space_id == "joint.position@1")
        if len(matches) != 1:
            raise PluginContractError(
                f"Mission target {descriptor.binding_role!r}/{descriptor.resource_group!r} "
                "must advertise exactly one joint.position@1 command space"
            )
        return matches[0]


class _BlueprintDriver:
    """Bind compiled nodes to the Mission's admitted public-service adapter."""

    def __init__(self, plugin: MissionPlugin, program: AdmittedBlueprint) -> None:
        self._plugin = plugin
        self._program = program

    def resources(self, node: BlueprintNode, config: Mapping[str, object]) -> tuple[str, ...]:
        if node.kind == 'simulation_wait':
            return ()
        if node.kind == "checkpoint":
            return ("checkpoint:world",)
        return self._plugin._blueprint_resources(self._program.for_node(node.scope[:1], node.id, config))

    async def execute(
        self,
        node: BlueprintNode,
        config: Mapping[str, object],
        invocation_id: str,
    ) -> Mapping[str, object]:
        if node.kind == 'simulation_wait':
            from .simulation_wait import wait_simulation_duration

            if self._plugin._simulation_wait_port is None:
                raise PluginContractError('Simulation wait evidence port was not prepared')
            return await wait_simulation_duration(
                self._plugin._simulation_wait_port,
                cast(float, config['duration_simulation_seconds']),
                timeout_s=cast(float, config['timeout_s']))
        if node.kind == "checkpoint":
            return await execute_checkpoint(self._plugin, node, config)
        entries = self._program.for_node(node.scope[:1], node.id, config)
        return await self._plugin._execute_blueprint_entries(node, entries, invocation_id)


__all__ = (
    "MissionExecutionState",
    "MissionExecutionSummary",
    "MissionGeometryResourceEvidence",
    "MissionPlugin",
    "MissionPluginState",
    "MissionWorldCaptureEvidence",
)
