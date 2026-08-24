"""Episode-scoped storage boundary used by the Scenario runtime."""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import StrEnum
from typing import Protocol

from fastsim_plugin_mission.runtime.control import (
    ControlAdapterPort,
    ExecutionReceipt,
    MotionExecutionOutcome,
    MotionExecutionStatus,
    ObservationAdapterPort,
    ObservationBasis,
    ObservationSnapshot,
    PoseResolutionAdapterPort,
    RecoveryAdapterPort,
    ScenarioCheckpoint,
    ScenarioMotionIntent,
    validate_control_result,
    validate_control_ticket,
    validate_observation_basis,
    validate_observation_snapshot,
)
from fastsim_plugin_mission.runtime.errors import RuntimeServiceError
from fastsim_plugin_mission.runtime.footprint import project_navigation_footprint
from fastsim_plugin_mission.runtime.geometry import (
    GeometryAdapterPort,
    GeometryAttachment,
    GeometryModelCache,
    GeometryPlanningSnapshot,
    GeometryServiceSnapshot,
    GeometrySnapshotError,
    build_geometry_snapshot_request,
    materialize_geometry_snapshot,
)
from fastsim_plugin_mission.task.ports.models import PoseResolutionRequest
from fastsim_plugin_mission.task.pose.models import PoseEntry
from fastsim_plugin_mission.task.result import Err, Ok, Result


@dataclass(frozen=True, slots=True)
class PlanningGeometryRequest:
    entity_ids: tuple[str, ...]
    robot_entity_id: str
    attachments: tuple[GeometryAttachment, ...] = ()
    navigation_footprint: bool = False


@dataclass(frozen=True, slots=True)
class RuntimeCaptureRequest:
    observation_channels: tuple[str, ...]
    geometry: PlanningGeometryRequest | None = None


@dataclass(frozen=True, slots=True)
class RuntimeCapture:
    observation: ObservationSnapshot
    geometry: GeometryPlanningSnapshot | None = None


class _ControlSubmissionPhase(StrEnum):
    IDLE = "idle"
    SUBMITTING = "submitting"
    ADMITTED = "admitted"
    WAITING = "waiting"
    UNRESOLVED = "unresolved"


class _RecoveryOperationPhase(StrEnum):
    IDLE = "idle"
    CREATING = "creating"
    RESTORING = "restoring"
    UNRESOLVED = "unresolved"


class ScenarioRuntimeStore(Protocol):
    """Only live-world boundary visible to the Task runtime."""

    async def capture(
        self,
        request: RuntimeCaptureRequest,
    ) -> Result[RuntimeCapture, RuntimeServiceError]: ...

    def resolve_pose(
        self,
        request: PoseResolutionRequest,
        capture: RuntimeCapture,
    ) -> Result[PoseEntry, RuntimeServiceError]: ...

    async def submit_control(
        self,
        intent: ScenarioMotionIntent,
    ) -> Result[ExecutionReceipt, RuntimeServiceError]: ...

    async def wait_control(
        self,
        receipt: ExecutionReceipt,
    ) -> Result[MotionExecutionOutcome, RuntimeServiceError]: ...

    async def cancel_active_control(
        self,
        behavior: str,
    ) -> Result[ExecutionReceipt | None, RuntimeServiceError]: ...

    async def create_recovery_snapshot(
        self,
    ) -> Result[ScenarioCheckpoint, RuntimeServiceError]: ...

    async def restore_recovery_snapshot(
        self,
        snapshot: ScenarioCheckpoint,
    ) -> Result[ObservationSnapshot, RuntimeServiceError]: ...


class ServiceBackedRuntimeStore:
    """Normalize legacy service ports behind the project-owned store API."""

    def __init__(
        self,
        *,
        observations: ObservationAdapterPort,
        geometry: GeometryAdapterPort | None,
        controls: ControlAdapterPort,
        recovery: RecoveryAdapterPort,
        poses: PoseResolutionAdapterPort,
    ) -> None:
        self._observations = observations
        self._geometry = geometry
        self._controls = controls
        self._recovery = recovery
        self._poses = poses
        self._geometry_cache = GeometryModelCache()
        self._generation: int | None = None
        self._last_capture_basis: ObservationBasis | None = None
        self._capture_in_flight = False
        self._active_receipt: ExecutionReceipt | None = None
        self._submission_phase = _ControlSubmissionPhase.IDLE
        self._recovery_phase = _RecoveryOperationPhase.IDLE
        self._stopping = False

    async def capture(
        self,
        request: RuntimeCaptureRequest,
    ) -> Result[RuntimeCapture, RuntimeServiceError]:
        if self._stopping:
            return self._error(
                "RUNTIME_STORE_STOPPING",
                "runtime storage no longer accepts live-world operations",
                "storage",
                operation="capture",
            )
        control_blocked = self._control_blocked("capture")
        if control_blocked is not None:
            return control_blocked
        recovery_blocked = self._recovery_blocked("capture")
        if recovery_blocked is not None:
            return recovery_blocked
        capture_blocked = self._capture_blocked("capture")
        if capture_blocked is not None:
            return capture_blocked
        if not isinstance(request, RuntimeCaptureRequest):
            return self._error(
                "CAPTURE_REQUEST_INVALID",
                "runtime storage received an invalid capture request",
                "storage",
                operation="capture",
            )
        valid_request = self._validate_capture_request(request)
        match valid_request:
            case Err(error):
                return Err(error)
            case Ok():
                pass
        self._last_capture_basis = None
        self._capture_in_flight = True
        captured = await self._capture_once(request)
        self._capture_in_flight = False
        return captured

    async def _capture_once(
        self,
        request: RuntimeCaptureRequest,
    ) -> Result[RuntimeCapture, RuntimeServiceError]:
        observed = await self._observations.next(request.observation_channels)
        if self._stopping:
            return self._error(
                "RUNTIME_STORE_STOPPING",
                "runtime storage stopped while capturing an observation",
                "storage",
                operation="capture_observation",
            )
        match observed:
            case Err(error):
                return Err(self._with_operation(error, "capture_observation"))
            case Ok(observation):
                pass
        validated = validate_observation_snapshot(observation)
        match validated:
            case Err(error):
                return Err(self._with_operation(error, "capture_observation"))
            case Ok():
                if not isinstance(observation, ObservationSnapshot):
                    self._stopping = True
                    return self._error(
                        "OBSERVATION_VALUE_INVALID",
                        "observation validation did not return a typed snapshot",
                        "observation",
                        operation="capture_observation",
                    )
        generation = observation.basis.generation
        if self._generation is None:
            self._geometry_cache = GeometryModelCache(generation=generation)
            self._generation = generation
        elif self._generation != generation:
            self._geometry_cache = GeometryModelCache(generation=generation)
            self._generation = generation
            self._stopping = True
            return self._error(
                "GENERATION_CHANGED",
                "runtime capture crossed a reset generation boundary",
                "storage",
                observation=observation,
                operation="capture",
            )
        geometry_request = request.geometry
        if geometry_request is None:
            self._last_capture_basis = observation.basis
            return Ok(RuntimeCapture(observation))
        geometry = await self._capture_geometry(observation, geometry_request)
        match geometry:
            case Err(error):
                return Err(error)
            case Ok(snapshot):
                self._last_capture_basis = observation.basis
                return Ok(RuntimeCapture(observation, snapshot))

    def resolve_pose(
        self,
        request: PoseResolutionRequest,
        capture: RuntimeCapture,
    ) -> Result[PoseEntry, RuntimeServiceError]:
        if self._stopping:
            return self._error(
                "RUNTIME_STORE_STOPPING",
                "runtime storage no longer resolves live poses",
                "storage",
                operation="resolve_pose",
            )
        control_blocked = self._control_blocked("resolve_pose")
        if control_blocked is not None:
            return control_blocked
        recovery_blocked = self._recovery_blocked("resolve_pose")
        if recovery_blocked is not None:
            return recovery_blocked
        capture_blocked = self._capture_blocked("resolve_pose")
        if capture_blocked is not None:
            return capture_blocked
        if not isinstance(capture, RuntimeCapture):
            return self._error(
                "POSE_CAPTURE_INVALID",
                "pose resolution requires a runtime capture",
                "pose",
                operation="resolve_pose",
            )
        if not isinstance(request, PoseResolutionRequest):
            return self._error(
                "POSE_REQUEST_INVALID",
                "pose resolution requires a typed request",
                "pose",
                operation="resolve_pose",
            )
        observation = capture.observation
        if self._last_capture_basis != observation.basis:
            return self._error(
                "POSE_CAPTURE_NOT_CURRENT",
                "pose resolution requires the latest successful runtime capture",
                "pose",
                observation=observation,
                operation="resolve_pose",
            )
        if request.state_revision != observation.basis.world_revision:
            return self._error(
                "POSE_CAPTURE_REVISION_MISMATCH",
                "pose request revision does not match its runtime capture",
                "pose",
                observation=observation,
                operation="resolve_pose",
            )
        resolved = self._poses.resolve_pose(request, observation)
        match resolved:
            case Err(error):
                return Err(self._with_operation(error, "resolve_pose"))
            case Ok(value):
                if not isinstance(value, PoseEntry):
                    return self._error(
                        "POSE_RESPONSE_INVALID",
                        "pose store returned an invalid value",
                        "pose",
                        observation=observation,
                        operation="resolve_pose",
                    )
                return Ok(value)

    async def submit_control(
        self,
        intent: ScenarioMotionIntent,
    ) -> Result[ExecutionReceipt, RuntimeServiceError]:
        if not isinstance(intent, ScenarioMotionIntent):
            return self._error(
                "CONTROL_INTENT_INVALID",
                "control submission requires a Scenario motion intent",
                "control",
                operation="submit_control",
            )
        valid_basis = validate_observation_basis(intent.based_on)
        match valid_basis:
            case Err(error):
                return Err(self._with_operation(error, "submit_control"))
            case Ok():
                pass
        if self._stopping:
            return self._error(
                "CONTROL_STORE_STOPPING",
                "control submission is disabled after stop begins",
                "control",
                observation_id=intent.based_on.observation_id,
                generation=intent.based_on.generation,
                world_revision=intent.based_on.world_revision,
                operation="submit_control",
            )
        recovery_blocked = self._recovery_blocked("submit_control")
        if recovery_blocked is not None:
            return recovery_blocked
        capture_blocked = self._capture_blocked("submit_control")
        if capture_blocked is not None:
            return capture_blocked
        if self._submission_phase is not _ControlSubmissionPhase.IDLE:
            ticket_id = (
                self._active_receipt.id
                if self._active_receipt is not None
                else None
            )
            return self._error(
                (
                    "CONTROL_SUBMISSION_IN_FLIGHT"
                    if self._submission_phase is _ControlSubmissionPhase.SUBMITTING
                    else "CONTROL_OUTCOME_UNKNOWN"
                ),
                "a previous control submission still requires reconciliation",
                "control",
                ticket_id=ticket_id,
                operation="submit_control",
                reconcile_required=True,
            )
        basis = self._last_capture_basis
        if basis is None:
            return self._error(
                "CONTROL_CAPTURE_REQUIRED",
                "control submission requires a successful runtime capture",
                "control",
                observation_id=intent.based_on.observation_id,
                generation=intent.based_on.generation,
                world_revision=intent.based_on.world_revision,
                operation="submit_control",
            )
        if intent.based_on != basis:
            return self._error(
                "CONTROL_CAPTURE_MISMATCH",
                "control intent does not use the latest runtime capture basis",
                "control",
                observation_id=intent.based_on.observation_id,
                generation=intent.based_on.generation,
                world_revision=intent.based_on.world_revision,
                operation="submit_control",
            )
        self._last_capture_basis = None
        self._submission_phase = _ControlSubmissionPhase.SUBMITTING
        submitted = await self._controls.submit(intent)
        match submitted:
            case Err(error):
                self._submission_phase = _ControlSubmissionPhase.UNRESOLVED
                return Err(
                    replace(
                        self._with_operation(error, "submit_control"),
                        reconcile_required=True,
                    )
                )
            case Ok(receipt):
                pass
        validated = validate_control_ticket(receipt)
        match validated:
            case Err(error):
                self._submission_phase = _ControlSubmissionPhase.UNRESOLVED
                return Err(
                    replace(
                        self._with_operation(error, "submit_control"),
                        reconcile_required=True,
                    )
                )
            case Ok():
                if not isinstance(receipt, ExecutionReceipt):
                    self._submission_phase = _ControlSubmissionPhase.UNRESOLVED
                    return self._error(
                        "CONTROL_TICKET_INVALID",
                        "control validation did not return an execution receipt",
                        "control",
                        operation="submit_control",
                        reconcile_required=True,
                    )
                self._active_receipt = receipt
                self._submission_phase = _ControlSubmissionPhase.ADMITTED
        if self._stopping:
            cancelled = await self._controls.cancel(receipt, "hold")
            match cancelled:
                case Err(error):
                    return Err(
                        replace(
                            self._with_operation(error, "cancel_control"),
                            ticket_id=receipt.id,
                            reconcile_required=True,
                        )
                    )
                case Ok():
                    return self._error(
                        "CONTROL_SUBMISSION_CANCELLED_DURING_STOP",
                        "control was admitted while stop was in progress",
                        "control",
                        ticket_id=receipt.id,
                        operation="submit_control",
                        reconcile_required=True,
                    )
        return Ok(receipt)

    async def wait_control(
        self,
        receipt: ExecutionReceipt,
    ) -> Result[MotionExecutionOutcome, RuntimeServiceError]:
        if not isinstance(receipt, ExecutionReceipt):
            return self._error(
                "CONTROL_TICKET_INVALID",
                "control wait requires an execution receipt",
                "control",
                operation="wait_control",
            )
        active = self._active_receipt
        if (
            self._submission_phase is _ControlSubmissionPhase.WAITING
            and active is not None
            and active.id == receipt.id
        ):
            return self._error(
                "CONTROL_WAIT_IN_PROGRESS",
                "control receipt already has an active wait operation",
                "control",
                ticket_id=receipt.id,
                operation="wait_control",
                reconcile_required=True,
            )
        if (
            self._submission_phase is _ControlSubmissionPhase.UNRESOLVED
            and active is not None
            and active.id == receipt.id
        ):
            return self._error(
                "CONTROL_OUTCOME_UNKNOWN",
                "control receipt requires authoritative reconciliation",
                "control",
                ticket_id=receipt.id,
                operation="wait_control",
                reconcile_required=True,
            )
        if (
            self._submission_phase is not _ControlSubmissionPhase.ADMITTED
            or active is None
            or active.id != receipt.id
        ):
            return self._error(
                "CONTROL_RECEIPT_NOT_ACTIVE",
                "control receipt is not the active storage submission",
                "control",
                ticket_id=receipt.id,
                operation="wait_control",
            )
        self._submission_phase = _ControlSubmissionPhase.WAITING
        waited = await self._controls.wait(receipt)
        match waited:
            case Err(error):
                self._submission_phase = _ControlSubmissionPhase.UNRESOLVED
                return Err(
                    replace(
                        self._with_operation(error, "wait_control"),
                        ticket_id=receipt.id,
                        reconcile_required=True,
                    )
                )
            case Ok(outcome):
                pass
        validated = validate_control_result(receipt, outcome)
        match validated:
            case Err(error):
                self._submission_phase = _ControlSubmissionPhase.UNRESOLVED
                return Err(
                    replace(
                        self._with_operation(error, "wait_control"),
                        reconcile_required=True,
                    )
                )
            case Ok():
                if not isinstance(outcome, MotionExecutionOutcome):
                    self._submission_phase = _ControlSubmissionPhase.UNRESOLVED
                    return self._error(
                        "CONTROL_RESULT_INVALID",
                        "control validation did not return an execution outcome",
                        "control",
                        ticket_id=receipt.id,
                        operation="wait_control",
                        reconcile_required=True,
                    )
        if outcome.status in {
            MotionExecutionStatus.ACCEPTED,
            MotionExecutionStatus.QUEUED,
            MotionExecutionStatus.RUNNING,
        }:
            self._submission_phase = _ControlSubmissionPhase.UNRESOLVED
            return self._error(
                "CONTROL_RESULT_NOT_TERMINAL",
                f"control wait returned non-terminal status {outcome.status.value!r}",
                "control",
                ticket_id=receipt.id,
                world_revision=outcome.state_revision,
                operation="wait_control",
                reconcile_required=True,
            )
        self._active_receipt = None
        self._submission_phase = _ControlSubmissionPhase.IDLE
        return Ok(outcome)

    async def cancel_active_control(
        self,
        behavior: str,
    ) -> Result[ExecutionReceipt | None, RuntimeServiceError]:
        self._stopping = True
        if not isinstance(behavior, str) or not behavior.strip():
            return self._error(
                "CONTROL_CANCEL_BEHAVIOR_INVALID",
                "control cancellation behavior must be a non-empty string",
                "control",
                operation="cancel_control",
                reconcile_required=(
                    self._submission_phase is not _ControlSubmissionPhase.IDLE
                    or self._recovery_phase is not _RecoveryOperationPhase.IDLE
                ),
            )
        recovery_blocked = self._recovery_blocked("cancel_active_control")
        if recovery_blocked is not None:
            return recovery_blocked
        receipt = self._active_receipt
        if self._submission_phase is _ControlSubmissionPhase.SUBMITTING:
            return self._error(
                "CONTROL_SUBMISSION_IN_FLIGHT",
                "control submission is unresolved while stop is in progress",
                "control",
                operation="cancel_control",
                reconcile_required=True,
            )
        if (
            self._submission_phase is _ControlSubmissionPhase.UNRESOLVED
            and receipt is None
        ):
            return self._error(
                "CONTROL_OUTCOME_UNKNOWN",
                "control admission may have succeeded but cannot be reconciled",
                "control",
                operation="cancel_control",
                reconcile_required=True,
            )
        if receipt is None:
            return Ok(None)
        cancelled = await self._controls.cancel(receipt, behavior)
        match cancelled:
            case Err(error):
                return Err(
                    replace(
                        self._with_operation(error, "cancel_control"),
                        ticket_id=receipt.id,
                        reconcile_required=True,
                    )
                )
            case Ok():
                if self._submission_phase is _ControlSubmissionPhase.IDLE:
                    return Ok(receipt)
                return self._error(
                    "CONTROL_RECONCILIATION_UNAVAILABLE",
                    "cancel was requested but the legacy port cannot query a terminal outcome",
                    "control",
                    ticket_id=receipt.id,
                    operation="cancel_control",
                    reconcile_required=True,
                )

    async def create_recovery_snapshot(
        self,
    ) -> Result[ScenarioCheckpoint, RuntimeServiceError]:
        if self._stopping:
            return self._error(
                "RUNTIME_STORE_STOPPING",
                "runtime storage no longer creates recovery checkpoints",
                "storage",
                operation="create_recovery_snapshot",
            )
        control_blocked = self._control_blocked("create_recovery_snapshot")
        if control_blocked is not None:
            return control_blocked
        recovery_blocked = self._recovery_blocked("create_recovery_snapshot")
        if recovery_blocked is not None:
            return recovery_blocked
        capture_blocked = self._capture_blocked("create_recovery_snapshot")
        if capture_blocked is not None:
            return capture_blocked
        self._last_capture_basis = None
        self._recovery_phase = _RecoveryOperationPhase.CREATING
        created = await self._recovery.create_snapshot()
        self._recovery_phase = _RecoveryOperationPhase.IDLE
        match created:
            case Err(error):
                return Err(self._with_operation(error, "create_recovery_snapshot"))
            case Ok(snapshot):
                if (
                    not isinstance(snapshot, ScenarioCheckpoint)
                    or not isinstance(snapshot.id, str)
                    or not snapshot.id.strip()
                ):
                    return self._error(
                        "RECOVERY_SNAPSHOT_INVALID",
                        "recovery store returned an invalid snapshot",
                        "recovery",
                        operation="create_recovery_snapshot",
                    )
                valid_basis = validate_observation_basis(snapshot.basis)
                match valid_basis:
                    case Err():
                        return self._error(
                            "RECOVERY_SNAPSHOT_INVALID",
                            "recovery checkpoint has an invalid observation basis",
                            "recovery",
                            operation="create_recovery_snapshot",
                        )
                    case Ok():
                        pass
                if (
                    self._generation is not None
                    and snapshot.basis.generation != self._generation
                ):
                    return self._error(
                        "RECOVERY_GENERATION_MISMATCH",
                        "recovery checkpoint belongs to another generation",
                        "recovery",
                        generation=snapshot.basis.generation,
                        operation="create_recovery_snapshot",
                    )
                if self._generation is None:
                    self._generation = snapshot.basis.generation
                    self._geometry_cache = GeometryModelCache(
                        generation=snapshot.basis.generation
                    )
                control_blocked = self._control_blocked(
                    "create_recovery_snapshot"
                )
                if control_blocked is not None:
                    return control_blocked
                if self._stopping:
                    return self._error(
                        "RUNTIME_STORE_STOPPING",
                        "runtime storage stopped while creating a recovery checkpoint",
                        "storage",
                        generation=snapshot.basis.generation,
                        world_revision=snapshot.basis.world_revision,
                        operation="create_recovery_snapshot",
                    )
                return Ok(snapshot)

    async def restore_recovery_snapshot(
        self,
        snapshot: ScenarioCheckpoint,
    ) -> Result[ObservationSnapshot, RuntimeServiceError]:
        if self._stopping:
            return self._error(
                "RUNTIME_STORE_STOPPING",
                "runtime storage no longer restores recovery checkpoints",
                "storage",
                operation="restore_recovery_snapshot",
            )
        control_blocked = self._control_blocked("restore_recovery_snapshot")
        if control_blocked is not None:
            return control_blocked
        recovery_blocked = self._recovery_blocked("restore_recovery_snapshot")
        if recovery_blocked is not None:
            return recovery_blocked
        capture_blocked = self._capture_blocked("restore_recovery_snapshot")
        if capture_blocked is not None:
            return capture_blocked
        self._last_capture_basis = None
        if not isinstance(snapshot, ScenarioCheckpoint):
            return self._error(
                "RECOVERY_SNAPSHOT_INVALID",
                "recovery restore requires a Scenario checkpoint",
                "recovery",
                operation="restore_recovery_snapshot",
            )
        valid_basis = validate_observation_basis(snapshot.basis)
        match valid_basis:
            case Err():
                return self._error(
                    "RECOVERY_SNAPSHOT_INVALID",
                    "recovery checkpoint has an invalid observation basis",
                    "recovery",
                    operation="restore_recovery_snapshot",
                )
            case Ok():
                pass
        if (
            self._generation is not None
            and snapshot.basis.generation != self._generation
        ):
            return self._error(
                "RECOVERY_GENERATION_MISMATCH",
                "recovery checkpoint belongs to another generation",
                "recovery",
                generation=snapshot.basis.generation,
                operation="restore_recovery_snapshot",
            )
        self._recovery_phase = _RecoveryOperationPhase.RESTORING
        restored = await self._recovery.restore_snapshot(snapshot)
        match restored:
            case Err(error):
                self._recovery_phase = _RecoveryOperationPhase.UNRESOLVED
                self._stopping = True
                return Err(
                    replace(
                        self._with_operation(
                            error,
                            "restore_recovery_snapshot",
                        ),
                        reconcile_required=True,
                    )
                )
            case Ok(observation):
                pass
        validated = validate_observation_snapshot(observation)
        match validated:
            case Err(error):
                self._recovery_phase = _RecoveryOperationPhase.UNRESOLVED
                self._stopping = True
                return Err(
                    replace(
                        self._with_operation(
                            error,
                            "restore_recovery_snapshot",
                        ),
                        reconcile_required=True,
                    )
                )
            case Ok():
                if not isinstance(observation, ObservationSnapshot):
                    self._recovery_phase = _RecoveryOperationPhase.UNRESOLVED
                    self._stopping = True
                    return self._error(
                        "OBSERVATION_VALUE_INVALID",
                        "recovery validation did not return a typed snapshot",
                        "recovery",
                        operation="restore_recovery_snapshot",
                        reconcile_required=True,
                    )
        self._recovery_phase = _RecoveryOperationPhase.IDLE
        if observation.basis.generation != snapshot.basis.generation:
            self._generation = observation.basis.generation
            self._geometry_cache = GeometryModelCache(
                generation=observation.basis.generation
            )
            self._stopping = True
            return self._error(
                "GENERATION_CHANGED",
                "recovery result belongs to another reset generation",
                "storage",
                observation=observation,
                operation="restore_recovery_snapshot",
            )
        generation = observation.basis.generation
        if self._generation is None:
            self._generation = generation
            self._geometry_cache = GeometryModelCache(generation=generation)
        elif self._generation != generation:
            self._generation = generation
            self._geometry_cache = GeometryModelCache(generation=generation)
            self._stopping = True
            return self._error(
                "GENERATION_CHANGED",
                "recovery crossed a reset generation boundary",
                "storage",
                observation=observation,
                operation="restore_recovery_snapshot",
            )
        self._last_capture_basis = None
        if self._stopping:
            return self._error(
                "RECOVERY_COMPLETED_DURING_STOP",
                "recovery restore completed after runtime stop began",
                "recovery",
                observation=observation,
                operation="restore_recovery_snapshot",
            )
        return Ok(observation)

    async def _capture_geometry(
        self,
        observation: ObservationSnapshot,
        geometry_request: PlanningGeometryRequest,
    ) -> Result[GeometryPlanningSnapshot, RuntimeServiceError]:
        if self._stopping:
            return self._error(
                "RUNTIME_STORE_STOPPING",
                "runtime storage stopped before geometry capture",
                "storage",
                observation=observation,
                operation="capture_geometry",
            )
        geometry_port = self._geometry
        if geometry_port is None:
            return self._error(
                "GEOMETRY_SERVICE_REQUIRED",
                "profiled Motion planning requires a geometry store",
                "geometry",
                observation=observation,
                operation="capture_geometry",
            )
        request_result = build_geometry_snapshot_request(
            observation_id=observation.basis.observation_id,
            generation=observation.basis.generation,
            source_revision=observation.basis.world_revision,
            entity_ids=geometry_request.entity_ids,
            cache=self._geometry_cache,
        )
        match request_result:
            case Err(error):
                return Err(self._geometry_error(error, observation))
            case Ok(request):
                pass
        captured = await geometry_port.snapshot(request)
        if self._stopping:
            return self._error(
                "RUNTIME_STORE_STOPPING",
                "runtime storage stopped while capturing geometry",
                "storage",
                observation=observation,
                operation="capture_geometry",
            )
        match captured:
            case Err(service_error):
                return Err(
                    self._with_operation(service_error, "capture_geometry")
                )
            case Ok(GeometryServiceSnapshot() as response):
                pass
            case Ok():
                return self._error(
                    "GEOMETRY_RESPONSE_INVALID",
                    "geometry store returned an invalid snapshot value",
                    "geometry",
                    observation=observation,
                    operation="capture_geometry",
                )
        materialized = materialize_geometry_snapshot(
            request,
            response,
            self._geometry_cache,
            robot_entity_id=geometry_request.robot_entity_id,
            attachments=geometry_request.attachments,
        )
        match materialized:
            case Err(snapshot_error):
                return Err(self._geometry_error(snapshot_error, observation))
            case Ok(update):
                pass
        snapshot = update.snapshot
        if geometry_request.navigation_footprint:
            projected = project_navigation_footprint(snapshot)
            match projected:
                case Err(projection_error):
                    return self._error(
                        "GEOMETRY_FOOTPRINT_"
                        f"{projection_error.code.value.upper()}",
                        projection_error.message,
                        "geometry",
                        observation=observation,
                        operation="project_navigation_footprint",
                    )
                case Ok(value):
                    snapshot = value
        self._geometry_cache = update.cache
        return Ok(snapshot)

    @staticmethod
    def _validate_capture_request(
        request: RuntimeCaptureRequest,
    ) -> Result[None, RuntimeServiceError]:
        channels = request.observation_channels
        geometry = request.geometry
        if (
            not isinstance(channels, tuple)
            or any(
                not isinstance(channel, str) or not channel.strip()
                for channel in channels
            )
            or len(channels) != len(set(channels))
            or (
                geometry is not None
                and not isinstance(geometry, PlanningGeometryRequest)
            )
            or (
                isinstance(geometry, PlanningGeometryRequest)
                and (
                    not isinstance(geometry.entity_ids, tuple)
                    or not geometry.entity_ids
                    or any(
                        not isinstance(entity_id, str)
                        or not entity_id.strip()
                        for entity_id in geometry.entity_ids
                    )
                    or len(geometry.entity_ids) != len(set(geometry.entity_ids))
                    or not isinstance(geometry.robot_entity_id, str)
                    or not geometry.robot_entity_id.strip()
                    or not isinstance(geometry.attachments, tuple)
                    or any(
                        not isinstance(attachment, GeometryAttachment)
                        for attachment in geometry.attachments
                    )
                    or not isinstance(geometry.navigation_footprint, bool)
                )
            )
        ):
            return Err(
                RuntimeServiceError(
                    code="CAPTURE_REQUEST_INVALID",
                    message="runtime capture requires unique observation channels",
                    origin="storage",
                    operation="capture",
                )
            )
        return Ok(None)

    @staticmethod
    def _with_operation(
        error: RuntimeServiceError,
        operation: str,
    ) -> RuntimeServiceError:
        return replace(error, operation=error.operation or operation)

    def _control_blocked(
        self,
        operation: str,
    ) -> Err[RuntimeServiceError] | None:
        if self._submission_phase is _ControlSubmissionPhase.IDLE:
            return None
        return self._error(
            (
                "CONTROL_SUBMISSION_IN_FLIGHT"
                if self._submission_phase is _ControlSubmissionPhase.SUBMITTING
                else "CONTROL_OUTCOME_UNKNOWN"
            ),
            "runtime storage requires a terminal control outcome before live-world reuse",
            "control",
            ticket_id=(
                self._active_receipt.id
                if self._active_receipt is not None
                else None
            ),
            operation=operation,
            reconcile_required=True,
        )

    def _recovery_blocked(
        self,
        operation: str,
    ) -> Err[RuntimeServiceError] | None:
        phase = self._recovery_phase
        if phase is _RecoveryOperationPhase.IDLE:
            return None
        return self._error(
            (
                "RECOVERY_OUTCOME_UNKNOWN"
                if phase is _RecoveryOperationPhase.UNRESOLVED
                else "RECOVERY_OPERATION_IN_FLIGHT"
            ),
            (
                "recovery outcome requires authoritative reconciliation"
                if phase is _RecoveryOperationPhase.UNRESOLVED
                else f"recovery {phase.value} operation is still in flight"
            ),
            "recovery",
            operation=operation,
            reconcile_required=True,
        )

    def _capture_blocked(
        self,
        operation: str,
    ) -> Err[RuntimeServiceError] | None:
        if not self._capture_in_flight:
            return None
        return self._error(
            "CAPTURE_OPERATION_IN_FLIGHT",
            "an exact-revision runtime capture is still in flight",
            "storage",
            operation=operation,
        )

    @staticmethod
    def _geometry_error(
        error: GeometrySnapshotError,
        observation: ObservationSnapshot,
    ) -> RuntimeServiceError:
        return RuntimeServiceError(
            code=f"GEOMETRY_{error.code.value.upper()}",
            message=error.message,
            origin="geometry",
            observation_id=observation.basis.observation_id,
            generation=observation.basis.generation,
            world_revision=(
                error.source_revision
                if error.source_revision is not None
                else observation.basis.world_revision
            ),
            operation="capture_geometry",
        )

    @staticmethod
    def _error(
        code: str,
        message: str,
        origin: str,
        *,
        observation: ObservationSnapshot | None = None,
        observation_id: int | str | None = None,
        generation: int | None = None,
        world_revision: int | str | None = None,
        ticket_id: str | None = None,
        operation: str | None = None,
        reconcile_required: bool = False,
    ) -> Err[RuntimeServiceError]:
        basis = observation.basis if observation is not None else None
        return Err(
            RuntimeServiceError(
                code=code,
                message=message,
                origin=origin,
                observation_id=(
                    basis.observation_id if basis is not None else observation_id
                ),
                generation=basis.generation if basis is not None else generation,
                world_revision=(
                    basis.world_revision if basis is not None else world_revision
                ),
                ticket_id=ticket_id,
                operation=operation,
                reconcile_required=reconcile_required,
            )
        )


__all__ = [
    "PlanningGeometryRequest",
    "RuntimeCapture",
    "RuntimeCaptureRequest",
    "ScenarioRuntimeStore",
    "ServiceBackedRuntimeStore",
]
