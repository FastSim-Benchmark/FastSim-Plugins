"""Task-owned physical-facts to ordinary UniSolver request conversion."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum
from types import MappingProxyType

from fastsim_plugin_mission.task.ports.kinematics import (
    PhysicalRobotModel,
    PhysicalRobotSnapshot,
    validate_physical_robot_model,
)
from fastsim_plugin_mission.task.ports.models import StateRevision
from fastsim_plugin_mission.task.ports.simulator import ProjectedMotionAdmissionPort
from fastsim_plugin_mission.task.result import Err, Ok, Result
from fastsim_plugin_mission.task.solver.environment_digest import planning_environment_digest
from fastsim_plugin_mission.task.solver.models import (
    PlanningSnapshotError,
    TaskPhysicalPlanningSnapshot,
    TaskPhysicalPlanningSnapshotProvider,
    TaskPhysicalPlanningSnapshotRequest,
    TaskProjectionBinding,
    TaskProjectionSafetyAttestation,
    TaskProjectionSafetyEvidenceError,
    TaskProjectionSafetyEvidenceProvider,
    TaskProjectionSafetyEvidenceRequest,
    TaskSolverConfiguration,
    TaskSolverModelDescriptor,
    TaskSolverReferenceLink,
)
from fastsim_plugin_mission.task.solver.projection import (
    CarrierMode,
    CompiledProjectionSpec,
    PeriodicJointLift,
    PeriodicTurnIntent,
    PhysicalJointTrajectory,
    ProjectionCapabilities,
    ProjectionContext,
    ProjectionDefinition,
    ProjectionError,
    ProjectionKind,
    SolverJointTrajectory,
    compile_projection,
    project_robot_state,
    restore_trajectory,
)
from fastsim_plugin_mission.task.unisolver import (
    ArmPlanningContext,
    ArmSolverModelDescriptor,
    CollisionWorld,
    JointState,
    JointTrajectory,
    RobotAttachmentState,
    RobotRootState,
    Transform,
    UniSolverSession,
)
from fastsim_plugin_mission.task.unisolver import (
    Err as SolverErr,
)
from fastsim_plugin_mission.task.unisolver import (
    Ok as SolverOk,
)

ProjectionBindingKey = tuple[str, str, str]


class ProjectingPlannerErrorCode(StrEnum):
    CONFIGURATION_INVALID = "configuration_invalid"
    PHYSICAL_PROVIDER_REQUIRED = "physical_provider_required"
    PHYSICAL_MODEL_UNAVAILABLE = "physical_model_unavailable"
    PHYSICAL_MODEL_MISMATCH = "physical_model_mismatch"
    SOLVER_MODEL_MISMATCH = "solver_model_mismatch"
    PROJECTION_COMPILE_FAILED = "projection_compile_failed"
    PROJECTION_SAFETY_EVIDENCE_REQUIRED = "projection_safety_evidence_required"
    PLANNED_EXECUTION_UNSUPPORTED = "planned_execution_unsupported"
    SNAPSHOT_UNAVAILABLE = "snapshot_unavailable"
    SNAPSHOT_INVALID = "snapshot_invalid"
    PROJECTION_FAILED = "projection_failed"
    RESTORE_FAILED = "restore_failed"


@dataclass(frozen=True, slots=True)
class ProjectingPlannerError:
    code: ProjectingPlannerErrorCode
    message: str
    operation: str
    binding: ProjectionBindingKey | None = None
    source_revision: StateRevision | None = None
    provider_error: PlanningSnapshotError | None = None
    safety_evidence_error: TaskProjectionSafetyEvidenceError | None = None
    projection_error: ProjectionError | None = None


@dataclass(frozen=True, slots=True)
class PreparedProjectionBinding:
    """One immutable projection selected before Task execution starts."""

    profile: str
    robot: str
    arm: str
    solver_model: TaskSolverModelDescriptor
    spec: CompiledProjectionSpec
    capabilities: ProjectionCapabilities
    safety_attestation: TaskProjectionSafetyAttestation | None

    @property
    def key(self) -> ProjectionBindingKey:
        return (self.profile, self.robot, self.arm)


@dataclass(frozen=True, slots=True)
class ProjectedArmInputs:
    """Ordinary UniSolver inputs plus the middle-layer inverse context."""

    sequence: int
    arm_context: ArmPlanningContext
    start_state: JointState
    projection: PreparedProjectionBinding
    restore_context: ProjectionContext
    planning_environment_digest: str


def _error(
    code: ProjectingPlannerErrorCode,
    message: str,
    operation: str,
    *,
    binding: ProjectionBindingKey | None = None,
    source_revision: StateRevision | None = None,
    provider_error: PlanningSnapshotError | None = None,
    safety_evidence_error: TaskProjectionSafetyEvidenceError | None = None,
    projection_error: ProjectionError | None = None,
) -> Err[ProjectingPlannerError]:
    return Err(
        ProjectingPlannerError(
            code=code,
            message=message,
            operation=operation,
            binding=binding,
            source_revision=source_revision,
            provider_error=provider_error,
            safety_evidence_error=safety_evidence_error,
            projection_error=projection_error,
        )
    )


def _valid_name(value: object) -> bool:
    return isinstance(value, str) and bool(value.strip())


def _valid_sha256(value: object) -> bool:
    return (
        isinstance(value, str)
        and len(value) == 64
        and all(character in "0123456789abcdef" for character in value)
    )


def _valid_solver_model(value: object) -> bool:
    return (
        isinstance(value, TaskSolverModelDescriptor)
        and _valid_name(value.solver_model_id)
        and _valid_sha256(value.solver_model_sha256)
        and _valid_sha256(value.physical_model_sha256)
        and _valid_name(value.solver_root_link)
        and isinstance(value.joint_names, tuple)
        and bool(value.joint_names)
        and all(_valid_name(name) for name in value.joint_names)
        and len(value.joint_names) == len(set(value.joint_names))
        and isinstance(value.reference_links, tuple)
        and bool(value.reference_links)
        and all(
            isinstance(reference, TaskSolverReferenceLink)
            and _valid_name(reference.link_id)
            and isinstance(reference.solver_root_to_link_neutral, Transform)
            for reference in value.reference_links
        )
        and len(value.reference_links)
        == len({reference.link_id for reference in value.reference_links})
    )


def _transforms_equivalent(first: Transform, second: Transform) -> bool:
    position_close = all(
        abs(left - right) <= 1e-9
        for left, right in zip(first.position, second.position, strict=False)
    )
    quaternion_close = all(
        abs(left - right) <= 1e-9
        for left, right in zip(first.quaternion, second.quaternion, strict=False)
    )
    quaternion_negated = all(
        abs(left + right) <= 1e-9
        for left, right in zip(first.quaternion, second.quaternion, strict=False)
    )
    return position_close and (quaternion_close or quaternion_negated)


def _solver_model_lock_matches(
    expected: TaskSolverModelDescriptor,
    actual: ArmSolverModelDescriptor,
) -> bool:
    return (
        expected.solver_model_id == actual.model_id
        and expected.solver_model_sha256 == actual.model_sha256
        and expected.solver_root_link == actual.root_link
        and expected.joint_names == actual.joint_names
        and len(expected.reference_links) == len(actual.reference_links)
        and all(
            expected_reference.link_id == actual_reference.link_id
            and _transforms_equivalent(
                expected_reference.solver_root_to_link_neutral,
                actual_reference.solver_root_to_link_neutral,
            )
            for expected_reference, actual_reference in zip(
                expected.reference_links,
                actual.reference_links, strict=False,
            )
        )
    )


def _valid_safety_attestation(value: object) -> bool:
    return (
        isinstance(value, TaskProjectionSafetyAttestation)
        and _valid_name(value.profile)
        and _valid_name(value.robot_instance_id)
        and _valid_name(value.arm)
        and _valid_sha256(value.physical_model_sha256)
        and _valid_name(value.solver_model_id)
        and _valid_sha256(value.solver_model_sha256)
        and _valid_name(value.reference_link)
        and isinstance(value.carrier_joint_ids, tuple)
        and all(_valid_name(joint_id) for joint_id in value.carrier_joint_ids)
        and len(value.carrier_joint_ids) == len(set(value.carrier_joint_ids))
        and _valid_sha256(value.projection_spec_digest)
        and type(value.carrier_prefix_preserved) is bool
        and type(value.collision_geometry_preserved) is bool
    )


def _attestation_matches_request(
    attestation: TaskProjectionSafetyAttestation,
    request: TaskProjectionSafetyEvidenceRequest,
) -> bool:
    return (
        attestation.profile == request.profile
        and attestation.robot_instance_id == request.robot_instance_id
        and attestation.arm == request.arm
        and attestation.physical_model_sha256 == request.physical_model_sha256
        and attestation.solver_model_id == request.solver_model_id
        and attestation.solver_model_sha256 == request.solver_model_sha256
        and attestation.reference_link == request.reference_link
        and attestation.carrier_joint_ids == request.carrier_joint_ids
        and attestation.projection_spec_digest == request.projection_spec_digest
    )


def prepare_projection_bindings(
    configuration: TaskSolverConfiguration,
    session: UniSolverSession,
    provider: TaskPhysicalPlanningSnapshotProvider | None,
    admission: ProjectedMotionAdmissionPort | None,
    safety_evidence_provider: TaskProjectionSafetyEvidenceProvider | None,
) -> Result[Mapping[ProjectionBindingKey, PreparedProjectionBinding], ProjectingPlannerError]:
    """Compile every configured projection without falling back to legacy state."""

    if (
        not isinstance(configuration, TaskSolverConfiguration)
        or not isinstance(session, UniSolverSession)
        or (
            admission is not None
            and not isinstance(admission, ProjectedMotionAdmissionPort)
        )
        or (
            safety_evidence_provider is not None
            and not isinstance(
                safety_evidence_provider,
                TaskProjectionSafetyEvidenceProvider,
            )
        )
    ):
        return _error(
            ProjectingPlannerErrorCode.CONFIGURATION_INVALID,
            "projection preparation requires typed Task configuration and UniSolver session",
            "prepare_projection_bindings",
        )
    if not configuration.projections:
        return Ok(MappingProxyType({}))
    if provider is None:
        return _error(
            ProjectingPlannerErrorCode.PHYSICAL_PROVIDER_REQUIRED,
            "projected solver profiles require a physical planning snapshot provider",
            "prepare_projection_bindings",
        )
    if admission is None:
        return _error(
            ProjectingPlannerErrorCode.PROJECTION_SAFETY_EVIDENCE_REQUIRED,
            "every projected binding requires an atomic runtime admission authority",
            "prepare_projection_bindings",
        )
    profiles = {profile.name: profile for profile in configuration.profiles}
    solvers = {solver.key: solver for solver in configuration.solvers}
    prepared: dict[ProjectionBindingKey, PreparedProjectionBinding] = {}
    physical_models: dict[str, PhysicalRobotModel] = {}
    backend_models: dict[str, ArmSolverModelDescriptor] = {}
    robots_by_solver: dict[str, set[str]] = {}
    for binding in configuration.projections:
        if not isinstance(binding, TaskProjectionBinding):
            return _error(
                ProjectingPlannerErrorCode.CONFIGURATION_INVALID,
                "projection bindings must contain TaskProjectionBinding values",
                "prepare_projection_bindings",
            )
        key = (binding.profile, binding.robot, binding.arm)
        if (
            any(not _valid_name(value) for value in key)
            or key in prepared
        ):
            return _error(
                ProjectingPlannerErrorCode.CONFIGURATION_INVALID,
                "projection binding keys must be unique non-empty profile/robot/arm values",
                "prepare_projection_bindings",
                binding=key,
            )
        profile = profiles.get(binding.profile)
        solver = solvers.get(profile.arm_solver_key) if profile is not None else None
        model_descriptor = solver.model if solver is not None else None
        if (
            profile is None
            or solver is None
            or not isinstance(model_descriptor, TaskSolverModelDescriptor)
            or not _valid_solver_model(model_descriptor)
        ):
            return _error(
                ProjectingPlannerErrorCode.CONFIGURATION_INVALID,
                "projection binding requires a profile with a typed solver model descriptor",
                "prepare_projection_bindings",
                binding=key,
            )
        if not isinstance(binding.definition, ProjectionDefinition):
            return _error(
                ProjectingPlannerErrorCode.CONFIGURATION_INVALID,
                "projection binding requires a typed ProjectionDefinition",
                "prepare_projection_bindings",
                binding=key,
            )
        backend_model = backend_models.get(solver.key)
        if backend_model is None:
            backend_model_result = session.arm_model_descriptor(solver.key)
            match backend_model_result:
                case SolverErr(backend_error):
                    return _error(
                        ProjectingPlannerErrorCode.SOLVER_MODEL_MISMATCH,
                        backend_error.message,
                        "prepare_projection_bindings",
                        binding=key,
                    )
                case SolverOk(backend_model):
                    pass
                case _:
                    return _error(
                        ProjectingPlannerErrorCode.SOLVER_MODEL_MISMATCH,
                        "arm backend returned an invalid model descriptor Result",
                        "prepare_projection_bindings",
                        binding=key,
                    )
            backend_models[solver.key] = backend_model
        if not _solver_model_lock_matches(model_descriptor, backend_model):
            return _error(
                ProjectingPlannerErrorCode.SOLVER_MODEL_MISMATCH,
                "configured solver model lock does not match the loaded arm backend model",
                "prepare_projection_bindings",
                binding=key,
            )
        solver_robots = robots_by_solver.setdefault(solver.key, set())
        if (
            binding.robot not in solver_robots
            and bool(solver_robots)
            and not backend_model.multi_robot_isolation
        ):
            return _error(
                ProjectingPlannerErrorCode.SOLVER_MODEL_MISMATCH,
                "one arm solver key cannot bind multiple robot instances without backend isolation",
                "prepare_projection_bindings",
                binding=key,
            )
        solver_robots.add(binding.robot)
        if binding.definition.carrier_mode is CarrierMode.PLANNED:
            return _error(
                ProjectingPlannerErrorCode.PLANNED_EXECUTION_UNSUPPORTED,
                "planned carrier execution requires atomic coordinated base and arm "
                "control with authenticated periodic lift and turn intent",
                "prepare_projection_bindings",
                binding=key,
            )
        physical_model = physical_models.get(binding.robot)
        if physical_model is None:
            model_result = provider.physical_robot_model(binding.robot)
            match model_result:
                case Err(provider_error) if isinstance(
                    provider_error,
                    PlanningSnapshotError,
                ):
                    return _error(
                        ProjectingPlannerErrorCode.PHYSICAL_MODEL_UNAVAILABLE,
                        provider_error.message,
                        "prepare_projection_bindings",
                        binding=key,
                        provider_error=provider_error,
                    )
                case Ok(physical_model):
                    pass
                case _:
                    return _error(
                        ProjectingPlannerErrorCode.PHYSICAL_MODEL_UNAVAILABLE,
                        "physical model provider returned an invalid Result value",
                        "prepare_projection_bindings",
                        binding=key,
                    )
            model_validation = validate_physical_robot_model(physical_model)
            match model_validation:
                case Err(model_error):
                    return _error(
                        ProjectingPlannerErrorCode.PHYSICAL_MODEL_MISMATCH,
                        model_error.message,
                        "prepare_projection_bindings",
                        binding=key,
                    )
                case Ok(physical_model):
                    physical_models[binding.robot] = physical_model
        if physical_model.token.sha256 != model_descriptor.physical_model_sha256:
            return _error(
                ProjectingPlannerErrorCode.PHYSICAL_MODEL_MISMATCH,
                "physical model digest does not match the selected solver model contract",
                "prepare_projection_bindings",
                binding=key,
            )
        solver_references = tuple(
            reference
            for reference in backend_model.reference_links
            if reference.link_id == binding.definition.reference_link
        )
        if len(solver_references) != 1:
            return _error(
                ProjectingPlannerErrorCode.SOLVER_MODEL_MISMATCH,
                "loaded arm backend model does not publish the selected reference link",
                "prepare_projection_bindings",
                binding=key,
            )
        compile_result = compile_projection(
            binding.definition,
            physical_model,
            backend_model.joint_names,
            solver_references[0].solver_root_to_link_neutral,
        )
        match compile_result:
            case Err(projection_error):
                return _error(
                    ProjectingPlannerErrorCode.PROJECTION_COMPILE_FAILED,
                    projection_error.message,
                    "prepare_projection_bindings",
                    binding=key,
                    projection_error=projection_error,
                )
            case Ok(spec):
                pass
        safety_attestation: TaskProjectionSafetyAttestation | None = None
        if spec.kind is not ProjectionKind.IDENTITY:
            if safety_evidence_provider is None:
                return _error(
                    ProjectingPlannerErrorCode.PROJECTION_SAFETY_EVIDENCE_REQUIRED,
                    "non-identity projection requires trusted static safety evidence",
                    "prepare_projection_bindings",
                    binding=key,
                )
            evidence_request = TaskProjectionSafetyEvidenceRequest(
                profile=binding.profile,
                robot_instance_id=binding.robot,
                arm=binding.arm,
                physical_model_sha256=physical_model.token.sha256,
                solver_model_id=backend_model.model_id,
                solver_model_sha256=backend_model.model_sha256,
                reference_link=binding.definition.reference_link,
                carrier_joint_ids=spec.carrier_joint_ids,
                projection_spec_digest=spec.spec_digest,
            )
            evidence_result = safety_evidence_provider.projection_safety_evidence(
                evidence_request
            )
            match evidence_result:
                case Err(evidence_error) if isinstance(
                    evidence_error,
                    TaskProjectionSafetyEvidenceError,
                ):
                    return _error(
                        ProjectingPlannerErrorCode.PROJECTION_SAFETY_EVIDENCE_REQUIRED,
                        evidence_error.message,
                        "prepare_projection_bindings",
                        binding=key,
                        safety_evidence_error=evidence_error,
                    )
                case Err():
                    return _error(
                        ProjectingPlannerErrorCode.PROJECTION_SAFETY_EVIDENCE_REQUIRED,
                        "static safety provider returned an invalid error value",
                        "prepare_projection_bindings",
                        binding=key,
                    )
                case Ok(safety_attestation):
                    pass
                case _:
                    return _error(
                        ProjectingPlannerErrorCode.PROJECTION_SAFETY_EVIDENCE_REQUIRED,
                        "static safety provider returned an invalid Result value",
                        "prepare_projection_bindings",
                        binding=key,
                    )
            if (
                not _valid_safety_attestation(safety_attestation)
                or not _attestation_matches_request(
                    safety_attestation,
                    evidence_request,
                )
            ):
                return _error(
                    ProjectingPlannerErrorCode.PROJECTION_SAFETY_EVIDENCE_REQUIRED,
                    "static safety attestation does not match the compiled projection identity",
                    "prepare_projection_bindings",
                    binding=key,
                )
            if (
                not safety_attestation.carrier_prefix_preserved
                or not safety_attestation.collision_geometry_preserved
            ):
                return _error(
                    ProjectingPlannerErrorCode.PROJECTION_SAFETY_EVIDENCE_REQUIRED,
                    "static safety attestation does not preserve the carrier prefix and collision geometry",
                    "prepare_projection_bindings",
                    binding=key,
                )
        capabilities = ProjectionCapabilities(
            carrier_prefix_preserved=(
                safety_attestation.carrier_prefix_preserved
                if safety_attestation is not None
                else False
            ),
            frozen_carrier_hold=True,
        )
        prepared[key] = PreparedProjectionBinding(
            profile=binding.profile,
            robot=binding.robot,
            arm=binding.arm,
            solver_model=model_descriptor,
            spec=spec,
            capabilities=capabilities,
            safety_attestation=safety_attestation,
        )
    return Ok(MappingProxyType(prepared))


def capture_projected_arm_inputs(
    provider: TaskPhysicalPlanningSnapshotProvider,
    prepared: PreparedProjectionBinding,
    source_revision: StateRevision,
    request_id: str,
    *,
    periodic_lifts: tuple[PeriodicJointLift, ...] = (),
) -> Result[ProjectedArmInputs, ProjectingPlannerError]:
    """Capture physical facts and produce one ordinary arm planning context.

    Periodic lifts are explicit middleware facts, never inferred from wrapped
    simulator coordinates.
    """

    key = prepared.key
    capture_result = provider.physical_planning_snapshot(
        TaskPhysicalPlanningSnapshotRequest(
            source_revision=source_revision,
            robot_instance_id=prepared.robot,
            reference_link=prepared.spec.definition.reference_link,
        )
    )
    match capture_result:
        case Err(provider_error) if isinstance(
            provider_error,
            PlanningSnapshotError,
        ):
            return _error(
                ProjectingPlannerErrorCode.SNAPSHOT_UNAVAILABLE,
                provider_error.message,
                "capture_projected_arm_inputs",
                binding=key,
                source_revision=source_revision,
                provider_error=provider_error,
            )
        case Ok(capture):
            pass
        case _:
            return _error(
                ProjectingPlannerErrorCode.SNAPSHOT_UNAVAILABLE,
                "physical snapshot provider returned an invalid Result value",
                "capture_projected_arm_inputs",
                binding=key,
                source_revision=source_revision,
            )
    if (
        not isinstance(capture, TaskPhysicalPlanningSnapshot)
        or capture.source_revision != source_revision
        or isinstance(capture.sequence, bool)
        or not isinstance(capture.sequence, int)
        or capture.sequence < 0
        or not isinstance(capture.physical_robots, PhysicalRobotSnapshot)
        or capture.physical_robots.world_revision != source_revision
        or not isinstance(capture.collision_world, CollisionWorld)
        or capture.collision_world.revision != capture.sequence
        or not isinstance(capture.attachments, RobotAttachmentState)
        or capture.attachments.revision != capture.sequence
        or capture.attachments.robot_id != prepared.robot
    ):
        return _error(
            ProjectingPlannerErrorCode.SNAPSHOT_INVALID,
            "physical planning snapshot does not match its exact source and sequence basis",
            "capture_projected_arm_inputs",
            binding=key,
            source_revision=source_revision,
        )
    projection_result = project_robot_state(
        request_id,
        capture.physical_robots,
        prepared.robot,
        prepared.spec,
        capabilities=prepared.capabilities,
        periodic_lifts=periodic_lifts,
    )
    match projection_result:
        case Err(projection_error):
            return _error(
                ProjectingPlannerErrorCode.PROJECTION_FAILED,
                projection_error.message,
                "capture_projected_arm_inputs",
                binding=key,
                source_revision=source_revision,
                projection_error=projection_error,
            )
        case Ok(envelope):
            pass
    state = envelope.planning_state
    if (
        capture.collision_world.frame_id != state.root_world_pose.frame_id
        or any(
            attachment.object_id
            not in {item.object_id for item in capture.collision_world.objects}
            for attachment in capture.attachments.attachments
        )
    ):
        return _error(
            ProjectingPlannerErrorCode.SNAPSHOT_INVALID,
            "physical world, projected root, and attachments do not form one valid context",
            "capture_projected_arm_inputs",
            binding=key,
            source_revision=source_revision,
        )
    root = RobotRootState(
        robot_id=prepared.robot,
        pose=state.root_world_pose,
        revision=capture.sequence,
        timestamp_s=capture.physical_robots.timestamp_s,
    )
    arm_context = ArmPlanningContext(
        revision=capture.sequence,
        collision_world=capture.collision_world,
        robot_root=root,
        attachments=capture.attachments,
    )
    start = JointState(
        robot_id=prepared.robot,
        frame_id=state.root_world_pose.frame_id,
        joint_names=state.joints.joint_names,
        position=state.joints.position,
        velocity=state.joints.velocity,
        acceleration=state.joints.acceleration,
        revision=capture.sequence,
    )
    return Ok(
        ProjectedArmInputs(
            sequence=capture.sequence,
            arm_context=arm_context,
            start_state=start,
            projection=prepared,
            restore_context=envelope.context,
            planning_environment_digest=planning_environment_digest(
                capture.sequence,
                capture.collision_world,
                capture.attachments,
            ),
        )
    )


def restore_projected_trajectory(
    trajectory: JointTrajectory,
    inputs: ProjectedArmInputs,
    *,
    periodic_turns: tuple[PeriodicTurnIntent, ...] = (),
) -> Result[PhysicalJointTrajectory, ProjectingPlannerError]:
    """Restore a successful ordinary solver trajectory to physical coordinates.

    Complete carrier turns require an explicit intent supplied alongside the
    solver result; winding is never guessed from equivalent wrapped endpoints.
    """

    wrapped = SolverJointTrajectory(
        request_id=inputs.restore_context.request_id,
        solver_input_digest=inputs.restore_context.solver_input_digest,
        joint_names=trajectory.joint_names,
        position=trajectory.position,
        velocity=trajectory.velocity,
        acceleration=trajectory.acceleration,
        jerk=trajectory.jerk,
        dt=trajectory.dt,
    )
    restored_result = restore_trajectory(
        inputs.projection.spec,
        wrapped,
        inputs.restore_context,
        capabilities=inputs.projection.capabilities,
        periodic_turns=periodic_turns,
    )
    match restored_result:
        case Err(projection_error):
            return _error(
                ProjectingPlannerErrorCode.RESTORE_FAILED,
                projection_error.message,
                "restore_projected_trajectory",
                binding=inputs.projection.key,
                source_revision=inputs.restore_context.state_revision,
                projection_error=projection_error,
            )
        case Ok(physical):
            return Ok(physical)


__all__ = [
    "PreparedProjectionBinding",
    "ProjectedArmInputs",
    "ProjectingPlannerError",
    "ProjectingPlannerErrorCode",
    "ProjectionBindingKey",
    "capture_projected_arm_inputs",
    "prepare_projection_bindings",
    "restore_projected_trajectory",
]
