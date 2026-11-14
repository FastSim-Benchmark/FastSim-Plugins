from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum

from fastsim_plugin_mission.task.config.admission import AdmittedTask
from fastsim_plugin_mission.task.config.models import TaskConfig
from fastsim_plugin_mission.task.motions.models import JointMotion, MultiPoseMotion, NavigationMotion, PoseMotion
from fastsim_plugin_mission.task.ports.models import (
    EEPoseSolveRequest,
    JointSolveRequest,
    MultiEEPoseSolveRequest,
    PhysicalTrajectoryProvenance,
    SimulatorState,
    SolveResult,
    SolveStatus,
    TimedTrajectory,
    TimedTrajectoryPoint,
)
from fastsim_plugin_mission.task.ports.routing import state_control_group
from fastsim_plugin_mission.task.ports.simulator import ProjectedMotionAdmissionPort
from fastsim_plugin_mission.task.ports.solver import SolverPort
from fastsim_plugin_mission.task.result import Err as TaskErr
from fastsim_plugin_mission.task.result import Ok as TaskOk
from fastsim_plugin_mission.task.solver.models import (
    TaskPhysicalPlanningSnapshotProvider,
    TaskPlanningSnapshotProvider,
    TaskProjectionSafetyEvidenceProvider,
    TaskSolverConfiguration,
    TaskSolverProfile,
)
from fastsim_plugin_mission.task.solver.projecting import (
    PreparedProjectionBinding,
    ProjectedArmInputs,
    ProjectionBindingKey,
    capture_projected_arm_inputs,
    prepare_projection_bindings,
    restore_projected_trajectory,
)
from fastsim_plugin_mission.task.solver.projection import PhysicalJointTrajectory
from fastsim_plugin_mission.task.unisolver import (
    ArmPlanningContext,
    Capability,
    EndEffectorGoal,
    Err,
    JointPlanRequest,
    JointState,
    JointTrajectory,
    MotionPlanResult,
    Ok,
    PlanStatus,
    Pose,
    PosePlanRequest,
    SolverSessionError,
    UniSolverSession,
)


class PlannerBindingErrorCode(StrEnum):
    PROFILE_NOT_FOUND = "profile_not_found"
    SNAPSHOT_PROVIDER_REQUIRED = "snapshot_provider_required"
    PROJECTION_BINDING_INVALID = "projection_binding_invalid"
    PROJECTION_BINDING_MISSING = "projection_binding_missing"
    NAVIGATION_NOT_CONNECTED = "navigation_not_connected"


@dataclass(frozen=True, slots=True)
class PlannerBindingError:
    code: PlannerBindingErrorCode
    message: str


@dataclass(frozen=True, slots=True)
class _ArmInputs:
    sequence: int
    context: ArmPlanningContext
    start: JointState
    projected: ProjectedArmInputs | None = None


class OwnedUniSolverPlanner(SolverPort):
    """Private Task-owned direct caller of one UniSolverSession."""

    def __init__(
        self,
        session: UniSolverSession,
        profiles: Mapping[str, TaskSolverProfile],
        snapshot_provider: TaskPlanningSnapshotProvider | None,
        physical_snapshot_provider: TaskPhysicalPlanningSnapshotProvider | None = None,
        projections: Mapping[ProjectionBindingKey, PreparedProjectionBinding] | None = None,
    ) -> None:
        self._session = session
        self._profiles = dict(profiles)
        self._snapshot_provider = snapshot_provider
        self._physical_snapshot_provider = physical_snapshot_provider
        self._projections = dict(projections or {})
        self._projected_profiles = frozenset(
            profile for profile, _robot, _arm in self._projections
        )

    @classmethod
    def create(
        cls,
        session: UniSolverSession,
        configuration: TaskSolverConfiguration,
        snapshot_provider: TaskPlanningSnapshotProvider | None,
        physical_snapshot_provider: TaskPhysicalPlanningSnapshotProvider | None,
        projected_motion_admission: ProjectedMotionAdmissionPort | None,
        projection_safety_evidence_provider: TaskProjectionSafetyEvidenceProvider | None,
    ) -> TaskOk[OwnedUniSolverPlanner] | TaskErr[PlannerBindingError]:
        match prepare_projection_bindings(
            configuration,
            session,
            physical_snapshot_provider,
            projected_motion_admission,
            projection_safety_evidence_provider,
        ):
            case TaskErr(error):
                return TaskErr(
                    PlannerBindingError(
                        PlannerBindingErrorCode.PROJECTION_BINDING_INVALID,
                        error.message,
                    )
                )
            case TaskOk(projections):
                return TaskOk(
                    cls(
                        session,
                        configuration.profile_by_name,
                        snapshot_provider,
                        physical_snapshot_provider,
                        projections,
                    )
                )

    def validate_task(
        self,
        task: TaskConfig | AdmittedTask,
    ) -> TaskOk[None] | TaskErr[PlannerBindingError]:
        config = task.task if isinstance(task, AdmittedTask) else task
        requires_legacy_snapshot = False
        requires_physical_snapshot = False
        for action in config.actions:
            for motion in action.motion_list:
                profile_name = getattr(motion, "solver_profile", None)
                if profile_name is None:
                    continue
                if profile_name not in self._profiles:
                    return TaskErr(
                        PlannerBindingError(
                            PlannerBindingErrorCode.PROFILE_NOT_FOUND,
                            f"Motion {action.name!r}/{motion.name!r} references "
                            f"unknown solver profile {profile_name!r}",
                        )
                    )
                if isinstance(motion, NavigationMotion):
                    return TaskErr(
                        PlannerBindingError(
                            PlannerBindingErrorCode.NAVIGATION_NOT_CONNECTED,
                            "Task-owned navigation execution plans are not connected yet",
                        )
                    )
                bindings = [key for key in self._projections if key[:2] == (profile_name, action.robot)]
                if profile_name in self._projected_profiles:
                    if not isinstance(motion, (JointMotion, PoseMotion, MultiPoseMotion)) or len(bindings) != 1:
                        return TaskErr(
                            PlannerBindingError(
                                PlannerBindingErrorCode.PROJECTION_BINDING_MISSING,
                                "projected solver profile has no exact binding for "
                                f"{(profile_name, action.robot)!r}",
                            )
                        )
                    requires_physical_snapshot = True
                else:
                    requires_legacy_snapshot = True
        if requires_physical_snapshot and self._physical_snapshot_provider is None:
            return TaskErr(
                PlannerBindingError(
                    PlannerBindingErrorCode.SNAPSHOT_PROVIDER_REQUIRED,
                    "projected arm Motions require physical planning snapshots",
                )
            )
        if requires_legacy_snapshot and self._snapshot_provider is None:
            return TaskErr(
                PlannerBindingError(
                    PlannerBindingErrorCode.SNAPSHOT_PROVIDER_REQUIRED,
                    "profiled arm Motions require Task-owned planning snapshots",
                )
            )
        return TaskOk(None)

    def solve_joint(self, request: JointSolveRequest) -> SolveResult:
        if isinstance(request.motion, JointMotion) and request.motion.withdrawal:
            return _failed("WITHDRAWAL_CAPTURE_REQUIRED", "withdrawal requires the live Mission planning path")
        if isinstance(request.motion, JointMotion) and request.motion.transition is not None:
            return _failed("TRANSITION_CAPTURE_REQUIRED", "joint transition requires the live Mission planning path")
        if isinstance(request.motion, JointMotion) and request.motion.goalset is not None:
            return _failed("GOALSET_CAPTURE_REQUIRED", "joint goalset requires the live Mission planning path")
        if isinstance(request.motion, NavigationMotion):
            return SolveResult.unsupported(
                "navigation must use the Task-owned navigation planning path"
            )
        profile = self._profile(request.solver_profile)
        if profile is None:
            return _failed(
                "SOLVER_PROFILE_NOT_FOUND",
                f"unknown solver profile {request.solver_profile!r}",
            )
        prepared = self._arm_inputs(
            request.robot,
            request.arm or state_control_group(request.state, request.robot, request.joint_targets),
            request.solver_profile,
            request.motion.name,
            request.state,
        )
        if isinstance(prepared, SolveResult):
            return prepared
        context = prepared.context
        start = prepared.start
        unknown = tuple(name for name in request.joint_targets if name not in start.joint_names)
        if unknown:
            return SolveResult.unsupported(
                f"joint targets are outside the observed arm: {list(unknown)}"
            )
        from dataclasses import replace

        from fastsim_plugin_mission.task.motions.joint_policy import resolve_joint_motion
        from fastsim_plugin_mission.task.unisolver.arm.types import PosturePlan
        rows, policy = resolve_joint_motion(request.motion, start.joint_names, start.position)
        current = dict(zip(start.joint_names, rows[0], strict=True))
        goal = JointState(
            robot_id=start.robot_id,
            frame_id=start.frame_id,
            joint_names=start.joint_names,
            position=tuple(current[name] for name in start.joint_names),
            revision=prepared.sequence,
        )
        match self._session.apply_arm_context(profile.arm_solver_key, context):
            case Err(error):
                return _session_failure(error)
            case Ok():
                pass
        match self._session.plan_to_joints(
            profile.arm_solver_key,
            JointPlanRequest(
                start_state=start,
                goal_state=goal,
                posture=(PosturePlan(
                    goals=tuple(replace(goal, position=row) for row in rows),
                    free_joints=policy.free_joints, held_joints=tuple(policy.held_positions),
                    tolerance=request.motion.tolerance,
                    max_initial_penetration=request.motion.max_initial_penetration,
                    contact_scope=request.motion.contact_scope,
                ) if request.motion.requires_goalset_planning or policy.held_positions or policy.free_joints else None),
                options=profile.joint_options,
                allow_boundary_collision=request.motion.allow_boundary_collision,
                collision_policy=profile.collision_policy,
                robot_root=context.robot_root,
            ),
        ):
            case Err(error):
                return _session_failure(error)
            case Ok(result):
                return _motion_result(result, prepared.projected)
        return _failed("UNISOLVER_RESULT_INVALID", "invalid UniSolver result")

    def solve_ee_pose(self, request: EEPoseSolveRequest) -> SolveResult:
        if request.motion.contact_exit is not None:
            return _failed("CONTACT_EXIT_CAPTURE_REQUIRED", "contact_exit requires the live Mission QP control path")
        if any(request.motion.target.world_offset_m):
            return _failed(
                "POSE_TARGET_WORLD_OFFSET_UNSUPPORTED",
                "world_offset_m requires the live Mission planning capture",
            )
        if request.motion.withdrawal:
            return _failed("WITHDRAWAL_CAPTURE_REQUIRED", "withdrawal requires the live Mission planning path")
        profile = self._profile(request.solver_profile)
        if profile is None:
            return _failed(
                "SOLVER_PROFILE_NOT_FOUND",
                f"unknown solver profile {request.solver_profile!r}",
            )
        prepared = self._arm_inputs(
            request.robot,
            request.arm,
            request.solver_profile,
            request.motion.name,
            request.state,
        )
        if isinstance(prepared, SolveResult):
            return prepared
        context = prepared.context
        start = prepared.start
        target = Pose(
            frame_id=context.frame_id,
            position=request.target.position,
            quaternion=request.target.quaternion,
        )
        match self._session.apply_arm_context(profile.arm_solver_key, context):
            case Err(error):
                return _session_failure(error)
            case Ok():
                pass
        match self._session.plan_to_pose(
            profile.arm_solver_key,
            PosePlanRequest(
                start_state=start,
                goals=(EndEffectorGoal({request.motion.ee: target}),),
                options=profile.pose_options,
                allow_boundary_collision=request.motion.allow_boundary_collision,
                collision_policy=profile.collision_policy,
                robot_root=context.robot_root,
            ),
        ):
            case Err(error):
                return _session_failure(error)
            case Ok(result):
                return _motion_result(result, prepared.projected)
        return _failed("UNISOLVER_RESULT_INVALID", "invalid UniSolver result")

    def solve_multi_ee_pose(self, request: MultiEEPoseSolveRequest) -> SolveResult:
        """Submit one complete simultaneous bundle through the owned solver."""
        from fastsim_plugin_mission.task.pose.models import PoseFrame

        if any(
            target.trans or any(target.world_offset_m) or target.pose.frame is not PoseFrame.WORLD
            for target in request.motion.targets.values()
        ):
            return _failed(
                "MULTI_EE_CAPTURE_REQUIRED", "dynamic multi-EE targets require the live Mission planning capture",
            )
        profile = self._profile(request.solver_profile)
        if profile is None:
            return _failed("SOLVER_PROFILE_NOT_FOUND", f"unknown solver profile {request.solver_profile!r}")
        match self._session.descriptor(profile.arm_solver_key):
            case Err(error):
                return _session_failure(error)
            case Ok(descriptor):
                if Capability.ARM_MULTI_EE_MOTION_PLANNING not in descriptor.capabilities:
                    return SolveResult.unsupported("solver backend does not support simultaneous multi-EE planning")
        prepared = self._arm_inputs(
            request.robot, request.arm, request.solver_profile, request.motion.name, request.state,
        )
        if isinstance(prepared, SolveResult):
            return prepared
        match self._session.apply_arm_context(profile.arm_solver_key, prepared.context):
            case Err(error):
                return _session_failure(error)
            case Ok():
                pass
        goal = EndEffectorGoal({
            ee: Pose(prepared.context.frame_id, target.position, target.quaternion)
            for ee, target in request.targets.items()
        })
        match self._session.plan_to_pose(
            profile.arm_solver_key,
            PosePlanRequest(
                start_state=prepared.start, goals=(goal,), options=profile.pose_options,
                collision_policy=profile.collision_policy, robot_root=prepared.context.robot_root,
            ),
        ):
            case Err(error):
                return _session_failure(error)
            case Ok(result):
                return _motion_result(result, prepared.projected)
        return _failed("UNISOLVER_RESULT_INVALID", "invalid UniSolver result")

    def _profile(self, name: str) -> TaskSolverProfile | None:
        return self._profiles.get(name)

    def _arm_inputs(
        self,
        robot: str,
        arm: str,
        profile: str,
        motion_name: str,
        state: SimulatorState,
    ) -> _ArmInputs | SolveResult:
        bindings = [value for key, value in self._projections.items() if key[:2] == (profile, robot)]
        projected = bindings[0] if len(bindings) == 1 else None
        if projected is not None:
            physical_provider = self._physical_snapshot_provider
            if physical_provider is None:
                return _failed(
                    "PHYSICAL_PLANNING_SNAPSHOT_REQUIRED",
                    "projected Motion does not own a physical snapshot provider",
                )
            request_id = (
                f"{robot}:{arm}:{profile}:{motion_name}:"
                f"{type(state.revision).__name__}:{state.revision}"
            )
            match capture_projected_arm_inputs(
                physical_provider,
                projected,
                state.revision,
                request_id,
            ):
                case TaskErr(projecting_error):
                    return _failed(
                        f"PROJECTION_{projecting_error.code.value.upper()}",
                        projecting_error.message,
                    )
                case TaskOk(inputs):
                    return _ArmInputs(
                        sequence=inputs.sequence,
                        context=inputs.arm_context,
                        start=inputs.start_state,
                        projected=inputs,
                    )
        if profile in self._projected_profiles:
            return _failed(
                "PROJECTION_BINDING_MISSING",
                "projected solver profile has no exact binding for "
                f"{(profile, robot, arm)!r}",
            )
        legacy_provider = self._snapshot_provider
        if legacy_provider is None:
            return _failed(
                "PLANNING_SNAPSHOT_REQUIRED",
                "Task does not own a planning snapshot provider",
            )
        match legacy_provider.planning_snapshot(state.revision):
            case TaskErr(snapshot_error):
                return _failed(
                    f"PLANNING_SNAPSHOT_{snapshot_error.code.value.upper()}",
                    snapshot_error.message,
                )
            case TaskOk(snapshot):
                pass
        if snapshot.source_revision != state.revision:
            return _failed(
                "PLANNING_SNAPSHOT_REVISION_MISMATCH",
                "Task planning snapshot does not match the Engine state revision",
            )
        context = snapshot.arm_contexts.get((robot, arm))
        if context is None:
            return _failed(
                "PLANNING_ARM_CONTEXT_MISSING",
                f"planning snapshot has no context for {(robot, arm)!r}",
            )
        names = state.arm_joint_names.get((robot, arm))
        positions = state.joint_positions.get((robot, arm))
        if names is None or positions is None:
            return _failed(
                "PLANNING_ARM_STATE_MISSING",
                f"Simulator state has no arm state for {(robot, arm)!r}",
            )
        start = JointState(
            robot_id=robot,
            frame_id=context.frame_id,
            joint_names=names,
            position=tuple(positions[name] for name in names),
            revision=snapshot.sequence,
        )
        return _ArmInputs(
            sequence=snapshot.sequence,
            context=context,
            start=start,
        )


def _motion_result(
    result: MotionPlanResult,
    projected: ProjectedArmInputs | None = None,
) -> SolveResult:
    if result.status is PlanStatus.SUCCESS:
        trajectory = result.trajectory
        if trajectory is None:
            return _failed(
                "SOLVER_TRAJECTORY_MISSING",
                "successful UniSolver result has no trajectory",
            )
        if projected is not None:
            match restore_projected_trajectory(trajectory, projected):
                case TaskErr(error):
                    return _failed(
                        f"PROJECTION_{error.code.value.upper()}",
                        error.message,
                    )
                case TaskOk(physical):
                    converted = _physical_trajectory(physical, projected)
        else:
            converted = _trajectory(trajectory)
        return (
            converted
            if isinstance(converted, SolveResult)
            else SolveResult.succeeded(converted)
        )
    if result.status is PlanStatus.INFEASIBLE:
        return SolveResult.no_solution("UniSolver found no feasible plan")
    if result.status is PlanStatus.CANCELLED:
        return SolveResult(
            status=SolveStatus.CANCELLED,
            error_code="CANCELLED",
            message="UniSolver planning was cancelled",
        )
    return _failed(
        "SOLVER_TIMEOUT" if result.status is PlanStatus.TIMEOUT else "SOLVER_FAILED",
        f"UniSolver planning ended with status {result.status.value}",
    )


def _trajectory(trajectory: JointTrajectory) -> TimedTrajectory | SolveResult:
    if trajectory.dt is None:
        return _failed(
            "SOLVER_TRAJECTORY_TIME_MISSING",
            "Task execution requires a timed UniSolver trajectory",
        )
    return TimedTrajectory(
        tuple(
            TimedTrajectoryPoint(
                time_from_start=index * trajectory.dt,
                joints=dict(zip(trajectory.joint_names, positions, strict=False)),
            )
            for index, positions in enumerate(trajectory.position)
        )
    )


def _physical_trajectory(
    trajectory: PhysicalJointTrajectory,
    projected: ProjectedArmInputs,
) -> TimedTrajectory | SolveResult:
    if trajectory.dt is None:
        return _failed(
            "SOLVER_TRAJECTORY_TIME_MISSING",
            "Task execution requires a timed restored physical trajectory",
        )
    spec = projected.projection.spec
    command_names = spec.solver_joint_layout
    if not command_names:
        return _failed(
            "PROJECTION_COMMAND_LAYOUT_EMPTY",
            "solver produced no command joints",
        )
    physical_index = {
        name: index for index, name in enumerate(trajectory.joint_names)
    }
    if any(name not in physical_index for name in command_names):
        return _failed(
            "PROJECTION_COMMAND_LAYOUT_INVALID",
            "restored physical trajectory is missing a physical command joint",
        )
    return TimedTrajectory(
        points=tuple(
            TimedTrajectoryPoint(
                time_from_start=index * trajectory.dt,
                joints={
                    name: positions[physical_index[name]]
                    for name in command_names
                },
            )
            for index, positions in enumerate(trajectory.position)
        ),
        provenance=PhysicalTrajectoryProvenance(
            request_id=trajectory.request_id,
            robot_instance_id=trajectory.robot_instance_id,
            observation_id=trajectory.observation_id,
            generation=trajectory.generation,
            world_revision=trajectory.world_revision,
            simulation_epoch=trajectory.simulation_epoch,
            timestamp_s=trajectory.timestamp_s,
            controller_epoch=trajectory.controller_epoch,
            planning_sequence=projected.sequence,
            planning_environment_digest=projected.planning_environment_digest,
            model_id=trajectory.model_token.model_id,
            model_revision=trajectory.model_token.revision,
            model_sha256=trajectory.model_token.sha256,
            projection_digest=trajectory.spec_digest,
            solver_model_id=projected.projection.solver_model.solver_model_id,
            solver_model_sha256=(
                projected.projection.solver_model.solver_model_sha256
            ),
            solver_input_digest=trajectory.solver_input_digest,
            restore_context_digest=trajectory.restore_context_digest,
            reference_link=projected.projection.spec.definition.reference_link,
            carrier_joint_ids=projected.projection.spec.carrier_joint_ids,
            captured_carrier_position=(
                projected.restore_context.captured_carrier_position
            ),
            world_frame=trajectory.native_root_world_pose.frame_id.value,
            native_root_position=trajectory.native_root_world_pose.position,
            native_root_quaternion=trajectory.native_root_world_pose.quaternion,
        ),
    )


def _session_failure(error: SolverSessionError) -> SolveResult:
    return _failed(
        f"UNISOLVER_{error.code.value.upper()}",
        error.message,
    )


def _failed(code: str, message: str) -> SolveResult:
    return SolveResult(
        status=SolveStatus.FAILED,
        error_code=code,
        message=message,
    )


__all__ = [
    "OwnedUniSolverPlanner",
    "PlannerBindingError",
    "PlannerBindingErrorCode",
]
