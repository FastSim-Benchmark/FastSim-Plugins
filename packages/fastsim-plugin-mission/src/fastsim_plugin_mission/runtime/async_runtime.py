"""Single-use asynchronous Task runtime over project-owned storage."""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
from enum import StrEnum

from fastsim_plugin_mission.runtime.control import (
    MotionExecutionOutcome,
    MotionExecutionStatus,
    PlannerPort,
    ScenarioCheckpoint,
    build_motion_intent,
)
from fastsim_plugin_mission.runtime.errors import (
    PluginRuntimeError,
    PluginRuntimeErrorCode,
    RuntimeServiceError,
)
from fastsim_plugin_mission.runtime.geometry import GeometryAttachment
from fastsim_plugin_mission.runtime.plan import FrozenBehaviourPlan
from fastsim_plugin_mission.runtime.runtime_store import (
    PlanningGeometryRequest,
    RuntimeCapture,
    RuntimeCaptureRequest,
    ScenarioRuntimeStore,
)
from fastsim_plugin_mission.task.config.models import ActionConfig
from fastsim_plugin_mission.task.motions.models import (
    CuroboAttachmentMotion,
    FluidMotion,
    JointMotion,
    MotionConfig,
    MultiPoseMotion,
    NavigationMotion,
    PhysicalAttachmentMotion,
    PoseMotion,
)
from fastsim_plugin_mission.task.ports.models import (
    EEPoseSolveRequest,
    JointSolveRequest,
    MotionExecutionCommand,
    PoseResolutionRequest,
    RetryHint,
    SolveResult,
    SolveStatus,
    StateRevision,
    TimedTrajectory,
)
from fastsim_plugin_mission.task.ports.routing import state_control_group
from fastsim_plugin_mission.task.pose.models import PoseEntry
from fastsim_plugin_mission.task.recovery.retry import decide_retry
from fastsim_plugin_mission.task.result import Err, Ok, Result
from fastsim_plugin_mission.task.runtime.cancellation import CancellationToken
from fastsim_plugin_mission.task.runtime.effect_guard import (
    EFFECT_ADAPTER_UNAVAILABLE,
    find_unsupported_effect,
)
from fastsim_plugin_mission.task.runtime.results import (
    ActionExecutionResult,
    ExecutionStatus,
    FailureOrigin,
    MotionExecutionRecord,
    TaskExecutionResult,
    TraceEvent,
    TraceEventKind,
)


class AsyncTaskRuntimeState(StrEnum):
    CREATED = "created"
    RUNNING = "running"
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELLED = "cancelled"
    STOPPED = "stopped"


@dataclass(frozen=True, slots=True)
class _PlanOutcome:
    status: ExecutionStatus
    state_revision: StateRevision
    trajectory: TimedTrajectory | None = None
    candidate_name: str | None = None
    resolved_target: PoseEntry | None = None
    binding_index: int | None = None
    error_code: str | None = None
    message: str | None = None
    failure_origin: FailureOrigin | None = None


class AsyncTaskRuntime:
    """Execute one frozen Task without exposing a simulator mutation object."""

    def __init__(
        self,
        plan: FrozenBehaviourPlan,
        planner: PlannerPort,
    ) -> None:
        self.plan = plan
        self._planner = planner
        self._state = AsyncTaskRuntimeState.CREATED
        self._cancellation = CancellationToken()
        self._trace: list[TraceEvent] = []
        self._chunk_sequence = 0
        self._storage: ScenarioRuntimeStore | None = None
        self._stop_result: Result[None, PluginRuntimeError] | None = None
        self._stop_lock = asyncio.Lock()
        self._active_attachments: tuple[GeometryAttachment, ...] = ()
        self._geometry_entity_ids = tuple(sorted({binding.entity_id for binding in plan.bindings}))

    @property
    def state(self) -> AsyncTaskRuntimeState:
        return self._state

    async def run(
        self,
        storage: ScenarioRuntimeStore,
    ) -> Result[TaskExecutionResult, PluginRuntimeError]:
        if self._state is not AsyncTaskRuntimeState.CREATED:
            return Err(
                PluginRuntimeError(
                    PluginRuntimeErrorCode.ALREADY_RUN,
                    "AsyncTaskRuntime is single-use",
                    "runtime",
                )
            )
        self._state = AsyncTaskRuntimeState.RUNNING
        self._storage = storage
        self._emit(TraceEventKind.TASK_STARTED)
        unsupported_effect = find_unsupported_effect(self.plan.task.task.actions)
        if unsupported_effect is not None:
            return Ok(
                self._finish(
                    [],
                    ExecutionStatus.FAILED,
                    unsupported_effect.error_code,
                    unsupported_effect.message,
                )
            )
        if any(isinstance(motion, MultiPoseMotion)
               for action in self.plan.task.task.actions for motion in action.motion_list):
            return Ok(self._finish(
                [], ExecutionStatus.FAILED, "MULTI_EE_CAPTURE_REQUIRED",
                "the retained AsyncTaskRuntime requires the installed MissionPlugin multi-EE planning capture",
            ))
        action_results: list[ActionExecutionResult] = []
        for action in self.plan.task.task.actions:
            action_result = await self._execute_action_with_recovery(
                action,
                storage,
            )
            action_results.append(action_result)
            if action_result.status is not ExecutionStatus.SUCCEEDED:
                return Ok(
                    self._finish(
                        action_results,
                        action_result.status,
                        action_result.error_code,
                        action_result.message,
                    )
                )
        return Ok(
            self._finish(
                action_results,
                ExecutionStatus.SUCCEEDED,
                None,
                None,
            )
        )

    async def stop(
        self,
        reason: str,
    ) -> Result[None, PluginRuntimeError]:
        async with self._stop_lock:
            if self._stop_result is not None:
                return self._stop_result
            return await self._stop_once(reason)

    async def _stop_once(
        self,
        reason: str,
    ) -> Result[None, PluginRuntimeError]:
        self._cancellation.cancel()
        storage = self._storage
        control_error: PluginRuntimeError | None = None
        if storage is not None:
            cancelled = await storage.cancel_active_control("hold")
            match cancelled:
                case Err(error):
                    if error.ticket_id is not None:
                        self._emit(
                            TraceEventKind.MOTION_CANCEL_REQUESTED,
                            error_code="CANCELLED",
                            message=reason,
                        )
                    control_error = PluginRuntimeError(
                        (
                            PluginRuntimeErrorCode.CONTROL_CANCEL_FAILED
                            if error.origin == "control"
                            else PluginRuntimeErrorCode.RUNTIME_STORE_STOP_FAILED
                        ),
                        f"{reason}: {error.message}",
                        error.origin,
                        ticket_id=error.ticket_id,
                        cleanup_errors=(error,),
                    )
                case Ok(receipt):
                    if receipt is not None:
                        self._emit(
                            TraceEventKind.MOTION_CANCEL_REQUESTED,
                            error_code="CANCELLED",
                            message=reason,
                        )
        planner_cancelled = await self._planner.cancel()
        planner_error: PluginRuntimeError | None = None
        match planner_cancelled:
            case Err(error):
                planner_error = PluginRuntimeError(
                    PluginRuntimeErrorCode.PLANNER_CANCEL_FAILED,
                    f"{reason}: {error.message}",
                    error.origin,
                    cleanup_errors=(error,),
                )
            case Ok():
                pass
        self._state = AsyncTaskRuntimeState.STOPPED
        if control_error is not None and planner_error is not None:
            self._stop_result = Err(
                PluginRuntimeError(
                    PluginRuntimeErrorCode.CLEANUP_FAILED,
                    f"{control_error.message}; {planner_error.message}",
                    "runtime_storage+planner",
                    ticket_id=control_error.ticket_id,
                    cleanup_errors=(control_error.cleanup_errors + planner_error.cleanup_errors),
                )
            )
            return self._stop_result
        if control_error is not None:
            self._stop_result = Err(control_error)
            return self._stop_result
        if planner_error is not None:
            self._stop_result = Err(planner_error)
            return self._stop_result
        self._stop_result = Ok(None)
        return self._stop_result

    async def _execute_action_with_recovery(
        self,
        action: ActionConfig,
        storage: ScenarioRuntimeStore,
    ) -> ActionExecutionResult:
        pre_action_attachments = self._active_attachments
        snapshot: ScenarioCheckpoint | None = None
        if self.plan.task.task.policy.snapshot.enabled:
            snapshot_result = await storage.create_recovery_snapshot()
            match snapshot_result:
                case Err(error):
                    if self._cancellation.is_cancelled:
                        return self._cancelled_action_result(
                            action,
                            attempt=1,
                            attempts=0,
                            motions=(),
                            revision=error.world_revision or 0,
                            message="Task cancelled during recovery checkpoint creation",
                        )
                    self._emit(
                        TraceEventKind.ACTION_FAILED,
                        action_name=action.name,
                        attempt=1,
                        state_revision=error.world_revision,
                        error_code=error.code or "SNAPSHOT_CREATE_FAILED",
                        message=error.message,
                    )
                    return ActionExecutionResult(
                        action_name=action.name,
                        status=ExecutionStatus.FAILED,
                        attempts=0,
                        motions=(),
                        error_code=error.code or "SNAPSHOT_CREATE_FAILED",
                        message=error.message,
                    )
                case Ok(value):
                    snapshot = value
                    self._emit(
                        TraceEventKind.SNAPSHOT_CREATED,
                        action_name=action.name,
                        attempt=1,
                        state_revision=value.basis.world_revision,
                        checkpoint_id=value.id,
                    )
        records: list[MotionExecutionRecord] = []
        attempt = 1
        while True:
            attempt_result = await self._execute_action(action, storage, attempt)
            records.extend(attempt_result.motions)
            if attempt_result.status is not ExecutionStatus.FAILED:
                return ActionExecutionResult(
                    action_name=action.name,
                    status=attempt_result.status,
                    attempts=attempt,
                    motions=tuple(records),
                    error_code=attempt_result.error_code,
                    message=attempt_result.message,
                )
            decision = decide_retry(
                attempt_result,
                self.plan.task.task.policy.retry,
                attempt=attempt,
            )
            if not decision.retry:
                return ActionExecutionResult(
                    action_name=action.name,
                    status=ExecutionStatus.FAILED,
                    attempts=attempt,
                    motions=tuple(records),
                    error_code=attempt_result.error_code,
                    message=attempt_result.message,
                )
            if snapshot is None:
                return ActionExecutionResult(
                    action_name=action.name,
                    status=ExecutionStatus.FAILED,
                    attempts=attempt,
                    motions=tuple(records),
                    error_code="SNAPSHOT_REQUIRED",
                    message="retryable control failure has no pre-Action snapshot",
                )
            restored = await storage.restore_recovery_snapshot(snapshot)
            match restored:
                case Err(error):
                    if self._cancellation.is_cancelled and error.code in {
                        "RECOVERY_COMPLETED_DURING_STOP",
                        "RUNTIME_STORE_STOPPING",
                    }:
                        return self._cancelled_action_result(
                            action,
                            attempt=attempt,
                            attempts=attempt,
                            motions=tuple(records),
                            revision=error.world_revision or 0,
                            message="Task cancelled after recovery completed",
                        )
                    self._emit(
                        TraceEventKind.ACTION_FAILED,
                        action_name=action.name,
                        attempt=attempt,
                        state_revision=error.world_revision,
                        error_code=error.code or "SNAPSHOT_RESTORE_FAILED",
                        message=error.message,
                    )
                    return ActionExecutionResult(
                        action_name=action.name,
                        status=ExecutionStatus.FAILED,
                        attempts=attempt,
                        motions=tuple(records),
                        error_code=error.code or "SNAPSHOT_RESTORE_FAILED",
                        message=error.message,
                    )
                case Ok(observation):
                    self._active_attachments = pre_action_attachments
                    self._emit(
                        TraceEventKind.SNAPSHOT_RESTORED,
                        action_name=action.name,
                        attempt=attempt,
                        state_revision=observation.basis.world_revision,
                        checkpoint_id=snapshot.id,
                        message=("attempt-local pose, candidate, and trajectory values discarded"),
                    )
            if self._cancellation.is_cancelled:
                return self._cancelled_action_result(
                    action,
                    attempt=attempt,
                    attempts=attempt,
                    motions=tuple(records),
                    revision=observation.basis.world_revision,
                    message="Task cancelled after recovery completed",
                )
            attempt += 1
            self._emit(
                TraceEventKind.RETRY_STARTED,
                action_name=action.name,
                attempt=attempt,
                state_revision=observation.basis.world_revision,
                message=decision.reason,
            )

    async def _execute_action(
        self,
        action: ActionConfig,
        storage: ScenarioRuntimeStore,
        attempt: int,
    ) -> ActionExecutionResult:
        self._emit(
            TraceEventKind.ACTION_STARTED,
            action_name=action.name,
            attempt=attempt,
        )
        records: list[MotionExecutionRecord] = []
        binding_selections: dict[int, str] = {}
        for motion in action.motion_list:
            record = await self._execute_motion(
                action,
                motion,
                storage,
                attempt,
                binding_selections,
            )
            records.append(record)
            if record.status is not ExecutionStatus.SUCCEEDED:
                self._emit(
                    (
                        TraceEventKind.ACTION_CANCELLED
                        if record.status is ExecutionStatus.CANCELLED
                        else TraceEventKind.ACTION_FAILED
                    ),
                    action_name=action.name,
                    attempt=attempt,
                    error_code=record.error_code,
                    message=record.message,
                )
                return ActionExecutionResult(
                    action_name=action.name,
                    status=record.status,
                    attempts=attempt,
                    motions=tuple(records),
                    error_code=record.error_code,
                    message=record.message,
                )
        self._emit(
            TraceEventKind.ACTION_SUCCEEDED,
            action_name=action.name,
            attempt=attempt,
        )
        return ActionExecutionResult(
            action_name=action.name,
            status=ExecutionStatus.SUCCEEDED,
            attempts=attempt,
            motions=tuple(records),
        )

    async def _execute_motion(
        self,
        action: ActionConfig,
        motion: MotionConfig,
        storage: ScenarioRuntimeStore,
        attempt: int,
        binding_selections: dict[int, str],
    ) -> MotionExecutionRecord:
        if self._cancellation.is_cancelled:
            return self._cancelled_record(action, motion, attempt, 0, None)
        capture_request = self._capture_request(action, motion)
        match capture_request:
            case Err(error):
                return self._service_failure_record(
                    action,
                    motion,
                    attempt,
                    error,
                    "CAPTURE_REQUEST_FAILED",
                )
            case Ok(request):
                pass
        captured = await storage.capture(request)
        match captured:
            case Err(error):
                if self._cancellation.is_cancelled:
                    return self._cancelled_record(
                        action,
                        motion,
                        attempt,
                        (error.world_revision if error.world_revision is not None else 0),
                        None,
                    )
                return self._service_failure_record(
                    action,
                    motion,
                    attempt,
                    error,
                    "CAPTURE_FAILED",
                )
            case Ok(capture):
                observation = capture.observation
        if self._cancellation.is_cancelled:
            return self._cancelled_record(
                action,
                motion,
                attempt,
                observation.basis.world_revision,
                None,
            )
        self._emit(
            TraceEventKind.MOTION_PLANNING,
            action_name=action.name,
            motion_name=motion.name,
            attempt=attempt,
            state_revision=observation.basis.world_revision,
        )
        planned = await self._plan_motion(
            action,
            motion,
            capture,
            storage,
            attempt,
            binding_selections,
        )
        if self._cancellation.is_cancelled:
            return self._cancelled_record(
                action,
                motion,
                attempt,
                observation.basis.world_revision,
                planned.candidate_name,
            )
        if planned.status is not ExecutionStatus.SUCCEEDED:
            return self._plan_failure_record(action, motion, attempt, planned)
        if planned.binding_index is not None and planned.candidate_name is not None:
            binding_selections[planned.binding_index] = planned.candidate_name
        if self._cancellation.is_cancelled:
            return self._cancelled_record(
                action,
                motion,
                attempt,
                observation.basis.world_revision,
                planned.candidate_name,
            )
        attachment_result = self._attachment_state_after_success(action, motion)
        match attachment_result:
            case Err(error):
                return self._failed_record(
                    action,
                    motion,
                    attempt,
                    observation.basis.world_revision,
                    error.code,
                    error.message,
                    planned.candidate_name,
                    FailureOrigin.CONFIGURATION,
                )
            case Ok(next_attachments):
                pass
        command = MotionExecutionCommand(
            motion=motion,
            trajectory=planned.trajectory,
            state_revision=observation.basis.world_revision,
            resolved_target=planned.resolved_target,
        )
        self._chunk_sequence += 1
        encoded = build_motion_intent(
            plan=self.plan,
            action=action,
            command=command,
            based_on=observation.basis,
            sequence=self._chunk_sequence,
        )
        match encoded:
            case Err(encoding_error):
                return self._failed_record(
                    action,
                    motion,
                    attempt,
                    observation.basis.world_revision,
                    f"CONTROL_{encoding_error.code.value.upper()}",
                    encoding_error.message,
                    planned.candidate_name,
                    FailureOrigin.CONFIGURATION,
                )
            case Ok(chunk):
                pass
        submitted = await storage.submit_control(chunk)
        match submitted:
            case Err(submit_error):
                return self._service_failure_record(
                    action,
                    motion,
                    attempt,
                    submit_error,
                    "CONTROL_SUBMIT_FAILED",
                    planned.candidate_name,
                )
            case Ok(ticket):
                pass
        self._emit(
            TraceEventKind.MOTION_SUBMITTED,
            action_name=action.name,
            motion_name=motion.name,
            attempt=attempt,
            candidate_name=planned.candidate_name,
            state_revision=observation.basis.world_revision,
            message=f"ticket={ticket.id}",
        )
        waited = await storage.wait_control(ticket)
        match waited:
            case Err(error):
                return self._service_failure_record(
                    action,
                    motion,
                    attempt,
                    error,
                    "CONTROL_WAIT_FAILED",
                    planned.candidate_name,
                )
            case Ok(result):
                record = self._control_record(
                    action,
                    motion,
                    attempt,
                    planned.candidate_name,
                    result,
                )
                if record.status is ExecutionStatus.SUCCEEDED:
                    self._active_attachments = next_attachments
                return record

    async def _plan_motion(
        self,
        action: ActionConfig,
        motion: MotionConfig,
        capture: RuntimeCapture,
        storage: ScenarioRuntimeStore,
        attempt: int,
        binding_selections: dict[int, str],
    ) -> _PlanOutcome:
        observation = capture.observation
        revision = observation.basis.world_revision
        if isinstance(motion, (PhysicalAttachmentMotion, CuroboAttachmentMotion)):
            return _PlanOutcome(
                ExecutionStatus.FAILED,
                revision,
                error_code="ATTACHMENT_ADAPTER_UNAVAILABLE",
                message=(
                    f"Action {action.name!r} declares attachment Motion {motion.name!r}, "
                    "but this legacy runtime has no attachment Motion adapter"
                ),
                failure_origin=FailureOrigin.CONFIGURATION,
            )
        if isinstance(motion, JointMotion):
            if motion.solver_profile is None:
                return _PlanOutcome(ExecutionStatus.SUCCEEDED, revision)
            joint_geometry = capture.geometry
            if joint_geometry is None:
                return self._missing_geometry_outcome(revision)
            solved = await self._planner.solve_joint(
                JointSolveRequest(
                    robot=action.robot,
                    arm=state_control_group(observation.state, motion.robot, motion.joints),
                    motion=motion,
                    solver_profile=motion.solver_profile,
                    joint_targets=motion.joints,
                    state=observation.state,
                ),
                joint_geometry,
            )
            return self._solve_outcome(solved, revision, None, None)
        if isinstance(motion, NavigationMotion):
            if motion.solver_profile is None:
                return _PlanOutcome(ExecutionStatus.SUCCEEDED, revision)
            navigation_geometry = capture.geometry
            if navigation_geometry is None:
                return self._missing_geometry_outcome(revision)
            solved = await self._planner.solve_joint(
                JointSolveRequest(
                    robot=action.robot,
                    arm=None,
                    motion=motion,
                    solver_profile=motion.solver_profile,
                    joint_targets={
                        "base_x": motion.pose.x,
                        "base_y": motion.pose.y,
                        "base_yaw": motion.pose.yaw,
                    },
                    state=observation.state,
                ),
                navigation_geometry,
            )
            return self._solve_outcome(solved, revision, None, None)
        if isinstance(motion, FluidMotion):
            return _PlanOutcome(
                ExecutionStatus.FAILED,
                revision,
                error_code=EFFECT_ADAPTER_UNAVAILABLE,
                message=(
                    f"Action {action.name!r} declares fluid Motion {motion.name!r}, "
                    "but this runtime has no fluid Motion adapter"
                ),
                failure_origin=FailureOrigin.CONFIGURATION,
            )
        if isinstance(motion, MultiPoseMotion):
            return _PlanOutcome(
                ExecutionStatus.FAILED,
                revision,
                error_code="MULTI_EE_CAPTURE_REQUIRED",
                message="the retained AsyncTaskRuntime requires the installed MissionPlugin multi-EE planning capture",
                failure_origin=FailureOrigin.CONFIGURATION,
            )
        assert isinstance(motion, PoseMotion)
        if any(motion.target.world_offset_m):
            return _PlanOutcome(
                ExecutionStatus.FAILED,
                revision,
                error_code="POSE_TARGET_WORLD_OFFSET_UNSUPPORTED",
                message=(
                    "the retained AsyncTaskRuntime cannot resolve PoseTarget "
                    "world_offset_m; use the installed MissionPlugin planning capture"
                ),
                failure_origin=FailureOrigin.CONFIGURATION,
            )
        if motion.target.trans:
            return _PlanOutcome(
                ExecutionStatus.FAILED,
                revision,
                error_code="POSE_TARGET_TRANS_UNSUPPORTED",
                message=(
                    "the retained AsyncTaskRuntime cannot resolve PoseTarget trans "
                    "relations; use the installed MissionPlugin planning capture"
                ),
                failure_origin=FailureOrigin.CONFIGURATION,
            )
        pose_set_result = self.plan.task.candidates_for(action.name, motion.name)
        match pose_set_result:
            case Err(admission_error):
                return _PlanOutcome(
                    ExecutionStatus.FAILED,
                    revision,
                    error_code=admission_error.code,
                    message=admission_error.message,
                    failure_origin=FailureOrigin.CONFIGURATION,
                )
            case Ok(candidates):
                pass
        binding = self.plan.task.binding_for_motion(action.name, motion.name)
        binding_index = binding.index if binding is not None else None
        if binding is not None:
            selected = binding_selections.get(binding.index)
            allowed = frozenset((selected,) if selected is not None else binding.candidate_names)
            candidates = tuple(candidate for candidate in candidates if candidate.name in allowed)
        last_failure: _PlanOutcome | None = None
        pose_geometry = capture.geometry
        for candidate in candidates:
            if self._cancellation.is_cancelled:
                return _PlanOutcome(
                    ExecutionStatus.CANCELLED,
                    revision,
                    candidate_name=candidate.name,
                    binding_index=binding_index,
                    error_code="CANCELLED",
                    message="Task cancelled during planning",
                    failure_origin=FailureOrigin.CANCELLATION,
                )
            resolved = storage.resolve_pose(
                request=self._pose_request(action, motion, candidate, revision),
                capture=capture,
            )
            match resolved:
                case Err(resolve_error):
                    return _PlanOutcome(
                        ExecutionStatus.FAILED,
                        revision,
                        candidate_name=candidate.name,
                        binding_index=binding_index,
                        error_code=resolve_error.code,
                        message=resolve_error.message,
                        failure_origin=FailureOrigin.PORT,
                    )
                case Ok(target):
                    pass
            if target.name != candidate.name:
                return _PlanOutcome(
                    ExecutionStatus.FAILED,
                    revision,
                    candidate_name=candidate.name,
                    binding_index=binding_index,
                    error_code="POSE_RESOLVER_CONTRACT_ERROR",
                    message="Pose resolver changed the candidate name",
                    failure_origin=FailureOrigin.PORT,
                )
            if motion.solver_profile is None:
                return _PlanOutcome(
                    ExecutionStatus.SUCCEEDED,
                    revision,
                    candidate_name=candidate.name,
                    resolved_target=target,
                    binding_index=binding_index,
                )
            if pose_geometry is None:
                return self._missing_geometry_outcome(
                    revision,
                    candidate_name=candidate.name,
                    binding_index=binding_index,
                    resolved_target=target,
                )
            solved = await self._planner.solve_ee_pose(
                EEPoseSolveRequest(
                    robot=action.robot,
                    arm=state_control_group(observation.state, motion.robot),
                    motion=motion,
                    solver_profile=motion.solver_profile,
                    target=target,
                    state=observation.state,
                ),
                pose_geometry,
            )
            outcome = self._solve_outcome(
                solved,
                revision,
                candidate.name,
                binding_index,
                target,
            )
            if isinstance(solved, Ok) and solved.value.status is SolveStatus.NO_SOLUTION:
                last_failure = outcome
                self._emit(
                    TraceEventKind.SOLVER_CANDIDATE_REJECTED,
                    action_name=action.name,
                    motion_name=motion.name,
                    attempt=attempt,
                    candidate_name=candidate.name,
                    state_revision=revision,
                    error_code=outcome.error_code,
                    message=outcome.message,
                )
                continue
            return outcome
        return last_failure or _PlanOutcome(
            ExecutionStatus.FAILED,
            revision,
            binding_index=binding_index,
            error_code="POSE_BINDING_CANDIDATE_MISSING",
            message="no admitted Pose candidate satisfies the Action binding",
            failure_origin=FailureOrigin.CONFIGURATION,
        )

    def _capture_request(
        self,
        action: ActionConfig,
        motion: MotionConfig,
    ) -> Result[RuntimeCaptureRequest, RuntimeServiceError]:
        if getattr(motion, "solver_profile", None) is None:
            return Ok(RuntimeCaptureRequest(self.plan.required_observation_channels))
        robot_entity_id = self._bound_entity_id(action.robot, "robot")
        if robot_entity_id is None:
            return Err(
                RuntimeServiceError(
                    code="GEOMETRY_ROBOT_BINDING_MISSING",
                    message=(f"compiled plan has no robot binding for {action.robot!r}"),
                    origin="configuration",
                    operation="build_capture_request",
                )
            )
        attachments = tuple(item for item in self._active_attachments if item.robot_entity_id == robot_entity_id)
        return Ok(
            RuntimeCaptureRequest(
                self.plan.required_observation_channels,
                PlanningGeometryRequest(
                    entity_ids=self._geometry_entity_ids,
                    robot_entity_id=robot_entity_id,
                    attachments=attachments,
                    navigation_footprint=isinstance(motion, NavigationMotion),
                ),
            )
        )

    def _attachment_state_after_success(
        self,
        action: ActionConfig,
        motion: MotionConfig,
    ) -> Result[tuple[GeometryAttachment, ...], RuntimeServiceError]:
        del action, motion
        return Ok(self._active_attachments)

    def _bound_entity_id(self, logical_name: str, role: str) -> str | None:
        return next(
            (
                binding.entity_id
                for binding in self.plan.bindings
                if binding.logical_name == logical_name and binding.role == role
            ),
            None,
        )

    @staticmethod
    def _missing_geometry_outcome(
        revision: StateRevision,
        *,
        candidate_name: str | None = None,
        binding_index: int | None = None,
        resolved_target: PoseEntry | None = None,
    ) -> _PlanOutcome:
        return _PlanOutcome(
            ExecutionStatus.FAILED,
            revision,
            candidate_name=candidate_name,
            resolved_target=resolved_target,
            binding_index=binding_index,
            error_code="CAPTURE_GEOMETRY_MISSING",
            message="profiled Motion capture omitted planning geometry",
            failure_origin=FailureOrigin.PORT,
        )

    @staticmethod
    def _pose_request(
        action: ActionConfig,
        motion: PoseMotion,
        candidate: PoseEntry,
        revision: StateRevision,
    ) -> PoseResolutionRequest:
        return PoseResolutionRequest(
            robot=action.robot,
            arm=motion.ee,
            pose=motion.target.pose,
            candidate=candidate,
            state_revision=revision,
        )

    def _solve_outcome(
        self,
        solved: Result[SolveResult, RuntimeServiceError],
        revision: StateRevision,
        candidate_name: str | None,
        binding_index: int | None,
        resolved_target: PoseEntry | None = None,
    ) -> _PlanOutcome:
        match solved:
            case Err(error):
                return _PlanOutcome(
                    ExecutionStatus.FAILED,
                    revision,
                    candidate_name=candidate_name,
                    resolved_target=resolved_target,
                    binding_index=binding_index,
                    error_code=error.code,
                    message=error.message,
                    failure_origin=FailureOrigin.PORT,
                )
            case Ok(result):
                pass
        if result.status is SolveStatus.SUCCEEDED:
            return _PlanOutcome(
                ExecutionStatus.SUCCEEDED,
                revision,
                trajectory=result.trajectory,
                candidate_name=candidate_name,
                resolved_target=resolved_target,
                binding_index=binding_index,
            )
        return _PlanOutcome(
            (ExecutionStatus.CANCELLED if result.status is SolveStatus.CANCELLED else ExecutionStatus.FAILED),
            revision,
            candidate_name=candidate_name,
            resolved_target=resolved_target,
            binding_index=binding_index,
            error_code=result.error_code,
            message=result.message,
            failure_origin=(
                FailureOrigin.CANCELLATION if result.status is SolveStatus.CANCELLED else FailureOrigin.SOLVER
            ),
        )

    def _control_record(
        self,
        action: ActionConfig,
        motion: MotionConfig,
        attempt: int,
        candidate_name: str | None,
        result: MotionExecutionOutcome,
    ) -> MotionExecutionRecord:
        if result.status is MotionExecutionStatus.SUCCEEDED:
            status = ExecutionStatus.SUCCEEDED
            kind = TraceEventKind.MOTION_SUCCEEDED
            origin = None
            error_code = None
        elif (
            result.status
            in {
                MotionExecutionStatus.CANCELLED,
                MotionExecutionStatus.PREEMPTED,
            }
            or self._cancellation.is_cancelled
        ):
            status = ExecutionStatus.CANCELLED
            kind = TraceEventKind.MOTION_CANCELLED
            origin = FailureOrigin.CANCELLATION
            error_code = result.error_code or result.status.value.upper()
        elif result.status in {
            MotionExecutionStatus.REJECTED,
            MotionExecutionStatus.TIMEOUT,
            MotionExecutionStatus.FAILED,
        }:
            status = ExecutionStatus.FAILED
            kind = TraceEventKind.MOTION_FAILED
            origin = FailureOrigin.SIMULATOR
            error_code = result.error_code or result.status.value.upper()
        else:
            return self._failed_record(
                action,
                motion,
                attempt,
                result.state_revision,
                "CONTROL_RESULT_NOT_TERMINAL",
                f"ticket wait returned non-terminal status {result.status.value!r}",
                candidate_name,
                FailureOrigin.PORT,
            )
        self._emit(
            kind,
            action_name=action.name,
            motion_name=motion.name,
            attempt=attempt,
            candidate_name=candidate_name,
            state_revision=result.state_revision,
            error_code=error_code,
            message=result.message,
        )
        return MotionExecutionRecord(
            action_name=action.name,
            motion_name=motion.name,
            attempt=attempt,
            status=status,
            candidate_name=candidate_name,
            state_revision=result.state_revision,
            failure_origin=origin,
            retry_hint=(result.retry_hint if status is ExecutionStatus.FAILED else RetryHint.DO_NOT_RETRY),
            error_code=error_code,
            message=result.message,
        )

    def _plan_failure_record(
        self,
        action: ActionConfig,
        motion: MotionConfig,
        attempt: int,
        outcome: _PlanOutcome,
    ) -> MotionExecutionRecord:
        self._emit(
            (
                TraceEventKind.MOTION_CANCELLED
                if outcome.status is ExecutionStatus.CANCELLED
                else TraceEventKind.MOTION_FAILED
            ),
            action_name=action.name,
            motion_name=motion.name,
            attempt=attempt,
            candidate_name=outcome.candidate_name,
            state_revision=outcome.state_revision,
            error_code=outcome.error_code,
            message=outcome.message,
        )
        return MotionExecutionRecord(
            action_name=action.name,
            motion_name=motion.name,
            attempt=attempt,
            status=outcome.status,
            candidate_name=outcome.candidate_name,
            state_revision=outcome.state_revision,
            failure_origin=outcome.failure_origin,
            error_code=outcome.error_code,
            message=outcome.message,
        )

    def _service_failure_record(
        self,
        action: ActionConfig,
        motion: MotionConfig,
        attempt: int,
        error: RuntimeServiceError,
        fallback_code: str,
        candidate_name: str | None = None,
    ) -> MotionExecutionRecord:
        return self._failed_record(
            action,
            motion,
            attempt,
            error.world_revision or 0,
            error.code or fallback_code,
            error.message,
            candidate_name,
            FailureOrigin.PORT,
        )

    def _failed_record(
        self,
        action: ActionConfig,
        motion: MotionConfig,
        attempt: int,
        revision: StateRevision,
        error_code: str,
        message: str,
        candidate_name: str | None = None,
        failure_origin: FailureOrigin = FailureOrigin.PORT,
    ) -> MotionExecutionRecord:
        self._emit(
            TraceEventKind.MOTION_FAILED,
            action_name=action.name,
            motion_name=motion.name,
            attempt=attempt,
            candidate_name=candidate_name,
            state_revision=revision,
            error_code=error_code,
            message=message,
        )
        return MotionExecutionRecord(
            action_name=action.name,
            motion_name=motion.name,
            attempt=attempt,
            status=ExecutionStatus.FAILED,
            candidate_name=candidate_name,
            state_revision=revision,
            failure_origin=failure_origin,
            error_code=error_code,
            message=message,
        )

    def _cancelled_record(
        self,
        action: ActionConfig,
        motion: MotionConfig,
        attempt: int,
        revision: StateRevision,
        candidate_name: str | None,
    ) -> MotionExecutionRecord:
        self._emit(
            TraceEventKind.MOTION_CANCELLED,
            action_name=action.name,
            motion_name=motion.name,
            attempt=attempt,
            candidate_name=candidate_name,
            state_revision=revision,
            error_code="CANCELLED",
            message="Task cancelled before control submission",
        )
        return MotionExecutionRecord(
            action_name=action.name,
            motion_name=motion.name,
            attempt=attempt,
            status=ExecutionStatus.CANCELLED,
            candidate_name=candidate_name,
            state_revision=revision,
            failure_origin=FailureOrigin.CANCELLATION,
            error_code="CANCELLED",
            message="Task cancelled before control submission",
        )

    def _cancelled_action_result(
        self,
        action: ActionConfig,
        *,
        attempt: int,
        attempts: int,
        motions: tuple[MotionExecutionRecord, ...],
        revision: StateRevision,
        message: str,
    ) -> ActionExecutionResult:
        self._emit(
            TraceEventKind.ACTION_CANCELLED,
            action_name=action.name,
            attempt=attempt,
            state_revision=revision,
            error_code="CANCELLED",
            message=message,
        )
        return ActionExecutionResult(
            action_name=action.name,
            status=ExecutionStatus.CANCELLED,
            attempts=attempts,
            motions=motions,
            error_code="CANCELLED",
            message=message,
        )

    def _finish(
        self,
        actions: list[ActionExecutionResult],
        status: ExecutionStatus,
        error_code: str | None,
        message: str | None,
    ) -> TaskExecutionResult:
        if status is ExecutionStatus.SUCCEEDED:
            if self._state is not AsyncTaskRuntimeState.STOPPED:
                self._state = AsyncTaskRuntimeState.SUCCEEDED
            kind = TraceEventKind.TASK_SUCCEEDED
        elif status is ExecutionStatus.CANCELLED:
            if self._state is not AsyncTaskRuntimeState.STOPPED:
                self._state = AsyncTaskRuntimeState.CANCELLED
            kind = TraceEventKind.TASK_CANCELLED
        else:
            if self._state is not AsyncTaskRuntimeState.STOPPED:
                self._state = AsyncTaskRuntimeState.FAILED
            kind = TraceEventKind.TASK_FAILED
        self._emit(kind, error_code=error_code, message=message)
        return TaskExecutionResult(
            task_name=self.plan.task.task.name,
            status=status,
            actions=tuple(actions),
            trace=tuple(self._trace),
            error_code=error_code,
            message=message,
        )

    def _emit(
        self,
        kind: TraceEventKind,
        *,
        action_name: str | None = None,
        motion_name: str | None = None,
        attempt: int | None = None,
        candidate_name: str | None = None,
        state_revision: StateRevision | None = None,
        checkpoint_id: str | None = None,
        error_code: str | None = None,
        message: str | None = None,
    ) -> None:
        self._trace.append(
            TraceEvent(
                sequence=len(self._trace) + 1,
                kind=kind,
                action_name=action_name,
                motion_name=motion_name,
                attempt=attempt,
                candidate_name=candidate_name,
                state_revision=state_revision,
                checkpoint_id=checkpoint_id,
                error_code=error_code,
                message=message,
            )
        )


__all__ = ["AsyncTaskRuntime", "AsyncTaskRuntimeState"]
