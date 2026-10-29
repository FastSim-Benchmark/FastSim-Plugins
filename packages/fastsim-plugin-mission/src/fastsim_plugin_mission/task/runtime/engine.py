"""Generic synchronous state machine for one immutable Task."""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass, replace
from enum import StrEnum
from typing import TypeVar

from fastsim_plugin_mission.task.actions import DefinitionValidationContext, validate_task
from fastsim_plugin_mission.task.config.admission import AdmittedTask
from fastsim_plugin_mission.task.config.enums import ActionType
from fastsim_plugin_mission.task.config.models import ActionConfig, TaskConfig
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions.models import (
    JointMotion,
    MotionConfig,
    MultiPoseMotion,
    NavigationMotion,
    PoseMotion,
)
from fastsim_plugin_mission.task.ports.models import (
    EEPoseSolveRequest,
    JointSolveRequest,
    MotionExecutionCommand,
    MotionHandle,
    MotionResult,
    MotionStatus,
    MultiEEPoseSolveRequest,
    PoseResolutionRequest,
    SimulatorState,
    SolveResult,
    SolveStatus,
    StateRevision,
    TimedTrajectory,
    validate_physical_trajectory_provenance,
)
from fastsim_plugin_mission.task.ports.routing import state_control_group
from fastsim_plugin_mission.task.ports.simulator import (
    ProjectedMotionAdmissionError,
    ProjectedMotionAdmissionErrorCode,
    ProjectedMotionAdmissionPort,
    SimulatorPort,
)
from fastsim_plugin_mission.task.ports.solver import MultiEEPoseSolverPort, SolverPort
from fastsim_plugin_mission.task.pose.models import PoseEntry, PoseFrame
from fastsim_plugin_mission.task.result import Err, Ok, Result
from fastsim_plugin_mission.task.runtime.cancellation import CancellationToken
from fastsim_plugin_mission.task.runtime.effect_guard import find_unsupported_effect
from fastsim_plugin_mission.task.runtime.results import (
    ActionExecutionResult,
    ExecutionStatus,
    FailureOrigin,
    MotionExecutionRecord,
    TaskExecutionResult,
    TraceEvent,
    TraceEventKind,
)

_SolveRequest = TypeVar("_SolveRequest", JointSolveRequest, MultiEEPoseSolveRequest)


class EngineState(StrEnum):
    IDLE = "idle"
    VALIDATING = "validating"
    RUNNING = "running"
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELLED = "cancelled"


@dataclass(frozen=True, slots=True)
class _PlanOutcome:
    status: ExecutionStatus
    trajectory: TimedTrajectory | None
    candidate_name: str | None
    state_revision: StateRevision
    error_code: str | None = None
    message: str | None = None
    failure_origin: FailureOrigin | None = None
    binding_index: int | None = None
    resolved_target: PoseEntry | None = None
    resolved_targets: Mapping[str, PoseEntry] | None = None


@dataclass(frozen=True, slots=True)
class _BindingInfo:
    index: int
    candidate_names: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class EngineError:
    """A typed engine lifecycle or construction failure."""

    code: str
    message: str


class TaskExecutionEngine:
    """Single-use synchronous state machine with no Action subclass dispatch."""

    def __init__(
        self,
        task: TaskConfig | AdmittedTask,
        solver: SolverPort | None,
        simulator: SimulatorPort,
        *,
        wait_poll_seconds: float = 0.05,
    ) -> None:
        self._initialization_error = (
            EngineError(
                code="INVALID_WAIT_POLL_SECONDS",
                message="wait_poll_seconds must be > 0",
            )
            if wait_poll_seconds <= 0.0
            else None
        )
        if isinstance(task, AdmittedTask):
            self.task = task.task
            self._admitted_task: AdmittedTask | None = task
        else:
            self.task = task
            self._admitted_task = None
        self.solver = solver
        self.simulator = simulator
        self.wait_poll_seconds = max(float(wait_poll_seconds), 0.001)
        self.state = EngineState.IDLE
        self._trace: list[TraceEvent] = []

    def run(
        self,
        cancellation: CancellationToken | None = None,
    ) -> Result[TaskExecutionResult, EngineError]:
        if self._initialization_error is not None:
            return Err(self._initialization_error)
        if self.state is not EngineState.IDLE:
            return Err(
                EngineError(
                    code="ENGINE_ALREADY_RUN",
                    message="TaskExecutionEngine is single-use",
                )
            )
        token = cancellation or CancellationToken()
        self.state = EngineState.VALIDATING
        self._emit(TraceEventKind.TASK_STARTED)

        unsupported_effect = find_unsupported_effect(self.task.actions)
        if unsupported_effect is not None:
            return Ok(
                self._finish_without_action(
                    ExecutionStatus.FAILED,
                    unsupported_effect.error_code,
                    unsupported_effect.message,
                )
            )

        try:
            initial_state = self.simulator.read_state()
            context = DefinitionValidationContext(
                motion_joint_names={
                    (action.robot, motion.name): frozenset(
                        initial_state.arm_joint_names[
                            (action.robot, state_control_group(initial_state, action.robot, motion.joints))
                        ]
                    )
                    for action in self.task.actions
                    for motion in action.motion_list
                    if isinstance(motion, JointMotion)
                    and action.type in {ActionType.MOVE_TO_JOINT_STATE, ActionType.RESTORE_JOINT_STATE}
                }
            )
            validate_task(self.task, context=context)
        except ConfigurationError as error:
            return Ok(
                self._finish_without_action(
                    ExecutionStatus.FAILED,
                    "CONFIGURATION_ERROR",
                    str(error),
                )
            )
        except Exception as error:
            return Ok(
                self._finish_without_action(
                    ExecutionStatus.FAILED,
                    "PORT_ERROR",
                    f"read_state failed during preflight: {type(error).__name__}: {error}",
                )
            )

        if token.is_cancelled:
            return Ok(
                self._finish_without_action(
                    ExecutionStatus.CANCELLED,
                    "CANCELLED",
                    "Task cancelled before execution",
                )
            )

        self.state = EngineState.RUNNING
        action_results: list[ActionExecutionResult] = []
        for action in self.task.actions:
            action_result = self._execute_action_with_recovery(action, token)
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
        return Ok(self._finish(action_results, ExecutionStatus.SUCCEEDED, None, None))

    def _execute_action_with_recovery(
        self,
        action: ActionConfig,
        token: CancellationToken,
    ) -> ActionExecutionResult:
        from fastsim_plugin_mission.task.recovery.retry import decide_retry

        if token.is_cancelled:
            return self._execute_action(action, token, attempt=1)

        snapshot = None
        if self.task.policy.snapshot.enabled:
            try:
                snapshot = self.simulator.create_snapshot()
            except Exception as error:
                message = (
                    f"create_snapshot failed before Action {action.name!r}: "
                    f"{type(error).__name__}: {error}"
                )
                self._emit(
                    TraceEventKind.ACTION_FAILED,
                    action_name=action.name,
                    attempt=1,
                    error_code="SNAPSHOT_CREATE_FAILED",
                    message=message,
                )
                return ActionExecutionResult(
                    action_name=action.name,
                    status=ExecutionStatus.FAILED,
                    attempts=0,
                    motions=(),
                    error_code="SNAPSHOT_CREATE_FAILED",
                    message=message,
                )
            self._emit(
                TraceEventKind.SNAPSHOT_CREATED,
                action_name=action.name,
                attempt=1,
                state_revision=snapshot.state_revision,
                checkpoint_id=snapshot.id,
            )

        all_records: list[MotionExecutionRecord] = []
        attempt = 1
        while True:
            attempt_result = self._execute_action(action, token, attempt=attempt)
            all_records.extend(attempt_result.motions)
            if attempt_result.status is not ExecutionStatus.FAILED:
                return ActionExecutionResult(
                    action_name=action.name,
                    status=attempt_result.status,
                    attempts=attempt,
                    motions=tuple(all_records),
                    error_code=attempt_result.error_code,
                    message=attempt_result.message,
                )
            decision = decide_retry(
                attempt_result,
                self.task.policy.retry,
                attempt=attempt,
            )
            if not decision.retry:
                return ActionExecutionResult(
                    action_name=action.name,
                    status=ExecutionStatus.FAILED,
                    attempts=attempt,
                    motions=tuple(all_records),
                    error_code=attempt_result.error_code,
                    message=attempt_result.message,
                )
            if snapshot is None:
                message = "retryable Simulator failure has no pre-Action snapshot"
                return ActionExecutionResult(
                    action_name=action.name,
                    status=ExecutionStatus.FAILED,
                    attempts=attempt,
                    motions=tuple(all_records),
                    error_code="SNAPSHOT_REQUIRED",
                    message=message,
                )
            try:
                restored_state = self.simulator.restore_snapshot(snapshot)
            except Exception as error:
                message = (
                    f"restore_snapshot failed for Action {action.name!r}: "
                    f"{type(error).__name__}: {error}"
                )
                self._emit(
                    TraceEventKind.ACTION_FAILED,
                    action_name=action.name,
                    attempt=attempt,
                    error_code="SNAPSHOT_RESTORE_FAILED",
                    message=message,
                )
                return ActionExecutionResult(
                    action_name=action.name,
                    status=ExecutionStatus.FAILED,
                    attempts=attempt,
                    motions=tuple(all_records),
                    error_code="SNAPSHOT_RESTORE_FAILED",
                    message=message,
                )
            self._emit(
                TraceEventKind.SNAPSHOT_RESTORED,
                action_name=action.name,
                attempt=attempt,
                state_revision=restored_state.revision,
                checkpoint_id=snapshot.id,
                message="attempt-local pose, candidate, and trajectory values discarded",
            )
            attempt += 1
            self._emit(
                TraceEventKind.RETRY_STARTED,
                action_name=action.name,
                attempt=attempt,
                state_revision=restored_state.revision,
                message=decision.reason,
            )

    def _execute_action(
        self,
        action: ActionConfig,
        token: CancellationToken,
        *,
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
            record = self._execute_motion(
                action,
                motion,
                token,
                attempt,
                binding_selections,
            )
            records.append(record)
            if record.status is not ExecutionStatus.SUCCEEDED:
                kind = (
                    TraceEventKind.ACTION_CANCELLED
                    if record.status is ExecutionStatus.CANCELLED
                    else TraceEventKind.ACTION_FAILED
                )
                self._emit(
                    kind,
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

    def _execute_motion(
        self,
        action: ActionConfig,
        motion: MotionConfig,
        token: CancellationToken,
        attempt: int,
        binding_selections: dict[int, str],
    ) -> MotionExecutionRecord:
        if token.is_cancelled:
            return self._cancelled_record(action, motion, attempt, 0, None)
        try:
            state = self.simulator.read_state()
        except Exception as error:
            return self._failed_record(
                action,
                motion,
                attempt,
                0,
                "PORT_ERROR",
                f"read_state failed: {type(error).__name__}: {error}",
            )

        self._emit(
            TraceEventKind.MOTION_PLANNING,
            action_name=action.name,
            motion_name=motion.name,
            attempt=attempt,
            state_revision=state.revision,
        )
        plan = self._plan_motion(
            action,
            motion,
            state,
            token,
            attempt,
            binding_selections,
        )
        if plan.status is not ExecutionStatus.SUCCEEDED:
            self._emit(
                (
                    TraceEventKind.MOTION_CANCELLED
                    if plan.status is ExecutionStatus.CANCELLED
                    else TraceEventKind.MOTION_FAILED
                ),
                action_name=action.name,
                motion_name=motion.name,
                attempt=attempt,
                candidate_name=plan.candidate_name,
                state_revision=plan.state_revision,
                error_code=plan.error_code,
                message=plan.message,
            )
            return MotionExecutionRecord(
                action_name=action.name,
                motion_name=motion.name,
                attempt=attempt,
                status=plan.status,
                candidate_name=plan.candidate_name,
                state_revision=plan.state_revision,
                error_code=plan.error_code,
                message=plan.message,
                failure_origin=plan.failure_origin,
            )
        if plan.binding_index is not None and plan.candidate_name is not None:
            binding_selections[plan.binding_index] = plan.candidate_name
        if token.is_cancelled:
            return self._cancelled_record(
                action, motion, attempt, state.revision, plan.candidate_name
            )

        command = MotionExecutionCommand(
            motion=motion,
            trajectory=plan.trajectory,
            state_revision=state.revision,
            resolved_target=plan.resolved_target,
            resolved_targets=plan.resolved_targets,
        )
        provenance = (
            plan.trajectory.provenance
            if plan.trajectory is not None
            else None
        )
        if provenance is not None:
            provenance_validation = validate_physical_trajectory_provenance(
                provenance
            )
            if isinstance(provenance_validation, Err):
                return self._failed_record(
                    action,
                    motion,
                    attempt,
                    state.revision,
                    "PROJECTED_MOTION_PROVENANCE_INVALID",
                    provenance_validation.error.message,
                    plan.candidate_name,
                )
            if not isinstance(self.simulator, ProjectedMotionAdmissionPort):
                return self._failed_record(
                    action,
                    motion,
                    attempt,
                    state.revision,
                    "PROJECTED_MOTION_ADMISSION_REQUIRED",
                    "projected trajectory requires an atomic current-basis and carrier-hold gate",
                    plan.candidate_name,
                )
            admitted = self.simulator.submit_projected_motion(command)
            match admitted:
                case Err(admission_error) if (
                    isinstance(admission_error, ProjectedMotionAdmissionError)
                    and isinstance(
                        admission_error.code,
                        ProjectedMotionAdmissionErrorCode,
                    )
                    and isinstance(admission_error.message, str)
                    and bool(admission_error.message.strip())
                ):
                    return self._failed_record(
                        action,
                        motion,
                        attempt,
                        state.revision,
                        f"PROJECTED_MOTION_{admission_error.code.value.upper()}",
                        admission_error.message,
                        plan.candidate_name,
                    )
                case Ok(handle) if isinstance(handle, MotionHandle):
                    pass
                case _:
                    return self._failed_record(
                        action,
                        motion,
                        attempt,
                        state.revision,
                        "PROJECTED_MOTION_ADMISSION_INVALID",
                        "projected motion authority returned an invalid Result value",
                        plan.candidate_name,
                    )
        else:
            try:
                handle = self.simulator.submit_motion(command)
            except Exception as error:
                return self._failed_record(
                    action,
                    motion,
                    attempt,
                    state.revision,
                    "PORT_ERROR",
                    f"submit_motion failed: {type(error).__name__}: {error}",
                    plan.candidate_name,
                )
        self._emit(
            TraceEventKind.MOTION_SUBMITTED,
            action_name=action.name,
            motion_name=motion.name,
            attempt=attempt,
            candidate_name=plan.candidate_name,
            state_revision=state.revision,
        )

        cancel_requested = False
        while True:
            if token.is_cancelled and not cancel_requested:
                try:
                    self.simulator.cancel_motion(handle)
                except Exception as error:
                    return self._failed_record(
                        action,
                        motion,
                        attempt,
                        state.revision,
                        "PORT_ERROR",
                        f"cancel_motion failed: {type(error).__name__}: {error}",
                        plan.candidate_name,
                    )
                cancel_requested = True
                self._emit(
                    TraceEventKind.MOTION_CANCEL_REQUESTED,
                    action_name=action.name,
                    motion_name=motion.name,
                    attempt=attempt,
                    candidate_name=plan.candidate_name,
                    state_revision=state.revision,
                )
            try:
                result = self.simulator.wait_motion(
                    handle, timeout=self.wait_poll_seconds
                )
                break
            except TimeoutError:
                token.wait(min(self.wait_poll_seconds, 0.01))
                continue
            except Exception as error:
                return self._failed_record(
                    action,
                    motion,
                    attempt,
                    state.revision,
                    "PORT_ERROR",
                    f"wait_motion failed: {type(error).__name__}: {error}",
                    plan.candidate_name,
                )

        return self._record_simulator_result(
            action,
            motion,
            attempt,
            plan.candidate_name,
            result,
            cancelled=cancel_requested or token.is_cancelled,
        )

    def _plan_motion(
        self,
        action: ActionConfig,
        motion: MotionConfig,
        state: SimulatorState,
        token: CancellationToken,
        attempt: int,
        binding_selections: dict[int, str],
    ) -> _PlanOutcome:
        if isinstance(motion, JointMotion):
            if motion.solver_profile is None:
                return _PlanOutcome(
                    status=ExecutionStatus.SUCCEEDED,
                    trajectory=None,
                    candidate_name=None,
                    state_revision=state.revision,
                )
            if self.solver is None:
                return self._solver_port_required(
                    motion.solver_profile, state.revision
                )
            request = JointSolveRequest(
                robot=action.robot,
                arm=state_control_group(state, motion.robot, motion.joints),
                motion=motion,
                solver_profile=motion.solver_profile,
                joint_targets=motion.joints,
                state=state,
            )
            return self._one_solve(
                self.solver.solve_joint,
                request,
                state.revision,
                token,
            )
        if isinstance(motion, NavigationMotion):
            if motion.solver_profile is None:
                return _PlanOutcome(
                    status=ExecutionStatus.SUCCEEDED,
                    trajectory=None,
                    candidate_name=None,
                    state_revision=state.revision,
                )
            if self.solver is None:
                return self._solver_port_required(
                    motion.solver_profile, state.revision
                )
            request = JointSolveRequest(
                robot=action.robot,
                arm=None,
                motion=motion,
                solver_profile=motion.solver_profile,
                joint_targets={
                    "base_x": motion.pose.x,
                    "base_y": motion.pose.y,
                    "base_yaw": motion.pose.yaw,
                },
                state=state,
            )
            return self._one_solve(
                self.solver.solve_joint,
                request,
                state.revision,
                token,
            )
        if isinstance(motion, MultiPoseMotion):
            return self._plan_multi_pose(action, motion, state, token)
        assert isinstance(motion, PoseMotion)
        if any(motion.target.world_offset_m):
            return _PlanOutcome(
                status=ExecutionStatus.FAILED,
                trajectory=None,
                candidate_name=None,
                state_revision=state.revision,
                error_code="POSE_TARGET_WORLD_OFFSET_UNSUPPORTED",
                message=(
                    "the retained synchronous Task runtime cannot resolve PoseTarget "
                    "world_offset_m; use the installed MissionPlugin planning capture"
                ),
                failure_origin=FailureOrigin.CONFIGURATION,
            )
        if motion.target.trans:
            return _PlanOutcome(
                status=ExecutionStatus.FAILED,
                trajectory=None,
                candidate_name=None,
                state_revision=state.revision,
                error_code="POSE_TARGET_TRANS_UNSUPPORTED",
                message=(
                    "the retained synchronous Task runtime cannot resolve PoseTarget "
                    "trans relations; use the installed MissionPlugin planning capture"
                ),
                failure_origin=FailureOrigin.CONFIGURATION,
            )
        candidate_result = self._pose_candidates(action, motion)
        match candidate_result:
            case Err():
                candidates = None
            case Ok(value):
                candidates = value
        if candidates is None:
            return _PlanOutcome(
                status=ExecutionStatus.FAILED,
                trajectory=None,
                candidate_name=None,
                state_revision=state.revision,
                error_code="TASK_NOT_ADMITTED",
                message=(
                    f"Pose Motion {motion.name!r} uses external pose data; "
                    "freeze it during Task admission before execution"
                ),
                failure_origin=FailureOrigin.CONFIGURATION,
            )

        binding = self._binding_for_motion(action, motion)
        if binding is not None:
            selected = binding_selections.get(binding.index)
            allowed_names = (
                (selected,) if selected is not None else binding.candidate_names
            )
            allowed = set(allowed_names)
            candidates = tuple(
                candidate for candidate in candidates if candidate.name in allowed
            )
            if not candidates:
                return _PlanOutcome(
                    status=ExecutionStatus.FAILED,
                    trajectory=None,
                    candidate_name=selected,
                    state_revision=state.revision,
                    error_code="POSE_BINDING_CANDIDATE_MISSING",
                    message=(
                        f"Motion {motion.name!r} has no admitted candidate for "
                        f"pose binding selection {selected!r}"
                    ),
                    failure_origin=FailureOrigin.CONFIGURATION,
                    binding_index=binding.index,
                )

        binding_index = binding.index if binding is not None else None
        last_result: SolveResult | None = None
        last_candidate: PoseEntry | None = None
        for candidate in candidates:
            if token.is_cancelled:
                return _PlanOutcome(
                    status=ExecutionStatus.CANCELLED,
                    trajectory=None,
                    candidate_name=candidate.name,
                    state_revision=state.revision,
                    error_code="CANCELLED",
                    message="Task cancelled during planning",
                    failure_origin=FailureOrigin.CANCELLATION,
                    binding_index=binding_index,
                )
            last_candidate = candidate
            try:
                resolved = self.simulator.resolve_pose(
                    PoseResolutionRequest(
                        robot=action.robot,
                        arm=motion.ee,
                        pose=motion.target.pose,
                        candidate=candidate,
                        state_revision=state.revision,
                    )
                )
                if resolved.name != candidate.name:
                    return _PlanOutcome(
                        status=ExecutionStatus.FAILED,
                        trajectory=None,
                        candidate_name=candidate.name,
                        state_revision=state.revision,
                        error_code="PORT_CONTRACT_ERROR",
                        message=(
                            "Simulator resolve_pose changed candidate name from "
                            f"{candidate.name!r} to {resolved.name!r}"
                        ),
                        failure_origin=FailureOrigin.PORT,
                        binding_index=binding_index,
                    )
                if motion.solver_profile is None:
                    result = None
                elif self.solver is None:
                    return self._with_binding(
                        self._solver_port_required(
                            motion.solver_profile,
                            state.revision,
                            candidate.name,
                        ),
                        binding_index,
                    )
                else:
                    result = self.solver.solve_ee_pose(
                        EEPoseSolveRequest(
                            robot=action.robot,
                            arm=state_control_group(state, motion.robot),
                            motion=motion,
                            solver_profile=motion.solver_profile,
                            target=resolved,
                            state=state,
                        )
                    )
            except Exception as error:
                return _PlanOutcome(
                    status=ExecutionStatus.FAILED,
                    trajectory=None,
                    candidate_name=candidate.name,
                    state_revision=state.revision,
                    error_code="PORT_ERROR",
                    message=f"pose planning failed: {type(error).__name__}: {error}",
                    failure_origin=FailureOrigin.PORT,
                    binding_index=binding_index,
                )
            if result is None:
                return _PlanOutcome(
                    status=ExecutionStatus.SUCCEEDED,
                    trajectory=None,
                    candidate_name=candidate.name,
                    state_revision=state.revision,
                    binding_index=binding_index,
                    resolved_target=resolved,
                )
            last_result = result
            if result.status is SolveStatus.SUCCEEDED:
                return _PlanOutcome(
                    status=ExecutionStatus.SUCCEEDED,
                    trajectory=result.trajectory,
                    candidate_name=candidate.name,
                    state_revision=state.revision,
                    binding_index=binding_index,
                    resolved_target=resolved,
                )
            if result.status is SolveStatus.NO_SOLUTION:
                self._emit(
                    TraceEventKind.SOLVER_CANDIDATE_REJECTED,
                    action_name=action.name,
                    motion_name=motion.name,
                    attempt=attempt,
                    candidate_name=candidate.name,
                    state_revision=state.revision,
                    error_code=result.error_code,
                    message=result.message,
                )
                continue
            failure = self._solve_failure(result, state.revision, candidate.name)
            return self._with_binding(failure, binding_index)
        assert last_result is not None and last_candidate is not None
        failure = self._solve_failure(last_result, state.revision, last_candidate.name)
        return self._with_binding(failure, binding_index)

    @staticmethod
    def _with_binding(
        outcome: _PlanOutcome,
        binding_index: int | None,
    ) -> _PlanOutcome:
        return _PlanOutcome(
            status=outcome.status,
            trajectory=outcome.trajectory,
            candidate_name=outcome.candidate_name,
            state_revision=outcome.state_revision,
            error_code=outcome.error_code,
            message=outcome.message,
            failure_origin=outcome.failure_origin,
            binding_index=binding_index,
            resolved_target=outcome.resolved_target,
            resolved_targets=outcome.resolved_targets,
        )

    def _plan_multi_pose(
        self, action: ActionConfig, motion: MultiPoseMotion, state: SimulatorState, token: CancellationToken,
    ) -> _PlanOutcome:
        if any(
            target.trans or any(target.world_offset_m) or target.pose.frame is not PoseFrame.WORLD
            for target in motion.targets.values()
        ):
            return _PlanOutcome(
                status=ExecutionStatus.FAILED, trajectory=None, candidate_name=None, state_revision=state.revision,
                error_code="MULTI_EE_CAPTURE_REQUIRED",
                message="dynamic multi-EE targets require the installed MissionPlugin planning capture",
                failure_origin=FailureOrigin.CONFIGURATION,
            )
        if self.solver is None:
            return self._solver_port_required(motion.solver_profile, state.revision)
        if not isinstance(self.solver, MultiEEPoseSolverPort):
            return _PlanOutcome(
                status=ExecutionStatus.FAILED, trajectory=None, candidate_name=None, state_revision=state.revision,
                error_code="MULTI_EE_SOLVER_PORT_REQUIRED",
                message="simultaneous targets require a MultiEEPoseSolverPort adapter",
                failure_origin=FailureOrigin.CONFIGURATION,
            )
        targets: dict[str, PoseEntry] = {}
        for ee, target in motion.targets.items():
            if self._admitted_task is not None:
                admitted = self._admitted_task.candidates_for(action.name, motion.name, ee=ee)
                entries = admitted.value if isinstance(admitted, Ok) else None
            else:
                entries = target.pose.data if isinstance(target.pose.data, tuple) else None
            if entries is None:
                return _PlanOutcome(
                    status=ExecutionStatus.FAILED, trajectory=None, candidate_name=None, state_revision=state.revision,
                    error_code="TASK_NOT_ADMITTED", message=f"multi-EE target {ee!r} has no frozen pose data",
                    failure_origin=FailureOrigin.CONFIGURATION,
                )
            if len(entries) != 1:
                return _PlanOutcome(
                    status=ExecutionStatus.FAILED, trajectory=None, candidate_name=None, state_revision=state.revision,
                    error_code="MULTI_EE_CANDIDATES_UNSUPPORTED",
                    message="each simultaneous EE requires one frozen target",
                    failure_origin=FailureOrigin.CONFIGURATION,
                )
            targets[ee] = entries[0]
        try:
            request = MultiEEPoseSolveRequest(
                robot=action.robot, arm=state_control_group(state, motion.robot), motion=motion,
                solver_profile=motion.solver_profile, targets=targets, state=state,
            )
        except ConfigurationError as error:
            return _PlanOutcome(
                status=ExecutionStatus.FAILED, trajectory=None, candidate_name=None, state_revision=state.revision,
                error_code="MULTI_EE_CONTROL_GROUP_REQUIRED", message=error.message,
                failure_origin=FailureOrigin.CONFIGURATION,
            )
        outcome = self._one_solve(self.solver.solve_multi_ee_pose, request, state.revision, token)
        if outcome.status is ExecutionStatus.SUCCEEDED:
            return replace(outcome, resolved_targets=request.targets)
        return outcome

    def _pose_candidates(
        self,
        action: ActionConfig,
        motion: PoseMotion,
    ) -> Result[tuple[PoseEntry, ...], EngineError]:
        if self._admitted_task is not None:
            admitted = self._admitted_task.candidates_for(action.name, motion.name)
            match admitted:
                case Err(error):
                    return Err(
                        EngineError(code=error.code, message=error.message)
                    )
                case Ok(entries):
                    return Ok(entries)
        if isinstance(motion.target.pose.data, tuple):
            return Ok(motion.target.pose.data)
        return Err(
            EngineError(
                code="TASK_NOT_ADMITTED",
                message=(
                    f"no admitted pose candidates for Action {action.name!r}, "
                    f"Motion {motion.name!r}"
                ),
            )
        )

    def _binding_for_motion(
        self,
        action: ActionConfig,
        motion: PoseMotion,
    ) -> _BindingInfo | None:
        if self._admitted_task is not None:
            admitted_binding = self._admitted_task.binding_for_motion(
                action.name, motion.name
            )
            if admitted_binding is None:
                return None
            return _BindingInfo(
                index=admitted_binding.index,
                candidate_names=admitted_binding.candidate_names,
            )
        if action.special is None:
            return None
        motion_by_name = {item.name: item for item in action.motion_list}
        for index, pose_binding in enumerate(action.special.pose_bindings):
            if motion.name not in pose_binding.motions:
                continue
            entry_lists: list[tuple[PoseEntry, ...]] = []
            for motion_name in pose_binding.motions:
                bound = motion_by_name[motion_name]
                assert isinstance(bound, PoseMotion)
                if not isinstance(bound.target.pose.data, tuple):
                    raise KeyError((action.name, bound.name))
                entry_lists.append(bound.target.pose.data)
            common = set.intersection(
                *({entry.name for entry in entries} for entries in entry_lists)
            )
            ordered = tuple(
                entry.name for entry in entry_lists[0] if entry.name in common
            )
            return _BindingInfo(index=index, candidate_names=ordered)
        return None

    def _one_solve(
        self,
        solve: Callable[[_SolveRequest], SolveResult],
        request: _SolveRequest,
        revision: StateRevision,
        token: CancellationToken,
    ) -> _PlanOutcome:
        try:
            result = solve(request)
        except Exception as error:
            return _PlanOutcome(
                status=ExecutionStatus.FAILED,
                trajectory=None,
                candidate_name=None,
                state_revision=revision,
                error_code="PORT_ERROR",
                message=f"solver call failed: {type(error).__name__}: {error}",
                failure_origin=FailureOrigin.PORT,
            )
        if token.is_cancelled or result.status is SolveStatus.CANCELLED:
            return _PlanOutcome(
                status=ExecutionStatus.CANCELLED,
                trajectory=None,
                candidate_name=None,
                state_revision=revision,
                error_code="CANCELLED",
                message=result.message or "Task cancelled during planning",
                failure_origin=FailureOrigin.CANCELLATION,
            )
        if result.status is SolveStatus.SUCCEEDED:
            return _PlanOutcome(
                status=ExecutionStatus.SUCCEEDED,
                trajectory=result.trajectory,
                candidate_name=None,
                state_revision=revision,
            )
        return self._solve_failure(result, revision, None)

    @staticmethod
    def _solver_port_required(
        solver_profile: str,
        revision: StateRevision,
        candidate_name: str | None = None,
    ) -> _PlanOutcome:
        return _PlanOutcome(
            status=ExecutionStatus.FAILED,
            trajectory=None,
            candidate_name=candidate_name,
            state_revision=revision,
            error_code="SOLVER_PORT_REQUIRED",
            message=(
                f"solver_profile {solver_profile!r} requires a SolverPort adapter"
            ),
            failure_origin=FailureOrigin.CONFIGURATION,
        )

    @staticmethod
    def _solve_failure(
        result: SolveResult,
        revision: StateRevision,
        candidate_name: str | None,
    ) -> _PlanOutcome:
        status = (
            ExecutionStatus.CANCELLED
            if result.status is SolveStatus.CANCELLED
            else ExecutionStatus.FAILED
        )
        return _PlanOutcome(
            status=status,
            trajectory=None,
            candidate_name=candidate_name,
            state_revision=revision,
            error_code=result.error_code,
            message=result.message,
            failure_origin=(
                FailureOrigin.CANCELLATION
                if status is ExecutionStatus.CANCELLED
                else FailureOrigin.SOLVER
            ),
        )

    def _record_simulator_result(
        self,
        action: ActionConfig,
        motion: MotionConfig,
        attempt: int,
        candidate_name: str | None,
        result: MotionResult,
        *,
        cancelled: bool,
    ) -> MotionExecutionRecord:
        error_code: str | None
        message: str | None
        if cancelled or result.status is MotionStatus.CANCELLED:
            status = ExecutionStatus.CANCELLED
            kind = TraceEventKind.MOTION_CANCELLED
            error_code = result.error_code or "CANCELLED"
            message = result.message or "Task cancelled during Motion execution"
        elif result.status is MotionStatus.SUCCEEDED:
            status = ExecutionStatus.SUCCEEDED
            kind = TraceEventKind.MOTION_SUCCEEDED
            error_code = None
            message = result.message
        else:
            status = ExecutionStatus.FAILED
            kind = TraceEventKind.MOTION_FAILED
            error_code = result.error_code
            message = result.message
        self._emit(
            kind,
            action_name=action.name,
            motion_name=motion.name,
            attempt=attempt,
            candidate_name=candidate_name,
            state_revision=result.state_revision,
            error_code=error_code,
            message=message,
        )
        return MotionExecutionRecord(
            action_name=action.name,
            motion_name=motion.name,
            attempt=attempt,
            status=status,
            candidate_name=candidate_name,
            state_revision=result.state_revision,
            failure_origin=(
                FailureOrigin.CANCELLATION
                if status is ExecutionStatus.CANCELLED
                else FailureOrigin.SIMULATOR
                if status is ExecutionStatus.FAILED
                else None
            ),
            retry_hint=result.retry_hint,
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
            message="Task cancelled before Motion submission",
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
            message="Task cancelled before Motion submission",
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

    def _finish_without_action(
        self,
        status: ExecutionStatus,
        error_code: str,
        message: str,
    ) -> TaskExecutionResult:
        return self._finish([], status, error_code, message)

    def _finish(
        self,
        actions: list[ActionExecutionResult],
        status: ExecutionStatus,
        error_code: str | None,
        message: str | None,
    ) -> TaskExecutionResult:
        if status is ExecutionStatus.SUCCEEDED:
            self.state = EngineState.SUCCEEDED
            kind = TraceEventKind.TASK_SUCCEEDED
        elif status is ExecutionStatus.CANCELLED:
            self.state = EngineState.CANCELLED
            kind = TraceEventKind.TASK_CANCELLED
        else:
            self.state = EngineState.FAILED
            kind = TraceEventKind.TASK_FAILED
        self._emit(kind, error_code=error_code, message=message)
        return TaskExecutionResult(
            task_name=self.task.name,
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
