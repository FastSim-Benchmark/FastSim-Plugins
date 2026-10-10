from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum
from threading import RLock
from types import MappingProxyType
from typing import TYPE_CHECKING, Protocol, runtime_checkable

from fastsim_plugin_mission.task.unisolver.arm import (
    ArmAlignmentDiagnosticsProvider,
    ArmJointLayoutProvider,
    ArmKinematics,
    ArmLockedJointStateProvider,
    ArmMotionPlanning,
    ArmPlanningContext,
    ArmPlanningContextConsumer,
    ArmSolverModelDescriptor,
    ArmSolverModelDescriptorProvider,
    ArmSolverReferenceLink,
    FkRequest,
    FkResult,
    JointPlanRequest,
    MotionPlanResult,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.arm.protocols import (
    ArmLockedJointStateConsumer,
)
from fastsim_plugin_mission.task.unisolver.core import (
    BackendRegistry,
    Capability,
    Err,
    MotionConfiguration,
    Ok,
    Result,
    SolverDescriptor,
    Transform,
    registry,
)
from fastsim_plugin_mission.task.unisolver.core.protocols import MotionConfigurable
from fastsim_plugin_mission.task.unisolver.navigation import (
    NavigationError,
    NavigationErrorCode,
    NavigationPath,
    NavigationPathPlanner,
    NavigationPathValidationRequest,
    NavigationPathValidationResult,
    NavigationPathValidator,
    NavigationPlanningContext,
    NavigationPlanRequest,
)
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyBackend

if TYPE_CHECKING:
    from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
        CuroboAlignmentFacts,
        SimulationAlignmentFacts,
    )
    from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
        RobotAlignmentSource,
    )


class SolverRole(StrEnum):
    WHOLEBODY = "wholebody"
    ARM = "arm"
    NAVIGATION = "navigation"


@dataclass(frozen=True, slots=True)
class SolverSpec:
    key: str
    backend_id: str
    role: SolverRole
    config: object
    robot_key: str | None = None

    def __post_init__(self) -> None:
        key = str(self.key).strip()
        backend_id = str(self.backend_id).strip().lower()
        if not key or not backend_id:
            raise ValueError("solver key and backend id must be non-empty")
        if not isinstance(self.role, SolverRole):
            raise TypeError("solver role must be a SolverRole")
        object.__setattr__(self, "key", key)
        object.__setattr__(self, "backend_id", backend_id)


class SolverSessionState(StrEnum):
    CREATED = "created"
    PREPARED = "prepared"
    CLOSED = "closed"


class SolverSessionErrorCode(StrEnum):
    INVALID_SPEC = "invalid_spec"
    DUPLICATE_KEY = "duplicate_key"
    UNKNOWN_SOLVER = "unknown_solver"
    WRONG_ROLE = "wrong_role"
    UNSUPPORTED_CAPABILITY = "unsupported_capability"
    INVALID_BACKEND = "invalid_backend"
    NOT_PREPARED = "not_prepared"
    CLOSED = "closed"
    CONTEXT_REQUIRED = "context_required"
    CONTEXT_UPDATE_FAILED = "context_update_failed"
    BACKEND_CREATION_FAILED = "backend_creation_failed"
    BACKEND_PREPARE_FAILED = "backend_prepare_failed"
    BACKEND_FAILURE = "backend_failure"
    BACKEND_CLOSE_FAILED = "backend_close_failed"
    ARM_MODEL_DESCRIPTOR_REQUIRED = "arm_model_descriptor_required"
    ARM_MODEL_DESCRIPTOR_INVALID = "arm_model_descriptor_invalid"
    ARM_JOINT_LAYOUT_REQUIRED = "arm_joint_layout_required"
    ARM_JOINT_LAYOUT_INVALID = "arm_joint_layout_invalid"
    ARM_ALIGNMENT_PROVIDER_REQUIRED = "arm_alignment_provider_required"
    ARM_ALIGNMENT_SOURCE_INVALID = "arm_alignment_source_invalid"
    ARM_ALIGNMENT_FACTS_INVALID = "arm_alignment_facts_invalid"
    ARM_LOCKED_JOINT_STATE_REQUIRED = "arm_locked_joint_state_required"
    ARM_LOCKED_JOINT_STATE_INVALID = "arm_locked_joint_state_invalid"
    ARM_LOCKED_JOINT_UPDATE_REQUIRED = "arm_locked_joint_update_required"
    ARM_LOCKED_JOINT_UPDATE_FAILED = "arm_locked_joint_update_failed"


@dataclass(frozen=True, slots=True)
class SolverSessionError:
    code: SolverSessionErrorCode
    message: str
    solver_key: str | None = None
    backend_code: str | None = None


@runtime_checkable
class _ManagedArmSolver(
    ArmPlanningContextConsumer,
    ArmMotionPlanning,
    Protocol,
):
    descriptor: SolverDescriptor

    def supports(self, capability: Capability) -> bool: ...

    def close(self) -> None: ...


@runtime_checkable
class _ManagedNavigationSolver(NavigationPathPlanner, Protocol):
    descriptor: SolverDescriptor

    def supports(self, capability: Capability) -> bool: ...

    def build(self) -> Result[None, NavigationError]: ...

    def cancel(self) -> Result[None, NavigationError]: ...

    def close(self) -> Result[None, NavigationError]: ...


ManagedSolver = _ManagedArmSolver | _ManagedNavigationSolver | WholeBodyBackend


@runtime_checkable
class _PreparableArmSolver(Protocol):
    def prepare(self) -> None: ...


@runtime_checkable
class _ProfiledSolver(Protocol):
    def activate_profile(self, config: object) -> None:
        """Validate and apply parameters without replacing native solver instances."""
        ...


class UniSolverSession:
    """Task-owned facade over exactly the solver backends used by one Task."""

    def __init__(
        self,
        specs: tuple[SolverSpec, ...],
        backends: Mapping[str, ManagedSolver],
    ) -> None:
        self.specs = specs
        resources: dict[tuple[str, str | None], ManagedSolver] = {}
        for spec in specs:
            resource = (spec.backend_id, spec.robot_key)
            existing = resources.setdefault(resource, backends[spec.key])
            if existing is not backends[spec.key]:
                raise ValueError("one robot/backend must own exactly one solver instance")
        self._spec_by_key = MappingProxyType({spec.key: spec for spec in specs})
        self._backends = MappingProxyType(dict(backends))
        self._active_profiles: dict[int, str] = {}
        self._invalid_backends: set[int] = set()
        self._aliases = {
            key: frozenset(alias for alias, other in backends.items() if other is backend)
            for key, backend in backends.items()
        }
        for spec in specs:
            self._active_profiles.setdefault(id(backends[spec.key]), spec.key)
        self._arm_context_keys: set[str] = set()
        self._active_arm_plans: set[str] = set()
        self._cancelled_arm_plans: set[str] = set()
        self._navigation_contexts: dict[str, NavigationPlanningContext] = {}
        self._active_navigation_plans: set[str] = set()
        self._cancelled_navigation_plans: set[str] = set()
        self._state = SolverSessionState.CREATED
        self._lock = RLock()

    @classmethod
    def create(
        cls,
        specs: tuple[SolverSpec, ...],
        *,
        backend_registry: BackendRegistry = registry,
        fixed_models: bool = False,
    ) -> Result[UniSolverSession, SolverSessionError]:
        if type(fixed_models) is not bool:
            return Err(SolverSessionError(SolverSessionErrorCode.INVALID_SPEC, "fixed_models must be a bool"))
        specs = tuple(specs)
        if any(not isinstance(spec, SolverSpec) for spec in specs):
            return Err(
                SolverSessionError(
                    SolverSessionErrorCode.INVALID_SPEC,
                    "session specs must contain only SolverSpec values",
                )
            )
        keys = tuple(spec.key for spec in specs)
        if len(keys) != len(set(keys)):
            return Err(
                SolverSessionError(
                    SolverSessionErrorCode.DUPLICATE_KEY,
                    "solver keys must be unique within a Task-owned session",
                )
            )
        backends: dict[str, ManagedSolver] = {}
        factories = backend_registry.create_scope()
        groups: dict[tuple[str, str | None], list[SolverSpec]] = {}
        for spec in specs:
            groups.setdefault((spec.backend_id, spec.robot_key), []).append(spec)
        for selections in groups.values():
            spec = selections[0]
            if any(selection.role is not spec.role for selection in selections):
                cleanup_errors = _close_backends(tuple(backends.values()))
                return Err(SolverSessionError(
                    SolverSessionErrorCode.INVALID_SPEC,
                    _with_cleanup_errors("one robot/backend cannot have multiple solver roles", cleanup_errors),
                    solver_key=spec.key,
                ))
            if fixed_models and any(selection.config != spec.config for selection in selections):
                cleanup_errors = _close_backends(tuple(backends.values()))
                return Err(SolverSessionError(
                    SolverSessionErrorCode.INVALID_SPEC,
                    _with_cleanup_errors("one robot/backend must have one fixed model configuration", cleanup_errors),
                    solver_key=spec.key,
                ))
            created = (factories.create_model(spec.backend_id, spec.config) if fixed_models else
                       factories.create_profiles(spec.backend_id, tuple(selection.config for selection in selections),
                                                  robot_key=spec.robot_key))
            match created:
                case Err(registry_error):
                    cleanup_errors = _close_backends(tuple(backends.values()))
                    return Err(
                        SolverSessionError(
                            SolverSessionErrorCode.BACKEND_CREATION_FAILED,
                            _with_cleanup_errors(str(registry_error), cleanup_errors),
                            solver_key=spec.key,
                        )
                    )
                case Ok(backend):
                    validated = _validate_backend(spec, backend)
            match validated:
                case Err(validation_error):
                    cleanup_errors = _close_backend_objects(
                        (*backends.values(), backend)
                    )
                    return Err(
                        SolverSessionError(
                            validation_error.code,
                            _with_cleanup_errors(
                                validation_error.message,
                                cleanup_errors,
                            ),
                            solver_key=validation_error.solver_key,
                            backend_code=validation_error.backend_code,
                        )
                    )
                case Ok(managed):
                    if any(selection.config != spec.config for selection in selections) and not isinstance(
                        managed, _ProfiledSolver,
                    ):
                        cleanup_errors = _close_backend_objects((*backends.values(), managed))
                        return Err(SolverSessionError(
                            SolverSessionErrorCode.INVALID_BACKEND,
                            _with_cleanup_errors("profile factory requires activate_profile()", cleanup_errors),
                            solver_key=spec.key,
                        ))
                    for selection in selections:
                        backends[selection.key] = managed
        return Ok(cls(specs, backends))

    @property
    def state(self) -> SolverSessionState:
        with self._lock:
            return self._state

    def descriptor(
        self,
        solver_key: str,
    ) -> Result[SolverDescriptor, SolverSessionError]:
        match self._backend(solver_key):
            case Err(error):
                return Err(error)
            case Ok(backend):
                return Ok(backend.descriptor)

    def configure_motion(
        self, solver_key: str, motion: MotionConfiguration,
    ) -> Result[None, SolverSessionError]:
        """Update a resident model between operations and invalidate old captures."""
        with self._lock:
            key = str(solver_key).strip()
            match self._backend(key):
                case Err(error):
                    return Err(error)
                case Ok(backend):
                    pass
            if self._state is not SolverSessionState.PREPARED:
                return Err(SolverSessionError(
                    SolverSessionErrorCode.NOT_PREPARED, "prepare() must complete first", key,
                ))
            if id(backend) in self._invalid_backends:
                return Err(SolverSessionError(
                    SolverSessionErrorCode.BACKEND_FAILURE, "shared solver is invalidated", key,
                ))
            if not isinstance(motion, MotionConfiguration):
                return Err(SolverSessionError(SolverSessionErrorCode.INVALID_SPEC, "expected MotionConfiguration", key))
            if not isinstance(backend, MotionConfigurable) or not backend.supports(Capability.MOTION_CONFIGURATION):
                return Err(SolverSessionError(SolverSessionErrorCode.UNSUPPORTED_CAPABILITY,
                                              "backend does not support fixed-model motion configuration", key))
            aliases = self._aliases[key]
            if aliases & (self._active_arm_plans | self._active_navigation_plans):
                return Err(SolverSessionError(SolverSessionErrorCode.BACKEND_FAILURE,
                                              "cannot configure the shared solver while it is planning", key))
            try:
                backend.configure_motion(motion)
            except (ValueError, TypeError) as error:
                return Err(_backend_failure(key, "configure_motion", error, code=SolverSessionErrorCode.INVALID_SPEC))
            except Exception as error:
                self._invalid_backends.add(id(backend))
                self._arm_context_keys.difference_update(aliases)
                return Err(_backend_failure(key, "configure_motion", error))
            self._arm_context_keys.difference_update(aliases)
            for alias in aliases:
                self._navigation_contexts.pop(alias, None)
            return Ok(None)

    def solve_fk(
        self, solver_key: str, request: FkRequest,
    ) -> Result[FkResult, SolverSessionError]:
        """Compute FK on the resident model, including before world alignment."""
        key = str(solver_key).strip()
        with self._lock:
            match self._arm_backend(key):
                case Err(error):
                    return Err(error)
                case Ok(backend):
                    pass
            if not isinstance(request, FkRequest):
                return Err(SolverSessionError(SolverSessionErrorCode.INVALID_SPEC, "expected FkRequest", key))
            if not isinstance(backend, ArmKinematics) or not backend.supports(Capability.ARM_FK):
                return Err(SolverSessionError(
                    SolverSessionErrorCode.UNSUPPORTED_CAPABILITY, "arm backend does not support FK", key,
                ))
            if self._aliases[key] & self._active_arm_plans:
                return Err(_arm_busy_error(key, "solve_fk", SolverSessionErrorCode.BACKEND_FAILURE))
            try:
                result = backend.solve_fk(request)
            except Exception as error:
                return Err(_backend_failure(key, "solve_fk", error))
            if not isinstance(result, FkResult) or result.end_effector_pose.frame_id != request.state.frame_id:
                return Err(SolverSessionError(
                    SolverSessionErrorCode.INVALID_BACKEND, "arm backend returned invalid FK or frame", key,
                ))
            return Ok(result)

    def arm_model_descriptor(
        self,
        solver_key: str,
    ) -> Result[ArmSolverModelDescriptor, SolverSessionError]:
        """Return the model contract published by the loaded arm backend."""

        with self._lock:
            match self._arm_backend(solver_key):
                case Err(error):
                    return Err(error)
                case Ok(backend):
                    pass
            if not isinstance(backend, ArmSolverModelDescriptorProvider):
                return Err(
                    SolverSessionError(
                        SolverSessionErrorCode.ARM_MODEL_DESCRIPTOR_REQUIRED,
                        "arm backend does not publish its loaded model descriptor",
                        solver_key=solver_key,
                    )
                )
            try:
                descriptor = backend.arm_model_descriptor
            except Exception as error:
                return Err(_backend_failure(solver_key, "arm_model_descriptor", error))
            if not _valid_arm_model_descriptor(descriptor):
                return Err(
                    SolverSessionError(
                        SolverSessionErrorCode.ARM_MODEL_DESCRIPTOR_INVALID,
                        "arm backend published an invalid loaded model descriptor",
                        solver_key=solver_key,
                    )
                )
            return Ok(descriptor)

    def arm_joint_names(
        self,
        solver_key: str,
    ) -> Result[tuple[str, ...], SolverSessionError]:
        """Return the loaded backend's ordered active-joint layout."""

        with self._lock:
            match self._arm_backend(solver_key):
                case Err(error):
                    return Err(error)
                case Ok(backend):
                    pass
            if not isinstance(backend, ArmJointLayoutProvider):
                return Err(
                    SolverSessionError(
                        SolverSessionErrorCode.ARM_JOINT_LAYOUT_REQUIRED,
                        "arm backend does not publish its loaded active-joint layout",
                        solver_key=solver_key,
                    )
                )
            try:
                joint_names = backend.joint_names
            except Exception as error:
                return Err(_backend_failure(solver_key, "joint_names", error))
            if (
                type(joint_names) is not tuple
                or not joint_names
                or any(not _non_empty(name) for name in joint_names)
                or len(joint_names) != len(set(joint_names))
            ):
                return Err(
                    SolverSessionError(
                        SolverSessionErrorCode.ARM_JOINT_LAYOUT_INVALID,
                        "arm backend published an invalid active-joint layout",
                        solver_key=solver_key,
                    )
                )
            return Ok(joint_names)

    def arm_alignment_source(
        self,
        solver_key: str,
    ) -> Result[RobotAlignmentSource, SolverSessionError]:
        """Return loaded-model facts required by public simulator capture."""

        from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
            RobotAlignmentSource,
        )

        with self._lock:
            match self._arm_backend(solver_key):
                case Err(error):
                    return Err(error)
                case Ok(backend):
                    pass
            if not isinstance(backend, ArmAlignmentDiagnosticsProvider):
                return Err(
                    SolverSessionError(
                        SolverSessionErrorCode.ARM_ALIGNMENT_PROVIDER_REQUIRED,
                        "arm backend does not publish loaded-model alignment facts",
                        solver_key=solver_key,
                    )
                )
            try:
                source = backend.robot_alignment_source
            except Exception as error:
                return Err(
                    _backend_failure(
                        solver_key,
                        "robot_alignment_source",
                        error,
                    )
                )
            if type(source) is not RobotAlignmentSource:
                return Err(
                    SolverSessionError(
                        SolverSessionErrorCode.ARM_ALIGNMENT_SOURCE_INVALID,
                        "arm backend published invalid loaded-model alignment facts",
                        solver_key=solver_key,
                    )
                )
            return Ok(source)

    def arm_locked_joint_positions(
        self,
        solver_key: str,
    ) -> Result[tuple[tuple[str, float], ...], SolverSessionError]:
        """Return the backend's currently loaded fixed-joint state."""

        with self._lock:
            match self._arm_backend(solver_key):
                case Err(error):
                    return Err(error)
                case Ok(backend):
                    pass
            if not isinstance(backend, ArmLockedJointStateProvider):
                return Err(
                    SolverSessionError(
                        SolverSessionErrorCode.ARM_LOCKED_JOINT_STATE_REQUIRED,
                        "arm backend does not publish its effective locked-joint state",
                        solver_key=solver_key,
                    )
                )
            try:
                locked = backend.locked_joint_positions
            except Exception as error:
                return Err(
                    _backend_failure(
                        solver_key,
                        "locked_joint_positions",
                        error,
                    )
                )
            if not _valid_locked_joint_positions(locked):
                return Err(
                    SolverSessionError(
                        SolverSessionErrorCode.ARM_LOCKED_JOINT_STATE_INVALID,
                        "arm backend published an invalid effective locked-joint state",
                        solver_key=solver_key,
                    )
                )
            return Ok(locked)

    def apply_arm_locked_joint_positions(
        self,
        solver_key: str,
        positions: tuple[tuple[str, float], ...],
    ) -> Result[bool, SolverSessionError]:
        """Apply canonical runtime values for joints excluded from arm planning."""

        key = str(solver_key).strip()
        with self._lock:
            match self._arm_backend(key):
                case Err(error):
                    return Err(error)
                case Ok(backend):
                    pass
            if not _valid_locked_joint_positions(positions):
                return Err(
                    SolverSessionError(
                        SolverSessionErrorCode.ARM_LOCKED_JOINT_STATE_INVALID,
                        "runtime locked-joint positions must be a canonical "
                        "name-sorted tuple with unique non-empty names and finite "
                        "float values",
                        solver_key=key,
                    )
                )
            if not isinstance(backend, ArmLockedJointStateConsumer):
                return Err(
                    SolverSessionError(
                        SolverSessionErrorCode.ARM_LOCKED_JOINT_UPDATE_REQUIRED,
                        "arm backend does not accept runtime locked-joint state",
                        solver_key=key,
                    )
                )
            if key in self._active_arm_plans:
                return Err(
                    _arm_busy_error(
                        key,
                        "apply_locked_joint_positions",
                        SolverSessionErrorCode.ARM_LOCKED_JOINT_UPDATE_FAILED,
                    )
                )
            try:
                changed = backend.apply_locked_joint_positions(positions)
            except Exception as error:
                self._arm_context_keys.discard(key)
                return Err(
                    _backend_failure(
                        key,
                        "apply_locked_joint_positions",
                        error,
                        code=SolverSessionErrorCode.ARM_LOCKED_JOINT_UPDATE_FAILED,
                    )
                )
            if type(changed) is not bool:
                self._arm_context_keys.discard(key)
                return Err(
                    _invalid_operation_result(
                        key,
                        "apply_locked_joint_positions",
                        SolverSessionErrorCode.ARM_LOCKED_JOINT_UPDATE_FAILED,
                    )
                )
            if changed:
                self._arm_context_keys.discard(key)
            return Ok(changed)

    def capture_arm_alignment_facts(
        self,
        solver_key: str,
        request: FkRequest,
        simulation: SimulationAlignmentFacts,
    ) -> Result[CuroboAlignmentFacts, SolverSessionError]:
        """Capture backend-authored alignment facts without exposing the backend."""

        from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
            CUROBO_LOADED_COLLISION_SOURCE,
            CuroboAlignmentFacts,
        )

        key = str(solver_key).strip()
        with self._lock:
            match self._arm_backend(key):
                case Err(error):
                    return Err(error)
                case Ok(backend):
                    pass
            if not isinstance(backend, ArmAlignmentDiagnosticsProvider):
                return Err(
                    SolverSessionError(
                        SolverSessionErrorCode.ARM_ALIGNMENT_PROVIDER_REQUIRED,
                        "arm backend does not provide alignment diagnostics",
                        solver_key=key,
                    )
                )
            if key not in self._arm_context_keys:
                return Err(_context_required_error(key))
            if key in self._active_arm_plans:
                return Err(
                    _arm_busy_error(
                        key,
                        "capture_alignment_facts",
                        SolverSessionErrorCode.BACKEND_FAILURE,
                    )
                )
            try:
                facts = backend.capture_alignment_facts(request, simulation)
            except Exception as error:
                return Err(
                    _backend_failure(
                        key,
                        "capture_alignment_facts",
                        error,
                    )
                )
            if (
                type(facts) is not CuroboAlignmentFacts
                or type(facts.source) is not str
                or facts.source != CUROBO_LOADED_COLLISION_SOURCE
                or facts.scale_baked is not True
            ):
                return Err(
                    SolverSessionError(
                        SolverSessionErrorCode.ARM_ALIGNMENT_FACTS_INVALID,
                        "arm backend returned invalid alignment facts",
                        solver_key=key,
                    )
                )
            return Ok(facts)

    def wholebody_backend(self, key: str) -> Result[WholeBodyBackend, SolverSessionError]:
        """Return the optional velocity-QP contract, with session role validation."""
        with self._lock:
            result = self._prepared_backend(key, SolverRole.WHOLEBODY)
            if isinstance(result, Err):
                return result
            if not isinstance(result.value, WholeBodyBackend):
                return Err(_invalid_backend_error(self._spec_by_key[key]))
            return Ok(result.value)

    def prepare(self) -> Result[None, SolverSessionError]:
        with self._lock:
            if self._state is SolverSessionState.CLOSED:
                return Err(_closed_error())
            if self._state is SolverSessionState.PREPARED:
                return Ok(None)
            prepared: set[int] = set()
            for spec in self.specs:
                backend = self._backends[spec.key]
                if id(backend) in prepared:
                    continue
                prepared.add(id(backend))
                if spec.role is SolverRole.ARM and isinstance(backend, _PreparableArmSolver):
                    try:
                        backend.prepare()
                    except Exception as prepare_exception:
                        return Err(
                            _backend_failure(
                                spec.key,
                                "prepare",
                                prepare_exception,
                                code=SolverSessionErrorCode.BACKEND_PREPARE_FAILED,
                            )
                        )
                if spec.role is not SolverRole.NAVIGATION:
                    continue
                if not isinstance(backend, _ManagedNavigationSolver):
                    return Err(_invalid_backend_error(spec))
                try:
                    build_result = backend.build()
                except Exception as build_exception:
                    return Err(
                        _backend_failure(
                            spec.key,
                            "build",
                            build_exception,
                            code=SolverSessionErrorCode.BACKEND_PREPARE_FAILED,
                        )
                    )
                match build_result:
                    case Err(error):
                        return Err(
                            SolverSessionError(
                                SolverSessionErrorCode.BACKEND_PREPARE_FAILED,
                                error.message,
                                solver_key=spec.key,
                                backend_code=error.code.value,
                            )
                        )
                    case Ok():
                        pass
                    case _:
                        return Err(
                            _invalid_operation_result(
                                spec.key,
                                "build",
                                SolverSessionErrorCode.BACKEND_PREPARE_FAILED,
                            )
                        )
            self._state = SolverSessionState.PREPARED
            return Ok(None)

    def apply_arm_context(
        self,
        solver_key: str,
        context: ArmPlanningContext,
    ) -> Result[None, SolverSessionError]:
        key = str(solver_key).strip()
        with self._lock:
            match self._arm_backend(key):
                case Err(session_error):
                    return Err(session_error)
                case Ok(backend):
                    pass
            if key in self._active_arm_plans:
                return Err(
                    _arm_busy_error(
                        key,
                        "apply_arm_planning_context",
                        SolverSessionErrorCode.CONTEXT_UPDATE_FAILED,
                    )
                )
            try:
                context_result = backend.apply_arm_planning_context(context)
            except Exception as error:
                return Err(
                    _backend_failure(
                        key,
                        "apply_arm_planning_context",
                        error,
                        code=SolverSessionErrorCode.CONTEXT_UPDATE_FAILED,
                    )
                )
            match context_result:
                case Err(context_error):
                    return Err(
                        SolverSessionError(
                            SolverSessionErrorCode.CONTEXT_UPDATE_FAILED,
                            context_error.message,
                            solver_key=key,
                            backend_code=context_error.code.value,
                        )
                    )
                case Ok():
                    self._arm_context_keys.add(key)
                    return Ok(None)
                case _:
                    return Err(
                        _invalid_operation_result(
                            key,
                            "apply_arm_planning_context",
                            SolverSessionErrorCode.CONTEXT_UPDATE_FAILED,
                        )
                    )

    def plan_to_pose(
        self,
        solver_key: str,
        request: PosePlanRequest,
    ) -> Result[MotionPlanResult, SolverSessionError]:
        return self._plan_arm_motion(solver_key, request, operation="plan_to_pose")

    def plan_to_joints(
        self,
        solver_key: str,
        request: JointPlanRequest,
    ) -> Result[MotionPlanResult, SolverSessionError]:
        return self._plan_arm_motion(solver_key, request, operation="plan_to_joints")

    def _plan_arm_motion(
        self,
        solver_key: str,
        request: PosePlanRequest | JointPlanRequest,
        *,
        operation: str,
    ) -> Result[MotionPlanResult, SolverSessionError]:
        key = str(solver_key).strip()
        with self._lock:
            match self._arm_backend(key):
                case Err(error):
                    return Err(error)
                case Ok(backend):
                    pass
            if key not in self._arm_context_keys:
                return Err(_context_required_error(key))
            if key in self._active_arm_plans:
                return Err(
                    _arm_busy_error(
                        key,
                        operation,
                        SolverSessionErrorCode.BACKEND_FAILURE,
                    )
                )
            self._active_arm_plans.add(key)

        outcome: Result[MotionPlanResult, SolverSessionError] | None = None
        try:
            try:
                result = (
                    backend.plan_to_pose(request)
                    if isinstance(request, PosePlanRequest)
                    else backend.plan_to_joints(request)
                )
            except Exception as error:
                outcome = Err(_backend_failure(key, operation, error))
            else:
                outcome = (
                    Ok(result)
                    if isinstance(result, MotionPlanResult)
                    else Err(
                        _invalid_operation_result(
                            key,
                            operation,
                            SolverSessionErrorCode.BACKEND_FAILURE,
                        )
                    )
                )
        finally:
            with self._lock:
                cancelled = key in self._cancelled_arm_plans
                self._cancelled_arm_plans.discard(key)
                self._active_arm_plans.discard(key)
                if self._state is SolverSessionState.CLOSED:
                    outcome = Err(_closed_error())
                elif cancelled:
                    outcome = Err(_arm_cancelled_after_drain_error(key, outcome))
        assert outcome is not None
        return outcome

    def apply_navigation_context(
        self,
        solver_key: str,
        context: NavigationPlanningContext,
    ) -> Result[None, SolverSessionError]:
        key = str(solver_key).strip()
        with self._lock:
            match self._navigation_backend(key):
                case Err(error):
                    return Err(error)
                case Ok(backend):
                    pass
            current = self._navigation_contexts.get(key)
            if current is not None:
                if context.revision < current.revision:
                    return Err(
                        SolverSessionError(
                            SolverSessionErrorCode.CONTEXT_UPDATE_FAILED,
                            "navigation context revision regressed from "
                            f"{current.revision} to {context.revision}",
                            solver_key=key,
                            backend_code="stale_revision",
                        )
                    )
                if context.revision == current.revision:
                    if context == current:
                        return Ok(None)
                    return Err(
                        SolverSessionError(
                            SolverSessionErrorCode.CONTEXT_UPDATE_FAILED,
                            f"navigation context revision {context.revision} "
                            "has conflicting contents",
                            solver_key=key,
                            backend_code="revision_conflict",
                        )
                    )
            if key in self._active_navigation_plans:
                return Err(
                    _navigation_busy_error(
                        key,
                        "update_costmap",
                        SolverSessionErrorCode.CONTEXT_UPDATE_FAILED,
                    )
                )
            try:
                update_result = backend.update_costmap(context.costmap)
            except Exception as error:
                return Err(
                    _backend_failure(
                        key,
                        "update_costmap",
                        error,
                        code=SolverSessionErrorCode.CONTEXT_UPDATE_FAILED,
                    )
                )
            match update_result:
                case Err(navigation_error):
                    return Err(
                        SolverSessionError(
                            SolverSessionErrorCode.CONTEXT_UPDATE_FAILED,
                            navigation_error.message,
                            solver_key=key,
                            backend_code=navigation_error.code.value,
                        )
                    )
                case Ok():
                    self._navigation_contexts[key] = context
                    return Ok(None)
                case _:
                    return Err(
                        _invalid_operation_result(
                            key,
                            "update_costmap",
                            SolverSessionErrorCode.CONTEXT_UPDATE_FAILED,
                        )
                    )

    def plan_navigation(
        self,
        solver_key: str,
        request: NavigationPlanRequest,
    ) -> Result[NavigationPath, SolverSessionError]:
        key = str(solver_key).strip()
        with self._lock:
            match self._navigation_backend(key):
                case Err(session_error):
                    return Err(session_error)
                case Ok(backend):
                    pass
            if key not in self._navigation_contexts:
                return Err(_context_required_error(key))
            if key in self._active_navigation_plans:
                return Err(
                    _navigation_busy_error(
                        key,
                        "plan_path",
                        SolverSessionErrorCode.BACKEND_FAILURE,
                    )
                )
            self._active_navigation_plans.add(key)

        outcome: Result[NavigationPath, SolverSessionError]
        try:
            try:
                plan_result = backend.plan_path(request)
            except Exception as error:
                outcome = Err(_backend_failure(key, "plan_path", error))
            else:
                match plan_result:
                    case Err(navigation_error):
                        outcome = Err(
                            SolverSessionError(
                                SolverSessionErrorCode.BACKEND_FAILURE,
                                navigation_error.message,
                                solver_key=key,
                                backend_code=navigation_error.code.value,
                            )
                        )
                    case Ok(path):
                        if not isinstance(path, NavigationPath):
                            outcome = Err(
                                _invalid_operation_result(
                                    key,
                                    "plan_path",
                                    SolverSessionErrorCode.BACKEND_FAILURE,
                                )
                            )
                        else:
                            outcome = Ok(path)
                    case _:
                        outcome = Err(
                            _invalid_operation_result(
                                key,
                                "plan_path",
                                SolverSessionErrorCode.BACKEND_FAILURE,
                            )
                        )
        finally:
            with self._lock:
                cancelled = key in self._cancelled_navigation_plans
                self._cancelled_navigation_plans.discard(key)
                self._active_navigation_plans.discard(key)
                if self._state is SolverSessionState.CLOSED:
                    outcome = Err(_closed_error())
                elif cancelled:
                    outcome = Err(_navigation_cancelled_error(key))

        return outcome

    def validate_navigation_path(
        self,
        solver_key: str,
        request: NavigationPathValidationRequest,
    ) -> Result[NavigationPathValidationResult, SolverSessionError]:
        key = str(solver_key).strip()
        with self._lock:
            match self._navigation_backend(key):
                case Err(session_error):
                    return Err(session_error)
                case Ok(backend):
                    pass
            try:
                supported = backend.supports(Capability.NAVIGATION_PATH_VALIDATION)
            except Exception as error:
                return Err(_backend_failure(key, "validate_path capability check", error))
            if not supported:
                return Err(
                    SolverSessionError(
                        SolverSessionErrorCode.UNSUPPORTED_CAPABILITY,
                        f"backend does not support {Capability.NAVIGATION_PATH_VALIDATION.value}",
                        solver_key=key,
                    )
                )
            if not isinstance(backend, NavigationPathValidator):
                return Err(_invalid_backend_error(self._spec_by_key[key]))
            if key in self._active_navigation_plans:
                return Err(
                    _navigation_busy_error(
                        key,
                        "validate_path",
                        SolverSessionErrorCode.BACKEND_FAILURE,
                    )
                )
            try:
                validation_result = backend.validate_path(request)
            except Exception as error:
                return Err(_backend_failure(key, "validate_path", error))
            match validation_result:
                case Err(navigation_error):
                    return Err(
                        SolverSessionError(
                            SolverSessionErrorCode.BACKEND_FAILURE,
                            navigation_error.message,
                            solver_key=key,
                            backend_code=navigation_error.code.value,
                        )
                    )
                case Ok(result):
                    if not isinstance(result, NavigationPathValidationResult):
                        return Err(
                            _invalid_operation_result(
                                key,
                                "validate_path",
                                SolverSessionErrorCode.BACKEND_FAILURE,
                            )
                        )
                    return Ok(result)
                case _:
                    return Err(
                        _invalid_operation_result(
                            key,
                            "validate_path",
                            SolverSessionErrorCode.BACKEND_FAILURE,
                        )
                    )

    def cancel_active(self, *, profile: str | None = None) -> Result[None, SolverSessionError]:
        """Cancel active work, optionally confined to one declared profile.

        The profile selector keeps cancellation of an independently executing
        Mission node from affecting another profile in the same session.
        """
        with self._lock:
            if self._state is SolverSessionState.CLOSED:
                return Ok(None)
            active_arm_keys = set(self._active_arm_plans)
            if profile is not None:
                active_arm_keys.intersection_update((profile,))
            self._cancelled_arm_plans.update(active_arm_keys)
            active_navigation_keys = set(self._active_navigation_plans)
            if profile is not None:
                active_navigation_keys.intersection_update((profile,))
            self._cancelled_navigation_plans.update(active_navigation_keys)
            first_error = (
                _arm_cancellation_unavailable_error(active_arm_keys, operation="cancel_active")
                if active_arm_keys
                else None
            )
            navigation_error = self._cancel_navigation_plans_locked(
                active_navigation_keys,
                operation="cancel",
                code=SolverSessionErrorCode.BACKEND_FAILURE,
            )
            if navigation_error is not None:
                first_error = _merge_session_errors(first_error, navigation_error)
            return Ok(None) if first_error is None else Err(first_error)

    def close(self) -> Result[None, SolverSessionError]:
        with self._lock:
            if self._state is SolverSessionState.CLOSED:
                return Ok(None)
            active_arm_keys = set(self._active_arm_plans)
            active_navigation_keys = set(self._active_navigation_plans)
            self._cancelled_navigation_plans.update(active_navigation_keys)
            if active_arm_keys:
                self._cancelled_arm_plans.update(active_arm_keys)
                error = _arm_cancellation_unavailable_error(
                    active_arm_keys,
                    operation="close",
                    code=SolverSessionErrorCode.BACKEND_CLOSE_FAILED,
                )
                navigation_error = self._cancel_navigation_plans_locked(
                    active_navigation_keys,
                    operation="cancel before close",
                    code=SolverSessionErrorCode.BACKEND_CLOSE_FAILED,
                )
                if navigation_error is not None:
                    error = _merge_session_errors(error, navigation_error)
                return Err(error)
            self._state = SolverSessionState.CLOSED
            first_error = self._cancel_navigation_plans_locked(
                active_navigation_keys,
                operation="cancel before close",
                code=SolverSessionErrorCode.BACKEND_CLOSE_FAILED,
            )
            closed: set[int] = set()
            for spec in reversed(self.specs):
                backend = self._backends[spec.key]
                if id(backend) in closed:
                    continue
                closed.add(id(backend))
                try:
                    if isinstance(backend, _ManagedNavigationSolver):
                        result = backend.close()
                        if isinstance(result, Err) and first_error is None:
                            first_error = SolverSessionError(
                                SolverSessionErrorCode.BACKEND_CLOSE_FAILED,
                                result.error.message,
                                solver_key=spec.key,
                                backend_code=result.error.code.value,
                            )
                        elif not isinstance(result, Ok) and first_error is None:
                            first_error = _invalid_operation_result(
                                spec.key,
                                "close",
                                SolverSessionErrorCode.BACKEND_CLOSE_FAILED,
                            )
                    else:
                        backend.close()
                except Exception as error:
                    if first_error is None:
                        first_error = _backend_failure(
                            spec.key,
                            "close",
                            error,
                            code=SolverSessionErrorCode.BACKEND_CLOSE_FAILED,
                        )
            self._arm_context_keys.clear()
            self._cancelled_arm_plans.clear()
            self._navigation_contexts.clear()
            return Ok(None) if first_error is None else Err(first_error)

    def _cancel_navigation_plans_locked(
        self,
        active_keys: set[str],
        *,
        operation: str,
        code: SolverSessionErrorCode,
    ) -> SolverSessionError | None:
        first_error: SolverSessionError | None = None
        for spec in self.specs:
            if spec.key not in active_keys:
                continue
            backend = self._backends[spec.key]
            if not isinstance(backend, _ManagedNavigationSolver):
                continue
            try:
                cancel_result = backend.cancel()
            except Exception as cancel_exception:
                error = _backend_failure(
                    spec.key,
                    operation,
                    cancel_exception,
                    code=code,
                )
            else:
                match cancel_result:
                    case Err(navigation_error):
                        error = SolverSessionError(
                            code,
                            navigation_error.message,
                            solver_key=spec.key,
                            backend_code=navigation_error.code.value,
                        )
                    case Ok():
                        continue
                    case _:
                        error = _invalid_operation_result(
                            spec.key,
                            operation,
                            code,
                        )
            first_error = _merge_session_errors(first_error, error)
        return first_error

    def _backend(
        self,
        solver_key: str,
    ) -> Result[ManagedSolver, SolverSessionError]:
        if self._state is SolverSessionState.CLOSED:
            return Err(_closed_error())
        key = str(solver_key).strip()
        backend = self._backends.get(key)
        if backend is None:
            return Err(
                SolverSessionError(
                    SolverSessionErrorCode.UNKNOWN_SOLVER,
                    f"unknown Task-owned solver key {key!r}",
                    solver_key=key,
                )
            )
        return Ok(backend)

    def _arm_backend(
        self,
        solver_key: str,
    ) -> Result[_ManagedArmSolver, SolverSessionError]:
        key = str(solver_key).strip()
        match self._prepared_backend(key, SolverRole.ARM):
            case Err(error):
                return Err(error)
            case Ok(backend):
                if isinstance(backend, _ManagedArmSolver):
                    return Ok(backend)
        return Err(_invalid_backend_error(self._spec_by_key[key]))

    def _navigation_backend(
        self,
        solver_key: str,
    ) -> Result[_ManagedNavigationSolver, SolverSessionError]:
        key = str(solver_key).strip()
        match self._prepared_backend(key, SolverRole.NAVIGATION):
            case Err(error):
                return Err(error)
            case Ok(backend):
                if isinstance(backend, _ManagedNavigationSolver):
                    return Ok(backend)
        return Err(_invalid_backend_error(self._spec_by_key[key]))

    def _prepared_backend(
        self,
        solver_key: str,
        role: SolverRole,
    ) -> Result[ManagedSolver, SolverSessionError]:
        if self._state is SolverSessionState.CREATED:
            return Err(
                SolverSessionError(
                    SolverSessionErrorCode.NOT_PREPARED,
                    "prepare() must complete before a Task uses UniSolver",
                    solver_key=solver_key,
                )
            )
        key = str(solver_key).strip()
        match self._backend(key):
            case Err(error):
                return Err(error)
            case Ok(backend):
                spec = self._spec_by_key[key]
        if spec.role is not role:
            return Err(
                SolverSessionError(
                    SolverSessionErrorCode.WRONG_ROLE,
                    f"solver {key!r} has role {spec.role.value}, "
                    f"not {role.value}",
                    solver_key=key,
                )
            )
        if id(backend) in self._invalid_backends:
            return Err(SolverSessionError(
                SolverSessionErrorCode.BACKEND_FAILURE,
                "shared solver was invalidated by a failed profile update; close the session",
                solver_key=key,
            ))
        previous_key = self._active_profiles[id(backend)]
        if previous_key != key:
            aliases = self._aliases[key]
            if aliases & (self._active_arm_plans | self._active_navigation_plans):
                return Err(SolverSessionError(
                    SolverSessionErrorCode.BACKEND_FAILURE,
                    "cannot switch profiles while the shared solver is planning",
                    solver_key=key,
                ))
            try:
                if (backend.supports(Capability.MOTION_CONFIGURATION)
                        and spec.config == self._spec_by_key[previous_key].config):
                    pass
                elif isinstance(backend, _ProfiledSolver):
                    backend.activate_profile(spec.config)
                elif spec.config != self._spec_by_key[previous_key].config:
                    raise ValueError("backend does not support runtime profiles")
            except Exception as error:
                self._invalid_backends.add(id(backend))
                self._arm_context_keys.difference_update(aliases)
                for alias in aliases:
                    self._navigation_contexts.pop(alias, None)
                return Err(_backend_failure(key, "activate_profile", error))
            self._active_profiles[id(backend)] = key
            self._arm_context_keys.difference_update(aliases)
            for alias in aliases:
                self._navigation_contexts.pop(alias, None)
        return Ok(backend)


def _validate_backend(
    spec: SolverSpec,
    backend: object,
) -> Result[ManagedSolver, SolverSessionError]:
    if spec.role is SolverRole.WHOLEBODY:
        if not isinstance(backend, WholeBodyBackend):
            return Err(_invalid_backend_error(spec))
        capability = Capability.WHOLE_BODY_VELOCITY_QP
    elif spec.role is SolverRole.ARM:
        if not isinstance(backend, _ManagedArmSolver):
            return Err(_invalid_backend_error(spec))
        capability = Capability.ARM_MOTION_PLANNING
    else:
        if not isinstance(backend, _ManagedNavigationSolver):
            return Err(_invalid_backend_error(spec))
        capability = Capability.NAVIGATION_PATH_PLANNING
    try:
        supported = backend.supports(capability)
    except Exception as error:
        return Err(
            SolverSessionError(
                SolverSessionErrorCode.INVALID_BACKEND,
                "backend capability check failed: "
                f"{type(error).__name__}: {error}",
                solver_key=spec.key,
            )
        )
    if not supported:
        return Err(
            SolverSessionError(
                SolverSessionErrorCode.UNSUPPORTED_CAPABILITY,
                f"backend {spec.backend_id!r} does not support {capability.value}",
                solver_key=spec.key,
            )
        )
    return Ok(backend)


def _close_backends(backends: tuple[ManagedSolver, ...]) -> tuple[str, ...]:
    return _close_backend_objects(backends)


def _close_backend_objects(backends: tuple[object, ...]) -> tuple[str, ...]:
    errors: list[str] = []
    closed: set[int] = set()
    for backend in reversed(backends):
        if id(backend) in closed:
            continue
        closed.add(id(backend))
        try:
            if isinstance(backend, _ManagedNavigationSolver):
                result = backend.close()
                if isinstance(result, Err):
                    errors.append(result.error.message)
                elif not isinstance(result, Ok):
                    errors.append("backend close returned an invalid result")
            else:
                close = getattr(backend, "close", None)
                if callable(close):
                    close()
        except Exception as error:
            errors.append(f"{type(error).__name__}: {error}")
    return tuple(errors)


def _with_cleanup_errors(message: str, cleanup_errors: tuple[str, ...]) -> str:
    if not cleanup_errors:
        return message
    return f"{message}; cleanup also failed: {'; '.join(cleanup_errors)}"


def _invalid_backend_error(spec: SolverSpec) -> SolverSessionError:
    return SolverSessionError(
        SolverSessionErrorCode.INVALID_BACKEND,
        f"backend {spec.backend_id!r} does not satisfy its {spec.role.value} contract",
        solver_key=spec.key,
    )


def _closed_error() -> SolverSessionError:
    return SolverSessionError(
        SolverSessionErrorCode.CLOSED,
        "Task-owned UniSolver session is closed",
    )


def _context_required_error(solver_key: str) -> SolverSessionError:
    return SolverSessionError(
        SolverSessionErrorCode.CONTEXT_REQUIRED,
        "Task must apply an exact planning context before solving",
        solver_key=solver_key,
    )


def _arm_busy_error(
    solver_key: str,
    operation: str,
    code: SolverSessionErrorCode,
) -> SolverSessionError:
    return SolverSessionError(
        code,
        f"{operation} cannot run while arm planning is active",
        solver_key=solver_key,
        backend_code="busy",
    )


def _arm_cancellation_unavailable_error(
    active_keys: set[str],
    *,
    operation: str,
    code: SolverSessionErrorCode = SolverSessionErrorCode.UNSUPPORTED_CAPABILITY,
) -> SolverSessionError:
    keys = tuple(sorted(active_keys))
    return SolverSessionError(
        code,
        f"{operation} cannot interrupt active arm planning for {keys!r}: "
        "cuRobo v2 MotionPlanner exposes no public cancellation API; "
        "the native call must drain before its result is discarded or the backend is closed",
        solver_key=keys[0],
        backend_code="arm_cancellation_unavailable",
    )


def _arm_cancelled_after_drain_error(
    solver_key: str,
    drained: Result[MotionPlanResult, SolverSessionError] | None = None,
) -> SolverSessionError:
    detail = ""
    if isinstance(drained, Ok):
        result = drained.value
        detail = f"; drained backend status={result.status.value}, planning_time_s={result.planning_time_s}"
        for field in ("backend_status", "reason"):
            if field in result.diagnostics:
                detail += f"; {field}={result.diagnostics[field]}"
    elif isinstance(drained, Err):
        detail = f"; drained backend error={drained.error.backend_code}: {drained.error.message}"
    return SolverSessionError(
        SolverSessionErrorCode.BACKEND_FAILURE,
        "arm planning cancellation was requested; the non-interruptible cuRobo v2 call "
        "drained and its late result was discarded" + detail,
        solver_key=solver_key,
        backend_code="cancelled_after_drain",
    )


def _merge_session_errors(
    primary: SolverSessionError | None,
    additional: SolverSessionError,
) -> SolverSessionError:
    if primary is None:
        return additional
    return SolverSessionError(
        primary.code,
        f"{primary.message}; additional cancellation failure: {additional.message}",
        solver_key=primary.solver_key,
        backend_code=primary.backend_code,
    )


def _navigation_busy_error(
    solver_key: str,
    operation: str,
    code: SolverSessionErrorCode,
) -> SolverSessionError:
    return SolverSessionError(
        code,
        f"{operation} cannot run while navigation planning is active",
        solver_key=solver_key,
        backend_code=NavigationErrorCode.BUSY.value,
    )


def _navigation_cancelled_error(solver_key: str) -> SolverSessionError:
    return SolverSessionError(
        SolverSessionErrorCode.BACKEND_FAILURE,
        "navigation planning was cancelled",
        solver_key=solver_key,
        backend_code=NavigationErrorCode.CANCELLED.value,
    )


def _backend_failure(
    solver_key: str,
    operation: str,
    error: Exception,
    *,
    code: SolverSessionErrorCode = SolverSessionErrorCode.BACKEND_FAILURE,
) -> SolverSessionError:
    return SolverSessionError(
        code,
        f"{operation} failed: {type(error).__name__}: {error}",
        solver_key=solver_key,
    )


def _invalid_operation_result(
    solver_key: str,
    operation: str,
    code: SolverSessionErrorCode,
) -> SolverSessionError:
    return SolverSessionError(
        code,
        f"{operation} returned a value outside the backend contract",
        solver_key=solver_key,
    )


def _valid_arm_model_descriptor(value: object) -> bool:
    return (
        isinstance(value, ArmSolverModelDescriptor)
        and _non_empty(value.model_id)
        and _valid_sha256(value.model_sha256)
        and _non_empty(value.root_link)
        and isinstance(value.joint_names, tuple)
        and bool(value.joint_names)
        and all(_non_empty(name) for name in value.joint_names)
        and len(value.joint_names) == len(set(value.joint_names))
        and isinstance(value.reference_links, tuple)
        and bool(value.reference_links)
        and all(
            isinstance(reference, ArmSolverReferenceLink)
            and _non_empty(reference.link_id)
            and isinstance(reference.solver_root_to_link_neutral, Transform)
            for reference in value.reference_links
        )
        and len(value.reference_links)
        == len({reference.link_id for reference in value.reference_links})
        and type(value.multi_robot_isolation) is bool
    )


def _valid_locked_joint_positions(value: object) -> bool:
    if type(value) is not tuple:
        return False
    names: list[str] = []
    for item in value:
        if (
            type(item) is not tuple
            or len(item) != 2
            or not _non_empty(item[0])
            or item[0] != item[0].strip()
            or type(item[1]) is not float
            or not math.isfinite(item[1])
        ):
            return False
        names.append(item[0])
    return names == sorted(names) and len(names) == len(set(names))


def _non_empty(value: object) -> bool:
    return isinstance(value, str) and bool(value.strip())


def _valid_sha256(value: object) -> bool:
    return (
        isinstance(value, str)
        and len(value) == 64
        and all(character in "0123456789abcdef" for character in value)
    )


__all__ = [
    "SolverRole",
    "SolverSessionError",
    "SolverSessionErrorCode",
    "SolverSessionState",
    "SolverSpec",
    "UniSolverSession",
]
