from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum
from threading import RLock
from types import MappingProxyType
from typing import Protocol, runtime_checkable

from fastsim_plugin_mission.task.unisolver.arm import (
    ArmMotionPlanning,
    ArmPlanningContext,
    ArmPlanningContextConsumer,
    ArmSolverModelDescriptor,
    ArmSolverModelDescriptorProvider,
    ArmSolverReferenceLink,
    JointPlanRequest,
    MotionPlanResult,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.core import (
    BackendRegistry,
    Capability,
    Err,
    Ok,
    Result,
    SolverDescriptor,
    Transform,
    registry,
)
from fastsim_plugin_mission.task.unisolver.navigation import (
    NavigationError,
    NavigationPath,
    NavigationPathPlanner,
    NavigationPlanningContext,
    NavigationPlanRequest,
)


class SolverRole(StrEnum):
    ARM = "arm"
    NAVIGATION = "navigation"


@dataclass(frozen=True, slots=True)
class SolverSpec:
    key: str
    backend_id: str
    role: SolverRole
    config: object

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


ManagedSolver = _ManagedArmSolver | _ManagedNavigationSolver


class UniSolverSession:
    """Task-owned facade over exactly the solver backends used by one Task."""

    def __init__(
        self,
        specs: tuple[SolverSpec, ...],
        backends: Mapping[str, ManagedSolver],
    ) -> None:
        self.specs = specs
        self._spec_by_key = MappingProxyType({spec.key: spec for spec in specs})
        self._backends = MappingProxyType(dict(backends))
        self._arm_context_keys: set[str] = set()
        self._navigation_contexts: dict[str, NavigationPlanningContext] = {}
        self._state = SolverSessionState.CREATED
        self._lock = RLock()

    @classmethod
    def create(
        cls,
        specs: tuple[SolverSpec, ...],
        *,
        backend_registry: BackendRegistry = registry,
    ) -> Result[UniSolverSession, SolverSessionError]:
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
        for spec in specs:
            match backend_registry.create(spec.backend_id, spec.config):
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
                    backends[spec.key] = managed
        return Ok(cls(specs, backends))

    @property
    def state(self) -> SolverSessionState:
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
            descriptor = backend.arm_model_descriptor
            if not _valid_arm_model_descriptor(descriptor):
                return Err(
                    SolverSessionError(
                        SolverSessionErrorCode.ARM_MODEL_DESCRIPTOR_INVALID,
                        "arm backend published an invalid loaded model descriptor",
                        solver_key=solver_key,
                    )
                )
            return Ok(descriptor)

    def prepare(self) -> Result[None, SolverSessionError]:
        with self._lock:
            if self._state is SolverSessionState.CLOSED:
                return Err(_closed_error())
            if self._state is SolverSessionState.PREPARED:
                return Ok(None)
            for spec in self.specs:
                backend = self._backends[spec.key]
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
        with self._lock:
            match self._arm_backend(solver_key):
                case Err(session_error):
                    return Err(session_error)
                case Ok(backend):
                    pass
            try:
                context_result = backend.apply_arm_planning_context(context)
            except Exception as error:
                return Err(
                    _backend_failure(
                        solver_key,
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
                            solver_key=solver_key,
                            backend_code=context_error.code.value,
                        )
                    )
                case Ok():
                    self._arm_context_keys.add(solver_key)
                    return Ok(None)
                case _:
                    return Err(
                        _invalid_operation_result(
                            solver_key,
                            "apply_arm_planning_context",
                            SolverSessionErrorCode.CONTEXT_UPDATE_FAILED,
                        )
                    )

    def plan_to_pose(
        self,
        solver_key: str,
        request: PosePlanRequest,
    ) -> Result[MotionPlanResult, SolverSessionError]:
        with self._lock:
            match self._arm_backend(solver_key):
                case Err(session_error):
                    return Err(session_error)
                case Ok(backend):
                    pass
            if solver_key not in self._arm_context_keys:
                return Err(_context_required_error(solver_key))
            try:
                result = backend.plan_to_pose(request)
            except Exception as error:
                return Err(_backend_failure(solver_key, "plan_to_pose", error))
            if not isinstance(result, MotionPlanResult):
                return Err(
                    _invalid_operation_result(
                        solver_key,
                        "plan_to_pose",
                        SolverSessionErrorCode.BACKEND_FAILURE,
                    )
                )
            return Ok(result)

    def plan_to_joints(
        self,
        solver_key: str,
        request: JointPlanRequest,
    ) -> Result[MotionPlanResult, SolverSessionError]:
        with self._lock:
            match self._arm_backend(solver_key):
                case Err(error):
                    return Err(error)
                case Ok(backend):
                    pass
            if solver_key not in self._arm_context_keys:
                return Err(_context_required_error(solver_key))
            try:
                result = backend.plan_to_joints(request)
            except Exception as error:
                return Err(_backend_failure(solver_key, "plan_to_joints", error))
            if not isinstance(result, MotionPlanResult):
                return Err(
                    _invalid_operation_result(
                        solver_key,
                        "plan_to_joints",
                        SolverSessionErrorCode.BACKEND_FAILURE,
                    )
                )
            return Ok(result)

    def apply_navigation_context(
        self,
        solver_key: str,
        context: NavigationPlanningContext,
    ) -> Result[None, SolverSessionError]:
        with self._lock:
            match self._navigation_backend(solver_key):
                case Err(error):
                    return Err(error)
                case Ok(backend):
                    pass
            current = self._navigation_contexts.get(solver_key)
            if current is not None:
                if context.revision < current.revision:
                    return Err(
                        SolverSessionError(
                            SolverSessionErrorCode.CONTEXT_UPDATE_FAILED,
                            "navigation context revision regressed from "
                            f"{current.revision} to {context.revision}",
                            solver_key=solver_key,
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
                            solver_key=solver_key,
                            backend_code="revision_conflict",
                        )
                    )
            try:
                update_result = backend.update_costmap(context.costmap)
            except Exception as error:
                return Err(
                    _backend_failure(
                        solver_key,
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
                            solver_key=solver_key,
                            backend_code=navigation_error.code.value,
                        )
                    )
                case Ok():
                    self._navigation_contexts[solver_key] = context
                    return Ok(None)
                case _:
                    return Err(
                        _invalid_operation_result(
                            solver_key,
                            "update_costmap",
                            SolverSessionErrorCode.CONTEXT_UPDATE_FAILED,
                        )
                    )

    def plan_navigation(
        self,
        solver_key: str,
        request: NavigationPlanRequest,
    ) -> Result[NavigationPath, SolverSessionError]:
        with self._lock:
            match self._navigation_backend(solver_key):
                case Err(session_error):
                    return Err(session_error)
                case Ok(backend):
                    pass
            if solver_key not in self._navigation_contexts:
                return Err(_context_required_error(solver_key))
            try:
                plan_result = backend.plan_path(request)
            except Exception as error:
                return Err(_backend_failure(solver_key, "plan_path", error))
            match plan_result:
                case Err(navigation_error):
                    return Err(
                        SolverSessionError(
                            SolverSessionErrorCode.BACKEND_FAILURE,
                            navigation_error.message,
                            solver_key=solver_key,
                            backend_code=navigation_error.code.value,
                        )
                    )
                case Ok(path):
                    if not isinstance(path, NavigationPath):
                        return Err(
                            _invalid_operation_result(
                                solver_key,
                                "plan_path",
                                SolverSessionErrorCode.BACKEND_FAILURE,
                            )
                        )
                    return Ok(path)
                case _:
                    return Err(
                        _invalid_operation_result(
                            solver_key,
                            "plan_path",
                            SolverSessionErrorCode.BACKEND_FAILURE,
                        )
                    )

    def cancel_active(self) -> Result[None, SolverSessionError]:
        with self._lock:
            if self._state is SolverSessionState.CLOSED:
                return Ok(None)
            first_error: SolverSessionError | None = None
            for spec in self.specs:
                backend = self._backends[spec.key]
                if not isinstance(backend, _ManagedNavigationSolver):
                    continue
                try:
                    cancel_result = backend.cancel()
                except Exception as cancel_exception:
                    if first_error is None:
                        first_error = _backend_failure(
                            spec.key,
                            "cancel",
                            cancel_exception,
                        )
                    continue
                match cancel_result:
                    case Err(error):
                        if first_error is None:
                            first_error = SolverSessionError(
                                SolverSessionErrorCode.BACKEND_FAILURE,
                                error.message,
                                solver_key=spec.key,
                                backend_code=error.code.value,
                            )
                    case Ok():
                        pass
                    case _:
                        if first_error is None:
                            first_error = _invalid_operation_result(
                                spec.key,
                                "cancel",
                                SolverSessionErrorCode.BACKEND_FAILURE,
                            )
            return Ok(None) if first_error is None else Err(first_error)

    def close(self) -> Result[None, SolverSessionError]:
        with self._lock:
            if self._state is SolverSessionState.CLOSED:
                return Ok(None)
            first_error: SolverSessionError | None = None
            for spec in reversed(self.specs):
                backend = self._backends[spec.key]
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
            self._navigation_contexts.clear()
            self._state = SolverSessionState.CLOSED
            return Ok(None) if first_error is None else Err(first_error)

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
        return Ok(backend)


def _validate_backend(
    spec: SolverSpec,
    backend: object,
) -> Result[ManagedSolver, SolverSessionError]:
    if spec.role is SolverRole.ARM:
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
    for backend in reversed(backends):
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
