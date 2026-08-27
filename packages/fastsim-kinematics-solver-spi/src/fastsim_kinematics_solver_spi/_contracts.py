"""Immutable, backend-neutral contracts for kinematics providers."""

from __future__ import annotations

import math
import re
import threading
from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import StrEnum
from types import MappingProxyType
from typing import Protocol, TypeAlias, runtime_checkable

KINEMATICS_SOLVER_API_VERSION = "fastsim-kinematics-solver/1"

_IDENTIFIER = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:/@-]{0,255}$")
_MAX_MODEL_BYTES = 32 * 1024 * 1024
_MAX_JOINTS = 512
_MAX_DIAGNOSTICS = 32
_MAX_DIAGNOSTIC_LENGTH = 512

PortableValue: TypeAlias = bool | int | float | str | tuple["PortableValue", ...] | Mapping[str, "PortableValue"] | None


class KinematicsContractError(ValueError):
    """A public solver value violates the versioned contract."""


class KinematicsModelError(ValueError):
    """A robot model or requested serial chain is invalid or unsupported."""


class CollisionMode(StrEnum):
    NONE = "none"
    SELF = "self"
    WORLD = "world"
    SELF_AND_WORLD = "self_and_world"


class JointType(StrEnum):
    FIXED = "fixed"
    REVOLUTE = "revolute"
    CONTINUOUS = "continuous"
    PRISMATIC = "prismatic"


class SolveStatus(StrEnum):
    SUCCESS = "success"
    NO_SOLUTION = "no_solution"
    TIMEOUT = "timeout"
    CANCELLED = "cancelled"
    UNSUPPORTED = "unsupported"
    INVALID_REQUEST = "invalid_request"
    PROVIDER_ERROR = "provider_error"


class IKFailureCode(StrEnum):
    TARGET_UNREACHABLE = "target_unreachable"
    JOINT_LIMITS_INFEASIBLE = "joint_limits_infeasible"
    CONVERGENCE_FAILED = "convergence_failed"
    COLLISION_MODE_UNSUPPORTED = "collision_mode_unsupported"
    MULTIPLE_SOLUTIONS_UNSUPPORTED = "multiple_solutions_unsupported"
    REFERENCE_FRAME_UNSUPPORTED = "reference_frame_unsupported"
    JOINT_STATE_MISMATCH = "joint_state_mismatch"
    INVALID_LOCK = "invalid_lock"
    TIMEOUT = "timeout"
    CANCELLED = "cancelled"
    PROVIDER_FAILURE = "provider_failure"


@dataclass(frozen=True, slots=True)
class Pose:
    """A pose expressed in a named frame; quaternion order is always ``xyzw``."""

    reference_frame_id: str
    xyz_m: tuple[float, float, float]
    quat_xyzw: tuple[float, float, float, float]

    def __post_init__(self) -> None:
        object.__setattr__(self, "reference_frame_id", _identifier(self.reference_frame_id, "reference_frame_id"))
        xyz = _finite_tuple(self.xyz_m, "xyz_m", 3)
        quat = _finite_tuple(self.quat_xyzw, "quat_xyzw", 4)
        norm = math.sqrt(sum(value * value for value in quat))
        if norm < 1e-12:
            raise KinematicsContractError("quat_xyzw must have non-zero norm")
        normalized = tuple(value / norm for value in quat)
        # q and -q encode the same rotation. Canonicalization keeps FK and IK output stable.
        if normalized[3] < 0.0 or (normalized[3] == 0.0 and _first_nonzero_negative(normalized[:3])):
            normalized = tuple(-value for value in normalized)
        object.__setattr__(self, "xyz_m", xyz)
        object.__setattr__(self, "quat_xyzw", normalized)


@dataclass(frozen=True, slots=True)
class JointState:
    """An ordered joint vector with explicit per-axis units."""

    joint_ids: tuple[str, ...]
    positions: tuple[float, ...]
    units: tuple[str, ...]

    def __post_init__(self) -> None:
        joint_ids = tuple(_identifier(value, "joint_id") for value in self.joint_ids)
        if len(joint_ids) > _MAX_JOINTS:
            raise KinematicsContractError(f"joint state must contain at most {_MAX_JOINTS} joints")
        if len(set(joint_ids)) != len(joint_ids):
            raise KinematicsContractError("joint state contains duplicate joint IDs")
        positions = _finite_tuple(self.positions, "positions", len(joint_ids))
        units = tuple(_joint_unit(value) for value in self.units)
        if len(units) != len(joint_ids):
            raise KinematicsContractError("joint state IDs, positions, and units must have equal lengths")
        object.__setattr__(self, "joint_ids", joint_ids)
        object.__setattr__(self, "positions", positions)
        object.__setattr__(self, "units", units)


@dataclass(frozen=True, slots=True)
class JointLock:
    joint_id: str
    position: float
    unit: str

    def __post_init__(self) -> None:
        object.__setattr__(self, "joint_id", _identifier(self.joint_id, "joint_id"))
        object.__setattr__(self, "position", _finite(self.position, "lock position"))
        object.__setattr__(self, "unit", _joint_unit(self.unit))


@dataclass(frozen=True, slots=True)
class KinematicsModel:
    """Portable model payload loaded once when a provider is created."""

    model_id: str
    format: str
    content: str
    source_uri: str | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "model_id", _identifier(self.model_id, "model_id"))
        model_format = _identifier(self.format, "model format").lower()
        if type(self.content) is not str or not self.content.strip():
            raise KinematicsContractError("model content must be a non-empty string")
        if len(self.content.encode("utf-8")) > _MAX_MODEL_BYTES:
            raise KinematicsContractError(f"model content exceeds {_MAX_MODEL_BYTES} bytes")
        source_uri = self.source_uri
        if source_uri is not None and (type(source_uri) is not str or not source_uri or len(source_uri) > 4096):
            raise KinematicsContractError("source_uri must be a non-empty string of at most 4096 characters")
        object.__setattr__(self, "format", model_format)


@dataclass(frozen=True, slots=True)
class IKRequest:
    request_id: str
    run_id: str
    generation: int
    robot_entity_id: str
    base_frame_id: str
    tip_frame_id: str
    target: Pose
    start: JointState | None = None
    locked_joints: tuple[JointLock, ...] = ()
    position_tolerance_m: float = 1e-4
    orientation_tolerance_rad: float = 1e-3
    max_iterations: int = 256
    timeout_s: float = 1.0
    collision_mode: CollisionMode = CollisionMode.NONE
    seed: int | None = None
    max_solutions: int = 1
    world_revision: int | None = None
    geometry_transform_revision: int | None = None

    def __post_init__(self) -> None:
        for name in ("request_id", "run_id", "robot_entity_id", "base_frame_id", "tip_frame_id"):
            object.__setattr__(self, name, _identifier(getattr(self, name), name))
        if type(self.generation) is not int or self.generation <= 0:
            raise KinematicsContractError("generation must be a positive exact integer")
        if not isinstance(self.target, Pose):
            raise KinematicsContractError("target must be Pose")
        if self.start is not None and not isinstance(self.start, JointState):
            raise KinematicsContractError("start must be JointState or None")
        locks = tuple(self.locked_joints)
        if len(locks) > _MAX_JOINTS or any(not isinstance(lock, JointLock) for lock in locks):
            raise KinematicsContractError("locked_joints must contain bounded JointLock values")
        if len({lock.joint_id for lock in locks}) != len(locks):
            raise KinematicsContractError("locked_joints contains duplicate joint IDs")
        object.__setattr__(self, "locked_joints", locks)
        position_tolerance = _positive(self.position_tolerance_m, "position tolerance")
        if position_tolerance > 1_000.0:
            raise KinematicsContractError("position tolerance must not exceed 1000 meters")
        object.__setattr__(self, "position_tolerance_m", position_tolerance)
        orientation_tolerance = _positive(self.orientation_tolerance_rad, "orientation tolerance")
        if orientation_tolerance > math.pi:
            raise KinematicsContractError("orientation tolerance must not exceed pi radians")
        object.__setattr__(
            self,
            "orientation_tolerance_rad",
            orientation_tolerance,
        )
        if type(self.max_iterations) is not int or not 1 <= self.max_iterations <= 100_000:
            raise KinematicsContractError("max_iterations must be an exact integer in [1, 100000]")
        timeout = _positive(self.timeout_s, "timeout_s")
        if timeout > 300.0:
            raise KinematicsContractError("timeout_s must not exceed 300 seconds")
        object.__setattr__(self, "timeout_s", timeout)
        if not isinstance(self.collision_mode, CollisionMode):
            try:
                object.__setattr__(self, "collision_mode", CollisionMode(self.collision_mode))
            except (TypeError, ValueError) as error:
                raise KinematicsContractError("collision_mode is invalid") from error
        if self.seed is not None and (type(self.seed) is not int or not 0 <= self.seed <= 2**63 - 1):
            raise KinematicsContractError("seed must be an exact integer in [0, 2^63-1] or None")
        if type(self.max_solutions) is not int or not 1 <= self.max_solutions <= 64:
            raise KinematicsContractError("max_solutions must be an exact integer in [1, 64]")
        for name in ("world_revision", "geometry_transform_revision"):
            value = getattr(self, name)
            if value is not None and (type(value) is not int or value < 0):
                raise KinematicsContractError(f"{name} must be a non-negative exact integer or None")


@dataclass(frozen=True, slots=True)
class IKSolution:
    joints: JointState
    achieved_pose: Pose
    position_residual_m: float
    orientation_residual_rad: float

    def __post_init__(self) -> None:
        if not isinstance(self.joints, JointState) or not isinstance(self.achieved_pose, Pose):
            raise KinematicsContractError("solution requires canonical joints and achieved pose")
        object.__setattr__(self, "position_residual_m", _non_negative(self.position_residual_m, "position residual"))
        object.__setattr__(
            self,
            "orientation_residual_rad",
            _non_negative(self.orientation_residual_rad, "orientation residual"),
        )


@dataclass(frozen=True, slots=True)
class IKSolveResponse:
    request_id: str
    run_id: str
    generation: int
    robot_entity_id: str
    base_frame_id: str
    tip_frame_id: str
    status: SolveStatus
    solver_id: str
    solver_version: str
    solver_distribution: str
    algorithm: str
    model_digest: str
    solutions: tuple[IKSolution, ...]
    iterations: int
    elapsed_s: float
    collision_mode: CollisionMode
    collision_check_performed: bool
    world_revision: int | None = None
    geometry_transform_revision: int | None = None
    failure_code: IKFailureCode | None = None
    message: str | None = None
    diagnostics: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        for name in (
            "request_id",
            "run_id",
            "robot_entity_id",
            "base_frame_id",
            "tip_frame_id",
            "solver_id",
            "solver_version",
            "solver_distribution",
            "algorithm",
        ):
            object.__setattr__(self, name, _identifier(getattr(self, name), name))
        if type(self.generation) is not int or self.generation <= 0:
            raise KinematicsContractError("response generation must be a positive exact integer")
        if not isinstance(self.status, SolveStatus):
            raise KinematicsContractError("response status must be SolveStatus")
        if type(self.model_digest) is not str or not self.model_digest or len(self.model_digest) > 256:
            raise KinematicsContractError("model_digest must be a bounded non-empty string")
        solutions = tuple(self.solutions)
        if len(solutions) > 64 or any(not isinstance(solution, IKSolution) for solution in solutions):
            raise KinematicsContractError("solutions must contain at most 64 canonical solutions")
        object.__setattr__(self, "solutions", solutions)
        if self.status is SolveStatus.SUCCESS:
            if not solutions or self.failure_code is not None:
                raise KinematicsContractError("successful response requires solutions and no failure code")
        elif solutions or self.failure_code is None:
            raise KinematicsContractError("failed response requires no solutions and a failure code")
        if self.failure_code is not None and not isinstance(self.failure_code, IKFailureCode):
            raise KinematicsContractError("failure_code must be IKFailureCode or None")
        _validate_status_failure_pair(self.status, self.failure_code)
        if type(self.iterations) is not int or not 0 <= self.iterations <= 100_000_000:
            raise KinematicsContractError("iterations must be a non-negative bounded exact integer")
        object.__setattr__(self, "elapsed_s", _non_negative(self.elapsed_s, "elapsed_s"))
        if not isinstance(self.collision_mode, CollisionMode) or type(self.collision_check_performed) is not bool:
            raise KinematicsContractError("response collision evidence is invalid")
        if self.collision_mode is CollisionMode.NONE and self.collision_check_performed:
            raise KinematicsContractError("collision_check_performed cannot be true for collision mode none")
        if (
            self.status is SolveStatus.SUCCESS
            and self.collision_mode is not CollisionMode.NONE
            and not self.collision_check_performed
        ):
            raise KinematicsContractError("successful collision-aware solve must prove that collision checking ran")
        for name in ("world_revision", "geometry_transform_revision"):
            value = getattr(self, name)
            if value is not None and (type(value) is not int or value < 0):
                raise KinematicsContractError(f"{name} must be non-negative or None")
        if self.message is not None and (type(self.message) is not str or not self.message or len(self.message) > 1024):
            raise KinematicsContractError("message must be a non-empty string of at most 1024 characters")
        diagnostics = tuple(self.diagnostics)
        if len(diagnostics) > _MAX_DIAGNOSTICS or any(
            type(value) is not str or not value or len(value) > _MAX_DIAGNOSTIC_LENGTH for value in diagnostics
        ):
            raise KinematicsContractError("diagnostics are not bounded non-empty strings")
        object.__setattr__(self, "diagnostics", diagnostics)


@dataclass(frozen=True, slots=True)
class KinematicsSolverDescriptor:
    solver_id: str
    solver_version: str
    model_formats: tuple[str, ...]
    joint_types: tuple[JointType, ...]
    collision_modes: tuple[CollisionMode, ...]
    supports_virtual_joints: bool
    supports_multi_arm_chains: bool
    supports_closed_chains: bool
    supports_multiple_solutions: bool
    supports_warm_start: bool
    supports_fk_diagnostics: bool
    cooperative_cancellation: bool
    algorithms: tuple[str, ...]
    config_schema: Mapping[str, PortableValue] = field(default_factory=dict)
    distribution: str | None = None
    distribution_version: str | None = None
    entry_point_name: str | None = None
    entry_point_value: str | None = None
    api_version: str = KINEMATICS_SOLVER_API_VERSION

    def __post_init__(self) -> None:
        if self.api_version != KINEMATICS_SOLVER_API_VERSION:
            raise KinematicsContractError(f"solver API version must be {KINEMATICS_SOLVER_API_VERSION!r}")
        solver_id = _identifier(self.solver_id, "solver_id")
        if not solver_id.startswith("kinematics-solver://"):
            raise KinematicsContractError("solver_id must use kinematics-solver://")
        object.__setattr__(self, "solver_id", solver_id)
        object.__setattr__(self, "solver_version", _identifier(self.solver_version, "solver_version"))
        formats = tuple(_identifier(value, "model format").lower() for value in self.model_formats)
        joint_types = tuple(self.joint_types)
        collision_modes = tuple(self.collision_modes)
        algorithms = tuple(_identifier(value, "algorithm") for value in self.algorithms)
        if not formats or len(set(formats)) != len(formats):
            raise KinematicsContractError("model_formats must be non-empty and unique")
        if not joint_types or len(set(joint_types)) != len(joint_types) or any(
            not isinstance(value, JointType) for value in joint_types
        ):
            raise KinematicsContractError("joint_types must be non-empty, unique JointType values")
        if not collision_modes or CollisionMode.NONE not in collision_modes or any(
            not isinstance(value, CollisionMode) for value in collision_modes
        ):
            raise KinematicsContractError("collision_modes must include none and contain CollisionMode values")
        if len(set(collision_modes)) != len(collision_modes):
            raise KinematicsContractError("collision_modes must be unique")
        if not algorithms or len(set(algorithms)) != len(algorithms):
            raise KinematicsContractError("algorithms must be non-empty and unique")
        object.__setattr__(self, "model_formats", formats)
        object.__setattr__(self, "joint_types", joint_types)
        object.__setattr__(self, "collision_modes", collision_modes)
        object.__setattr__(self, "algorithms", algorithms)
        for name in (
            "supports_virtual_joints",
            "supports_multi_arm_chains",
            "supports_closed_chains",
            "supports_multiple_solutions",
            "supports_warm_start",
            "supports_fk_diagnostics",
            "cooperative_cancellation",
        ):
            if type(getattr(self, name)) is not bool:
                raise KinematicsContractError(f"{name} must be bool")
        object.__setattr__(self, "config_schema", _freeze_mapping(self.config_schema, "config_schema"))
        for name in ("distribution", "distribution_version", "entry_point_name", "entry_point_value"):
            value = getattr(self, name)
            object.__setattr__(self, name, None if value is None else _identifier(value, name))


@runtime_checkable
class SolveCancellation(Protocol):
    def is_cancelled(self) -> bool:
        """Return true when the cooperative solve should stop."""


class CancellationFlag:
    """Thread-safe one-way cancellation signal for direct Python callers."""

    __slots__ = ("_event",)

    def __init__(self) -> None:
        self._event = threading.Event()

    def cancel(self) -> None:
        self._event.set()

    def is_cancelled(self) -> bool:
        return self._event.is_set()


@runtime_checkable
class KinematicsSolver(Protocol):
    @property
    def descriptor(self) -> KinematicsSolverDescriptor: ...

    @property
    def model_digest(self) -> str: ...

    def forward(self, *, base_frame_id: str, tip_frame_id: str, joints: JointState) -> Pose: ...

    def solve(self, request: IKRequest, cancellation: SolveCancellation | None = None) -> IKSolveResponse: ...

    def close(self) -> None: ...


@runtime_checkable
class KinematicsSolverFactory(Protocol):
    @property
    def descriptor(self) -> KinematicsSolverDescriptor: ...

    def create(self, model: KinematicsModel, config: Mapping[str, object]) -> KinematicsSolver: ...


def _identifier(value: object, label: str) -> str:
    if type(value) is not str or _IDENTIFIER.fullmatch(value) is None:
        raise KinematicsContractError(f"{label} must be a stable non-empty identifier")
    return value


def _finite(value: object, label: str) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(float(value)):
        raise KinematicsContractError(f"{label} must be finite numeric")
    return float(value)


def _positive(value: object, label: str) -> float:
    result = _finite(value, label)
    if result <= 0.0:
        raise KinematicsContractError(f"{label} must be positive")
    return result


def _non_negative(value: object, label: str) -> float:
    result = _finite(value, label)
    if result < 0.0:
        raise KinematicsContractError(f"{label} must be non-negative")
    return result


def _finite_tuple(value: object, label: str, length: int) -> tuple[float, ...]:
    if not isinstance(value, tuple) or len(value) != length:
        raise KinematicsContractError(f"{label} must be a tuple of length {length}")
    return tuple(_finite(item, label) for item in value)


def _joint_unit(value: object) -> str:
    if value not in {"rad", "m"}:
        raise KinematicsContractError("joint units must be 'rad' or 'm'")
    return str(value)


def _first_nonzero_negative(values: tuple[float, ...]) -> bool:
    for value in values:
        if value != 0.0:
            return value < 0.0
    return False


def _freeze_mapping(value: Mapping[str, object], label: str) -> Mapping[str, PortableValue]:
    if not isinstance(value, Mapping):
        raise KinematicsContractError(f"{label} must be a mapping")
    frozen: dict[str, PortableValue] = {}
    for key, item in value.items():
        if type(key) is not str:
            raise KinematicsContractError(f"{label} keys must be exact strings")
        frozen[key] = _freeze_portable(item, label)
    return MappingProxyType(frozen)


def _freeze_portable(value: object, label: str) -> PortableValue:
    if value is None or type(value) in {bool, int, str}:
        return value  # type: ignore[return-value]
    if isinstance(value, float):
        if not math.isfinite(value):
            raise KinematicsContractError(f"{label} contains non-finite numeric data")
        return value
    if isinstance(value, Mapping):
        return _freeze_mapping(value, label)
    if isinstance(value, (tuple, list)):
        return tuple(_freeze_portable(item, label) for item in value)
    raise KinematicsContractError(f"{label} contains a non-portable value")


def _validate_status_failure_pair(status: SolveStatus, failure_code: IKFailureCode | None) -> None:
    if status is SolveStatus.SUCCESS:
        return
    expected: dict[SolveStatus, frozenset[IKFailureCode]] = {
        SolveStatus.NO_SOLUTION: frozenset(
            {
                IKFailureCode.TARGET_UNREACHABLE,
                IKFailureCode.JOINT_LIMITS_INFEASIBLE,
                IKFailureCode.CONVERGENCE_FAILED,
            }
        ),
        SolveStatus.TIMEOUT: frozenset({IKFailureCode.TIMEOUT}),
        SolveStatus.CANCELLED: frozenset({IKFailureCode.CANCELLED}),
        SolveStatus.UNSUPPORTED: frozenset(
            {
                IKFailureCode.COLLISION_MODE_UNSUPPORTED,
                IKFailureCode.MULTIPLE_SOLUTIONS_UNSUPPORTED,
                IKFailureCode.REFERENCE_FRAME_UNSUPPORTED,
            }
        ),
        SolveStatus.INVALID_REQUEST: frozenset(
            {
                IKFailureCode.REFERENCE_FRAME_UNSUPPORTED,
                IKFailureCode.JOINT_STATE_MISMATCH,
                IKFailureCode.INVALID_LOCK,
            }
        ),
        SolveStatus.PROVIDER_ERROR: frozenset({IKFailureCode.PROVIDER_FAILURE}),
    }
    if failure_code not in expected[status]:
        raise KinematicsContractError(f"failure_code {failure_code!r} is inconsistent with status {status.value!r}")
