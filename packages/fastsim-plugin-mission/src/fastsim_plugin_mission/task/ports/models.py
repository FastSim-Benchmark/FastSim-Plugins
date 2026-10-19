"""Typed request, trajectory, state, command, and result DTOs for ports."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import StrEnum
from types import MappingProxyType
from typing import TypeAlias

from fastsim_plugin_mission.task.motions.models import (
    JointMotion,
    MotionConfig,
    MultiPoseMotion,
    NavigationMotion,
    PoseMotion,
)
from fastsim_plugin_mission.task.pose.models import PoseConfig, PoseEntry
from fastsim_plugin_mission.task.result import Err, Ok, Result

StateRevision: TypeAlias = int | str


def _validate_non_empty(value: object, label: str) -> None:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{label} must be a non-empty string")


def _validate_revision(value: StateRevision) -> None:
    if isinstance(value, bool):
        raise TypeError("state revision must be an integer or string")
    if isinstance(value, int):
        if value < 0:
            raise ValueError("integer state revision must be non-negative")
        return
    if isinstance(value, str) and value.strip():
        return
    raise TypeError("state revision must be a non-negative integer or non-empty string")


def _freeze_numeric_map(
    value: Mapping[str, float],
    label: str,
    *,
    allow_empty: bool = False,
) -> Mapping[str, float]:
    if not isinstance(value, Mapping):
        raise TypeError(f"{label} must be a mapping")
    if not value and not allow_empty:
        raise ValueError(f"{label} must not be empty")
    result: dict[str, float] = {}
    for name, raw_target in value.items():
        _validate_non_empty(name, f"{label} key")
        if isinstance(raw_target, bool) or not isinstance(raw_target, (int, float)):
            raise TypeError(f"{label}[{name!r}] must be numeric")
        target = float(raw_target)
        if not math.isfinite(target):
            raise ValueError(f"{label}[{name!r}] must be finite")
        result[name] = target
    return MappingProxyType(result)


@dataclass(frozen=True, slots=True)
class TimedTrajectoryPoint:
    time_from_start: float
    joints: Mapping[str, float]

    def __post_init__(self) -> None:
        if isinstance(self.time_from_start, bool) or not isinstance(
            self.time_from_start, (int, float)
        ):
            raise TypeError("time_from_start must be numeric")
        timestamp = float(self.time_from_start)
        if not math.isfinite(timestamp) or timestamp < 0.0:
            raise ValueError("time_from_start must be finite and non-negative")
        object.__setattr__(self, "time_from_start", timestamp)
        object.__setattr__(self, "joints", _freeze_numeric_map(self.joints, "joints"))


@dataclass(frozen=True, slots=True)
class PhysicalTrajectoryProvenance:
    """Exact physical and projection basis retained through command submission."""

    request_id: str
    robot_instance_id: str
    observation_id: int | str
    generation: int
    world_revision: StateRevision
    simulation_epoch: StateRevision
    timestamp_s: float
    controller_epoch: StateRevision
    planning_sequence: int
    planning_environment_digest: str
    model_id: str
    model_revision: StateRevision
    model_sha256: str
    projection_digest: str
    solver_model_id: str
    solver_model_sha256: str
    solver_input_digest: str
    restore_context_digest: str
    reference_link: str
    carrier_joint_ids: tuple[str, ...]
    captured_carrier_position: tuple[float, ...]
    world_frame: str
    native_root_position: tuple[float, float, float]
    native_root_quaternion: tuple[float, float, float, float]


class PhysicalTrajectoryProvenanceErrorCode(StrEnum):
    INVALID_TYPE = "invalid_type"
    INVALID_IDENTITY = "invalid_identity"
    INVALID_BASIS = "invalid_basis"
    INVALID_DIGEST = "invalid_digest"
    INVALID_ROOT = "invalid_root"


@dataclass(frozen=True, slots=True)
class PhysicalTrajectoryProvenanceError:
    code: PhysicalTrajectoryProvenanceErrorCode
    message: str
    path: str


def _provenance_revision_valid(value: object) -> bool:
    if isinstance(value, bool):
        return False
    if isinstance(value, int):
        return value >= 0
    return isinstance(value, str) and bool(value.strip())


def _provenance_name_valid(value: object) -> bool:
    return isinstance(value, str) and bool(value.strip())


def _provenance_digest_valid(value: object) -> bool:
    return (
        isinstance(value, str)
        and len(value) == 64
        and all(character in "0123456789abcdef" for character in value)
    )


def validate_physical_trajectory_provenance(
    value: object,
) -> Result[PhysicalTrajectoryProvenance, PhysicalTrajectoryProvenanceError]:
    """Validate the immutable basis presented to an atomic admission port."""

    if not isinstance(value, PhysicalTrajectoryProvenance):
        return Err(
            PhysicalTrajectoryProvenanceError(
                PhysicalTrajectoryProvenanceErrorCode.INVALID_TYPE,
                "physical trajectory provenance has an invalid type",
                "$.trajectory.provenance",
            )
        )
    identities = (
        value.request_id,
        value.robot_instance_id,
        value.model_id,
        value.solver_model_id,
        value.reference_link,
        value.world_frame,
    )
    if not all(_provenance_name_valid(item) for item in identities):
        return Err(
            PhysicalTrajectoryProvenanceError(
                PhysicalTrajectoryProvenanceErrorCode.INVALID_IDENTITY,
                "physical trajectory provenance contains an empty identity",
                "$.trajectory.provenance",
            )
        )
    if (
        not _provenance_revision_valid(value.observation_id)
        or isinstance(value.generation, bool)
        or not isinstance(value.generation, int)
        or value.generation < 0
        or not _provenance_revision_valid(value.world_revision)
        or not _provenance_revision_valid(value.simulation_epoch)
        or not _provenance_revision_valid(value.controller_epoch)
        or not _provenance_revision_valid(value.model_revision)
        or isinstance(value.planning_sequence, bool)
        or not isinstance(value.planning_sequence, int)
        or value.planning_sequence < 0
        or isinstance(value.timestamp_s, bool)
        or not isinstance(value.timestamp_s, (int, float))
        or not math.isfinite(value.timestamp_s)
        or value.timestamp_s < 0.0
    ):
        return Err(
            PhysicalTrajectoryProvenanceError(
                PhysicalTrajectoryProvenanceErrorCode.INVALID_BASIS,
                "physical trajectory provenance contains an invalid publication basis",
                "$.trajectory.provenance",
            )
        )
    digests = (
        value.planning_environment_digest,
        value.model_sha256,
        value.projection_digest,
        value.solver_model_sha256,
        value.solver_input_digest,
        value.restore_context_digest,
    )
    if not all(_provenance_digest_valid(item) for item in digests):
        return Err(
            PhysicalTrajectoryProvenanceError(
                PhysicalTrajectoryProvenanceErrorCode.INVALID_DIGEST,
                "physical trajectory provenance contains an invalid digest",
                "$.trajectory.provenance",
            )
        )
    if (
        not isinstance(value.carrier_joint_ids, tuple)
        or any(not _provenance_name_valid(item) for item in value.carrier_joint_ids)
        or len(value.carrier_joint_ids) != len(set(value.carrier_joint_ids))
        or not isinstance(value.captured_carrier_position, tuple)
        or len(value.captured_carrier_position) != len(value.carrier_joint_ids)
        or any(
            isinstance(item, bool)
            or not isinstance(item, (int, float))
            or not math.isfinite(item)
            for item in value.captured_carrier_position
        )
    ):
        return Err(
            PhysicalTrajectoryProvenanceError(
                PhysicalTrajectoryProvenanceErrorCode.INVALID_BASIS,
                "physical trajectory provenance contains an invalid carrier basis",
                "$.trajectory.provenance",
            )
        )
    if (
        not isinstance(value.native_root_position, tuple)
        or len(value.native_root_position) != 3
        or not isinstance(value.native_root_quaternion, tuple)
        or len(value.native_root_quaternion) != 4
    ):
        return Err(
            PhysicalTrajectoryProvenanceError(
                PhysicalTrajectoryProvenanceErrorCode.INVALID_ROOT,
                "physical trajectory provenance contains an invalid native root",
                "$.trajectory.provenance",
            )
        )
    root_values = (*value.native_root_position, *value.native_root_quaternion)
    if any(
        isinstance(item, bool)
        or not isinstance(item, (int, float))
        or not math.isfinite(item)
        for item in root_values
    ):
        return Err(
            PhysicalTrajectoryProvenanceError(
                PhysicalTrajectoryProvenanceErrorCode.INVALID_ROOT,
                "physical trajectory provenance contains an invalid native root",
                "$.trajectory.provenance",
            )
        )
    quaternion_norm = sum(item * item for item in value.native_root_quaternion)
    if abs(quaternion_norm - 1.0) > 1e-6:
        return Err(
            PhysicalTrajectoryProvenanceError(
                PhysicalTrajectoryProvenanceErrorCode.INVALID_ROOT,
                "physical trajectory provenance contains an invalid native root",
                "$.trajectory.provenance",
            )
        )
    return Ok(value)


@dataclass(frozen=True, slots=True)
class TimedTrajectory:
    points: tuple[TimedTrajectoryPoint, ...]
    provenance: PhysicalTrajectoryProvenance | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.points, tuple) or not self.points:
            raise ValueError("trajectory points must be a non-empty tuple")
        if any(not isinstance(point, TimedTrajectoryPoint) for point in self.points):
            raise TypeError("trajectory points must contain TimedTrajectoryPoint values")
        previous = -1.0
        expected_joints: set[str] | None = None
        for point in self.points:
            if point.time_from_start <= previous:
                raise ValueError("trajectory times must be strictly increasing")
            previous = point.time_from_start
            point_joints = set(point.joints)
            if expected_joints is None:
                expected_joints = point_joints
            elif point_joints != expected_joints:
                raise ValueError("all trajectory points must use the same joint set")


@dataclass(frozen=True, slots=True)
class SimulatorState:
    """State and capabilities observed atomically at one revision."""

    revision: StateRevision
    arm_joint_names: Mapping[tuple[str, str], tuple[str, ...]]
    joint_positions: Mapping[tuple[str, str], Mapping[str, float]]

    def __post_init__(self) -> None:
        _validate_revision(self.revision)
        if not isinstance(self.arm_joint_names, Mapping):
            raise TypeError("arm_joint_names must be a mapping")
        if not isinstance(self.joint_positions, Mapping):
            raise TypeError("joint_positions must be a mapping")

        frozen_names: dict[tuple[str, str], tuple[str, ...]] = {}
        for key, names in self.arm_joint_names.items():
            if not isinstance(key, tuple) or len(key) != 2:
                raise TypeError("arm capability keys must be (robot, arm) tuples")
            _validate_non_empty(key[0], "robot capability key")
            _validate_non_empty(key[1], "arm capability key")
            names_tuple = tuple(names)
            if not names_tuple:
                raise ValueError(f"arm capability {key!r} must not be empty")
            if any(not isinstance(name, str) or not name.strip() for name in names_tuple):
                raise ValueError(f"arm capability {key!r} has an invalid joint name")
            if len(names_tuple) != len(set(names_tuple)):
                raise ValueError(f"arm capability {key!r} has duplicate joint names")
            frozen_names[key] = names_tuple

        frozen_positions: dict[tuple[str, str], Mapping[str, float]] = {}
        for key, positions in self.joint_positions.items():
            if key not in frozen_names:
                raise ValueError(f"joint_positions has no capability entry for {key!r}")
            frozen = _freeze_numeric_map(
                positions, f"joint_positions[{key!r}]", allow_empty=False
            )
            if set(frozen) != set(frozen_names[key]):
                raise ValueError(
                    f"joint_positions for {key!r} must exactly match arm_joint_names"
                )
            frozen_positions[key] = frozen

        missing_positions = set(frozen_names) - set(frozen_positions)
        if missing_positions:
            raise ValueError(
                f"joint_positions missing capability entries: {sorted(missing_positions)}"
            )
        object.__setattr__(self, "arm_joint_names", MappingProxyType(frozen_names))
        object.__setattr__(self, "joint_positions", MappingProxyType(frozen_positions))


@dataclass(frozen=True, slots=True)
class JointSolveRequest:
    robot: str
    arm: str | None
    motion: JointMotion | NavigationMotion
    solver_profile: str
    joint_targets: Mapping[str, float]
    state: SimulatorState

    def __post_init__(self) -> None:
        _validate_non_empty(self.robot, "robot")
        if self.arm is not None:
            _validate_non_empty(self.arm, "arm")
        _validate_non_empty(self.solver_profile, "solver_profile")
        if not isinstance(self.motion, (JointMotion, NavigationMotion)):
            raise TypeError("joint solve motion must be JointMotion or NavigationMotion")
        if isinstance(self.motion, JointMotion) and self.robot != self.motion.robot:
            raise ValueError("joint solve robot must match the original JointMotion")
        if isinstance(self.motion, NavigationMotion) and self.arm is not None:
            raise ValueError("navigate joint solve must not select an arm")
        if self.motion.solver_profile != self.solver_profile:
            raise ValueError("joint solve profile must match the original Motion")
        object.__setattr__(
            self,
            "joint_targets",
            _freeze_numeric_map(self.joint_targets, "joint_targets"),
        )
        if not isinstance(self.state, SimulatorState):
            raise TypeError("state must be a SimulatorState")


@dataclass(frozen=True, slots=True)
class EEPoseSolveRequest:
    robot: str
    arm: str
    motion: PoseMotion
    solver_profile: str
    target: PoseEntry
    state: SimulatorState

    def __post_init__(self) -> None:
        _validate_non_empty(self.robot, "robot")
        _validate_non_empty(self.arm, "arm")
        _validate_non_empty(self.solver_profile, "solver_profile")
        if not isinstance(self.motion, PoseMotion):
            raise TypeError("EE pose solve motion must be a PoseMotion")
        if self.robot != self.motion.robot:
            raise ValueError("EE pose solve robot must match the original PoseMotion")
        if self.motion.solver_profile != self.solver_profile:
            raise ValueError("EE pose solve profile must match the original Motion")
        if not isinstance(self.target, PoseEntry):
            raise TypeError("target must be a PoseEntry")
        if not isinstance(self.state, SimulatorState):
            raise TypeError("state must be a SimulatorState")


def _freeze_pose_targets(value: Mapping[str, PoseEntry], motion: MultiPoseMotion) -> Mapping[str, PoseEntry]:
    if not isinstance(value, Mapping):
        raise TypeError("resolved targets must be a mapping")
    targets = dict(value)
    if set(targets) != set(motion.targets):
        raise ValueError("resolved targets must exactly match the Motion end effectors")
    if any(not isinstance(target, PoseEntry) for target in targets.values()):
        raise TypeError("resolved targets must contain PoseEntry values")
    return MappingProxyType(targets)


@dataclass(frozen=True, slots=True)
class MultiEEPoseSolveRequest:
    """One simultaneous target bundle against one captured robot state."""

    robot: str
    arm: str
    motion: MultiPoseMotion
    solver_profile: str
    targets: Mapping[str, PoseEntry]
    state: SimulatorState

    def __post_init__(self) -> None:
        _validate_non_empty(self.robot, "robot")
        _validate_non_empty(self.arm, "arm")
        _validate_non_empty(self.solver_profile, "solver_profile")
        if not isinstance(self.motion, MultiPoseMotion):
            raise TypeError("multi-EE solve motion must be a MultiPoseMotion")
        if self.robot != self.motion.robot or self.solver_profile != self.motion.solver_profile:
            raise ValueError("multi-EE solve robot and profile must match the Motion")
        if not isinstance(self.state, SimulatorState):
            raise TypeError("state must be a SimulatorState")
        object.__setattr__(self, "targets", _freeze_pose_targets(self.targets, self.motion))


@dataclass(frozen=True, slots=True)
class PoseResolutionRequest:
    """Resolve one authored candidate against live simulator state."""

    robot: str
    arm: str
    pose: PoseConfig
    candidate: PoseEntry
    state_revision: StateRevision

    def __post_init__(self) -> None:
        _validate_non_empty(self.robot, "robot")
        _validate_non_empty(self.arm, "arm")
        if not isinstance(self.pose, PoseConfig):
            raise TypeError("pose must be a PoseConfig")
        if not isinstance(self.candidate, PoseEntry):
            raise TypeError("candidate must be a PoseEntry")
        _validate_revision(self.state_revision)


class SolveStatus(StrEnum):
    SUCCEEDED = "succeeded"
    NO_SOLUTION = "no_solution"
    UNSUPPORTED = "unsupported"
    FAILED = "failed"
    CANCELLED = "cancelled"


@dataclass(frozen=True, slots=True)
class SolveResult:
    status: SolveStatus
    trajectory: TimedTrajectory | None = None
    error_code: str | None = None
    message: str | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.status, SolveStatus):
            raise TypeError("status must be a SolveStatus")
        if self.status is SolveStatus.SUCCEEDED:
            if not isinstance(self.trajectory, TimedTrajectory):
                raise ValueError("successful solve requires a timed trajectory")
            if self.error_code is not None:
                raise ValueError("successful solve must not have an error_code")
        else:
            if self.trajectory is not None:
                raise ValueError("unsuccessful solve must not include a trajectory")
            _validate_non_empty(self.error_code, "solve error_code")
        if self.message is not None and not isinstance(self.message, str):
            raise TypeError("solve message must be a string when provided")

    @classmethod
    def succeeded(cls, trajectory: TimedTrajectory) -> SolveResult:
        return cls(status=SolveStatus.SUCCEEDED, trajectory=trajectory)

    @classmethod
    def no_solution(cls, message: str = "No solution") -> SolveResult:
        return cls(
            status=SolveStatus.NO_SOLUTION,
            error_code="NO_SOLUTION",
            message=message,
        )

    @classmethod
    def unsupported(cls, message: str) -> SolveResult:
        return cls(
            status=SolveStatus.UNSUPPORTED,
            error_code="UNSUPPORTED",
            message=message,
        )


@dataclass(frozen=True, slots=True)
class MotionExecutionCommand:
    """Simulator command tied to the state used to plan it."""

    motion: MotionConfig
    trajectory: TimedTrajectory | None
    state_revision: StateRevision
    resolved_target: PoseEntry | None = None
    resolved_targets: Mapping[str, PoseEntry] | None = field(default=None, kw_only=True)

    def __post_init__(self) -> None:
        if not isinstance(
            self.motion,
            (PoseMotion, MultiPoseMotion, JointMotion, NavigationMotion),
        ):
            raise TypeError("motion must be a canonical Motion DTO")
        if self.motion.solver_profile is None:
            if self.trajectory is not None:
                raise ValueError("solver-free Motion command must not include a trajectory")
        elif not isinstance(self.trajectory, TimedTrajectory):
            raise ValueError("solver-backed Motion command requires a timed trajectory")
        if isinstance(self.motion, PoseMotion):
            if not isinstance(self.resolved_target, PoseEntry):
                raise ValueError("PoseMotion command requires a resolved_target")
        elif self.resolved_target is not None:
            raise ValueError("resolved_target is valid only for PoseMotion")
        if isinstance(self.motion, MultiPoseMotion):
            if self.resolved_targets is None:
                raise ValueError("MultiPoseMotion command requires resolved_targets")
            object.__setattr__(self, "resolved_targets", _freeze_pose_targets(self.resolved_targets, self.motion))
        elif self.resolved_targets is not None:
            raise ValueError("resolved_targets is valid only for MultiPoseMotion")
        _validate_revision(self.state_revision)


@dataclass(frozen=True, slots=True)
class MotionHandle:
    id: str

    def __post_init__(self) -> None:
        _validate_non_empty(self.id, "motion handle id")


@dataclass(frozen=True, slots=True)
class SnapshotHandle:
    id: str
    state_revision: StateRevision

    def __post_init__(self) -> None:
        _validate_non_empty(self.id, "snapshot handle id")
        _validate_revision(self.state_revision)


class MotionStatus(StrEnum):
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELLED = "cancelled"


class RetryHint(StrEnum):
    RETRY = "retry"
    DO_NOT_RETRY = "do_not_retry"


@dataclass(frozen=True, slots=True)
class MotionResult:
    status: MotionStatus
    error_code: str | None
    message: str | None
    retry_hint: RetryHint
    state_revision: StateRevision

    def __post_init__(self) -> None:
        if not isinstance(self.status, MotionStatus):
            raise TypeError("status must be a MotionStatus")
        if not isinstance(self.retry_hint, RetryHint):
            raise TypeError("retry_hint must be a RetryHint")
        _validate_revision(self.state_revision)
        if self.status is MotionStatus.SUCCEEDED:
            if self.error_code is not None:
                raise ValueError("successful Motion result must not have an error_code")
            if self.retry_hint is not RetryHint.DO_NOT_RETRY:
                raise ValueError("successful Motion result cannot request retry")
        else:
            _validate_non_empty(self.error_code, "Motion result error_code")
        if self.message is not None and not isinstance(self.message, str):
            raise TypeError("Motion result message must be a string when provided")

    @classmethod
    def succeeded(cls, state_revision: StateRevision) -> MotionResult:
        return cls(
            status=MotionStatus.SUCCEEDED,
            error_code=None,
            message=None,
            retry_hint=RetryHint.DO_NOT_RETRY,
            state_revision=state_revision,
        )
